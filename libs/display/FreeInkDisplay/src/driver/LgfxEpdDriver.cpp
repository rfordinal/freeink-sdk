#include "LgfxEpdDriver.h"

#include <BoardConfig.h>

#include <cstring>

#if FREEINK_DRIVER_LGFX_EPD
#include <M5GFX.h>  // pulls LovyanGFX; added to lib_deps only on the LilyGo env
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <lgfx/v1/platforms/esp32/Bus_EPD.h>

#include <lgfx/v1/platforms/esp32/Panel_EPD.hpp>

// Defined only when the firmware's scripts/patch_m5gfx.py has patched Panel_EPD.
// Weak, so the SDK still links against a stock M5GFX: every address is then
// null, scan scoping is simply absent, and the timing reports zero passes.
namespace lgfx {
inline namespace v1 {
extern volatile bool epd_scan_scope __attribute__((weak));
extern volatile uint32_t epd_min_pass_us __attribute__((weak));
extern volatile uint32_t epd_last_passes __attribute__((weak));
extern volatile uint32_t epd_last_blit_rows __attribute__((weak));
extern volatile uint32_t epd_last_scan_us __attribute__((weak));
extern volatile uint32_t epd_frames __attribute__((weak));
}  // namespace v1
}  // namespace lgfx
#endif

namespace freeink {

#if FREEINK_DRIVER_LGFX_EPD
namespace {

// Set from the active config in begin(), read by the bus subclass below. The
// driver is a singleton (one panel), so a file-scope pointer is fine and mirrors
// how M5GFX/LovyanGFX use global device objects.
const LgfxEpdPowerHooks* g_hooks = nullptr;

// Bus subclass that defers the board's power topology to injected hooks. Matches
// the two override points LovyanGFX exposes: init() (pin setup) and
// powerControl() (rail up/down), guarding the _pwr_on state itself. A board
// whose rails are plain GPIOs (pinOe/pinPwr/pinSpv, e.g. M5Stack PaperS3) leaves
// the corresponding hook null and gets Bus_EPD's stock power sequence instead;
// a board with external power silicon (LilyGo's TPS65185 + PCA9535) hooks it.
class FreeInkBusEPD : public lgfx::Bus_EPD {
 public:
  bool init() override {
    if (g_hooks && g_hooks->prepare && !g_hooks->prepare()) return false;
    return lgfx::Bus_EPD::init();
  }

  bool powerControl(const bool powerOn) override {
    if (_pwr_on == powerOn) return true;
    const bool hooked = g_hooks && (powerOn ? g_hooks->powerOn != nullptr : g_hooks->powerOff != nullptr);
    if (!hooked) return lgfx::Bus_EPD::powerControl(powerOn);
    wait();
    if (powerOn) {
      if (!g_hooks->powerOn()) return false;
      _pwr_on = true;
      return true;
    }
    g_hooks->powerOff();
    _pwr_on = false;
    return true;
  }
};

class FreeInkLgfxEpd : public lgfx::LGFX_Device {
 public:
  void setup(const LgfxEpdConfig& c, uint16_t w, uint16_t h) {
    auto bc = _bus.config();
    bc.bus_speed = c.busHz;
    for (int i = 0; i < 8; ++i) bc.pin_data[i] = c.dataPins[i];
    bc.pin_pwr = c.pinPwr;
    bc.pin_sph = c.pinSph;
    bc.pin_spv = c.pinSpv;
    bc.pin_oe = c.pinOe;
    bc.pin_le = c.pinLe;
    bc.pin_cl = c.pinCl;
    bc.pin_ckv = c.pinCkv;
    bc.bus_width = 8;
    _bus.config(bc);

    _panel.setBus(&_bus);

    auto dc = _panel.config_detail();
    dc.line_padding = c.linePadding;
    if (c.lutQuality && c.lutQualityStep) {
      dc.lut_quality = c.lutQuality;
      dc.lut_quality_step = c.lutQualityStep;
    }
    if (c.lutText && c.lutTextStep) {
      dc.lut_text = c.lutText;
      dc.lut_text_step = c.lutTextStep;
    }
    if (c.lutFast && c.lutFastStep) {
      dc.lut_fast = c.lutFast;
      dc.lut_fast_step = c.lutFastStep;
    }
    if (c.lutFastest && c.lutFastestStep) {
      dc.lut_fastest = c.lutFastest;
      dc.lut_fastest_step = c.lutFastestStep;
    }
    _panel.config_detail(dc);

    auto pc = _panel.config();
    pc.memory_width = pc.panel_width = w;
    pc.memory_height = pc.panel_height = h;
    pc.offset_rotation = 0;
    pc.offset_x = 0;
    pc.offset_y = 0;
    pc.bus_shared = false;
    _panel.config(pc);

    setPanel(&_panel);
  }

 private:
  FreeInkBusEPD _bus;
  lgfx::Panel_EPD _panel;
};

FreeInkLgfxEpd g_dev;

// Which epd_mode the non-clean path uses. epd_fast carries the old 11-pass
// table, epd_fastest the 7-pass 1-bit one.
//
// **Back to epd_fast on 2026-09-18**, which is the stock mode. epd_fastest
// shipped for one day and had to come back: it left the sleep screen's logo as
// a watermark over the Home menu, and a board on stock beside it did not.
//
// **The sleep screen is not drawn here.** SleepActivity calls
// displayBuffer(HALF_REFRESH) over an inverted canvas, so `epd_text`'s twelve
// drive rows lay a near-full-screen dark field, and that field sits on the
// glass for the whole sleep. This path is what has to lift it afterwards: the
// wake is a reboot, so the per-pixel diff below has nothing to compare against
// and every pixel is re-driven, and both BootActivity and HomeActivity take the
// FAST_REFRESH default. Five drive rows do not lift that field. Eight do.
//
// **So the table selected here is judged on erasing a full-screen solid, not on
// a marker move.** Forty marker moves never caught this because a map is thin
// lines, and thin lines are easy to erase.
//
// A second consequence: a runtime knob cannot test this path at all, because
// the wake reboots past whatever it set. Trying epd_fastest again costs a
// build, not a serial line.
//
// The timings were real -- a marker move drops 1,046 -> 875 ms at 7 passes, the
// scan 474 -> 302, and prep does not move (572 against 573 ms) -- but a
// twenty-move soak on a dithered map showed the cost:
//
//   11 passes, two opposite pre-drive passes  ->  almost no ghosting
//    8 passes, one pre-drive (library default) ->  unpleasant residue
//    7 passes, no pre-drive (kFast1bitLut)     ->  visible ghosting
//
// **So the pre-drive is not the flash this work set out to remove; it is a
// mini-erase, and it is what keeps residue down.** Fewer pre-drive passes
// means more residue, monotonically.
//
// And on the map nothing clears it: four popup open/close cycles moved
// ref_window by 8 and ref_fast by 4 while ref_half stayed put, so not one
// clean frame ran. A shorter fast table only pays off once something scrubs
// (T-274 in the parent repo), which makes that the prerequisite for this
// rather than the follow-up.
//
// epd_fastest stays reachable through CMD:EPDLUT 1 for the next attempt.
//
// **Switching re-arms every pixel on the next frame.** Panel_EPD stores
// pixel + (lut_offset << 8) per pixel, so a mode change makes every stored value
// mismatch and the whole screen is re-driven once. The frame straight after a
// switch flashes and is not a valid timing sample.
lgfx::epd_mode::epd_mode_t g_fastMode = lgfx::epd_mode::epd_fast;

// Set from the active config in begin(); see
// LgfxEpdConfig::cleanBankNeedsFreshBackground for the panel property it names.
bool g_cleanBankNeedsFreshBackground = false;

// Whether the fastest slot holds a bank that drives nothing: a single 0u word.
//
// Derived from the config rather than declared by the board, because it IS the
// config -- a board that parks a real waveform there simply does not qualify and
// pays for the fallback in normalizeForCleanBank(). Set in begin().
bool g_noDriveBankAvailable = false;

// Whether the refresh this driver queued last went out through the clean bank.
// g_lastBaseEpdMode is that history already, so this reads it rather than keeping
// a second flag that could disagree with it.
bool lastPushUsedCleanBank();

// Which LovyanGFX bank each of our three refresh modes goes out under.
//
// Half and Full both take the clean bank, and neither is ever downgraded: they
// are the modes whose purpose is to scrub, and a host spends them on exactly the
// transitions where a differential refresh is the wrong answer. Where the panel
// needs the background made fresh first, normalizeForCleanBank() does that
// without changing which bank the refresh itself uses.
lgfx::epd_mode::epd_mode_t epdModeFor(RefreshMode m) {
  switch (m) {
    case RefreshMode::Full:
    case RefreshMode::Half: return lgfx::epd_mode::epd_text;
    default: return g_fastMode;
  }
}

// 8-bit gray canvas (PSRAM) the panel pushes from, plus the two 1-bpp planes the
// facade streams for grayscale. Allocated once in begin().
lgfx::LGFX_Sprite* g_canvas = nullptr;
uint8_t* g_lsb = nullptr;
uint8_t* g_msb = nullptr;
uint16_t g_w = 0, g_h = 0, g_wb = 0;

constexpr uint8_t kGrayBlack = 0x00, kGrayDark = 0x55, kGrayLight = 0xAA, kGrayWhite = 0xFF;

void allocCanvas(uint16_t w, uint16_t h) {
  g_w = w;
  g_h = h;
  g_wb = w / 8;
  if (!g_canvas) {
    g_canvas = new lgfx::LGFX_Sprite(&g_dev);
    g_canvas->setPsram(true);
    g_canvas->setColorDepth(lgfx::color_depth_t::grayscale_8bit);
    g_canvas->createSprite(w, h);
  }
  const size_t planeBytes = static_cast<size_t>(g_wb) * h;
  if (!g_lsb) g_lsb = static_cast<uint8_t*>(heap_caps_malloc(planeBytes, MALLOC_CAP_SPIRAM));
  if (!g_msb) g_msb = static_cast<uint8_t*>(heap_caps_malloc(planeBytes, MALLOC_CAP_SPIRAM));
}

// Expand a 1-bpp B/W frame (bit set = white) into the 8-bit gray canvas, over
// the byte-aligned rectangle given (x and w in pixels, multiples of 8).
void fillCanvasBWRect(const uint8_t* fb, uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
  if (!g_canvas) return;
  auto* dst = static_cast<uint8_t*>(g_canvas->getBuffer());
  if (!dst) return;
  const uint16_t bx0 = x / 8, bx1 = (x + w) / 8;
  for (uint16_t row = y; row < y + h; ++row) {
    const uint8_t* src = fb + static_cast<uint32_t>(row) * g_wb;
    uint8_t* drow = dst + static_cast<uint32_t>(row) * g_w;
    for (uint16_t bx = bx0; bx < bx1; ++bx) {
      const uint8_t b = src[bx];
      for (uint8_t bit = 0; bit < 8; ++bit) drow[bx * 8 + bit] = (b & (0x80 >> bit)) ? kGrayWhite : kGrayBlack;
    }
  }
}

void fillCanvasBW(const uint8_t* fb) { fillCanvasBWRect(fb, 0, 0, g_w, g_h); }

uint32_t nowUs() { return static_cast<uint32_t>(esp_timer_get_time()); }

// displayWindow() mode, see setLgfxWindowMode().
int g_windowMode = 2;

// Floor under one scan pass, see setLgfxMinPassUs(). Pass length is the dose a
// waveform step delivers: a pixel holds its level from one gate pulse to the
// next. A scoped pass over a marker-sized band is about 10 ms where a whole
// panel takes 34-43 ms, and the fast table was tuned at the long one.
//
// Judged on board B, 2026-12-14, same build, text changed by windows after a
// clean map: no floor -> visibly grey letters; 34 ms -> as black as text drawn
// by whole-panel frames. 34 ms is T-269's measured whole-panel pass at full
// clock. OpenTrailPaper pads its skipped-row passes back to full length for
// the same reason (tools/epd_row_skip_patch.py there). Lowering this is a
// table change (T-273), not a free speed-up, and cold glass needs more dose,
// not less.
uint32_t g_minPassUs = 34000;

// True while the glass holds grey from displayGray(). A window then falls back
// to a whole-panel push: the old path re-drove every grey pixel back to B/W on
// the next fast frame, and a window would leave the grey outside its band
// standing. Ssd1677Driver::displayWindow makes the same call for the same state.
bool g_greyOnGlass = false;

LgfxRefreshTiming g_timeFull, g_timeWindow;

void readTaskCounters(LgfxRefreshTiming& t) {
  if (&lgfx::epd_last_passes == nullptr) return;
  t.passes = lgfx::epd_last_passes;
  t.blitRows = lgfx::epd_last_blit_rows;
  t.taskScanUs = lgfx::epd_last_scan_us;
}

// The patched panel task narrows its blit to rows it actually armed. That is
// exact for any frame, whole-panel included, so it is on except in the one mode
// that exists to measure it off.
void applyScanScope() {
  if (&lgfx::epd_scan_scope != nullptr) lgfx::epd_scan_scope = (g_windowMode == 2);
  if (&lgfx::epd_min_pass_us != nullptr) lgfx::epd_min_pass_us = g_minPassUs;
}

// Overlay the buffered LSB/MSB planes onto the B/W canvas the base push left
// behind, darkening only the pixels a plane actually selects.
//
// This used to take the base frame as an argument and rebuild every pixel from
// it. That looked reasonable but could not work: displayGray() is handed
// FreeInkDisplay::frameBuffer, and the host's plane dance (clear to 0x00, render
// text-only, copy the plane out, call displayGray) leaves the LAST PLANE there,
// not the page. Ssd1677Driver::displayGray() opens with `(void)fb` -- its planes
// are already in controller RAM and the panel retains the B/W image -- so nothing
// ever noticed that the buffer held a plane. Here it painted the whole background
// black and left only the anti-aliased marks standing.
//
// The canvas already holds the B/W frame from the base push and is not cleared by
// pushSprite(), so it IS the base. Reading it instead of a caller-supplied pointer
// removes the ambiguity rather than relying on the caller to resolve it.
void overlayCanvasGray() {
  if (!g_canvas || !g_lsb || !g_msb) return;
  auto* dst = static_cast<uint8_t*>(g_canvas->getBuffer());
  if (!dst) return;
  for (uint16_t y = 0; y < g_h; ++y) {
    const uint8_t* lrow = g_lsb + static_cast<uint32_t>(y) * g_wb;
    const uint8_t* mrow = g_msb + static_cast<uint32_t>(y) * g_wb;
    uint8_t* drow = dst + static_cast<uint32_t>(y) * g_w;
    for (uint16_t bx = 0; bx < g_wb; ++bx) {
      const uint8_t l = lrow[bx], m = mrow[bx];
      if ((l | m) == 0) continue;  // no selector bits in this byte — leave the B/W run alone
      for (uint8_t bit = 0; bit < 8; ++bit) {
        const uint8_t mask = 0x80 >> bit;
        const bool lb = (l & mask) != 0, mb = (m & mask) != 0;
        if (!lb && !mb) continue;
        drow[bx * 8 + bit] = mb && !lb ? kGrayLight : kGrayDark;
      }
    }
  }
}

// The epd_mode of the last base push. Panel_EPD's per-pixel diff keys on the
// epd_mode LUT offset, so the grayscale overlay must be pushed with the SAME mode
// the base used or every pixel is re-driven (a full-screen flash). displayGray()
// used to hardcode epd_fast while display() maps HALF/FULL to epd_text, so any
// page refreshed with those modes flashed when its AA pass ran.
lgfx::epd_mode::epd_mode_t g_lastBaseEpdMode = lgfx::epd_mode::epd_fast;

bool lastPushUsedCleanBank() { return g_lastBaseEpdMode == lgfx::epd_mode::epd_text; }

// Returns the microseconds spent waiting for the panel task, so a caller can
// split prep from scan.
uint32_t pushCanvas(lgfx::epd_mode::epd_mode_t epdMode) {
  if (!g_canvas) return 0;
  g_dev.waitDisplay();
  g_dev.setEpdMode(epdMode);
  applyScanScope();
  g_canvas->pushSprite(0, 0);  // commits to the panel; Panel_EPD runs the refresh
  const uint32_t t = nowUs();
  g_dev.waitDisplay();
  return nowUs() - t;
}

// Re-tag every pixel so the clean-bank refresh that follows scrubs the whole
// screen rather than only the ink.
//
// Panel_EPD's epd_text branch skips a pixel that is already requested white under
// that same bank, and `white` embeds the bank's LUT offset -- so the condition is
// cleared for every pixel at once by one full-screen write through ANY OTHER
// bank. Nothing has to reach the glass; only the offset stored in the reserved
// half of _step_framebuf has to change.
//
// That is what makes a no-drive bank the right instrument. blit_dmabuf treats a
// zero LUT entry as "this pixel is finished" -- it loads the reserved request and
// marks the pixel idle instead of driving it -- so a bank that is a single 0u
// word is a complete refresh that takes ONE frame and never touches the ink,
// while still leaving its own offset behind. Measured at 187 ms on an ED047TC2
// against 1239 ms for a full differential refresh, and invisible on the glass.
//
// It has to be epd_fastest rather than epd_quality, even though both slots tend
// to be spare. The fast modes take the flg_fast branch, which writes
// d[0] = s0 - 0x8000 and goes straight to the bank; the others prepend
// lut_eraser, so the pixel would run the eraser's two-frame nudge and then stop
// with nothing driving it home -- a half-inverted screen that never resolves.
//
// A board with no such slot drives the white rail through the differential bank
// instead: a real refresh, so a real cost, but known-good (it is the drive every
// page turn makes) and on the glass it reads as the white flash a scrub is
// expected to open with.
//
// Either way this writes the panel's own buffer and not the canvas, so the frame
// the caller is about to push survives untouched.
void normalizeForCleanBank() {
  if (!g_cleanBankNeedsFreshBackground || !lastPushUsedCleanBank()) return;
  const auto bank = g_noDriveBankAvailable ? lgfx::epd_mode::epd_fastest : lgfx::epd_mode::epd_fast;
  g_dev.waitDisplay();
  g_dev.setEpdMode(bank);
  g_dev.setAutoDisplay(false);
  g_dev.fillScreen(g_dev.color888(255, 255, 255));
  g_dev.setAutoDisplay(true);
  g_dev.display();  // covers the rect fillScreen accumulated
  g_dev.waitDisplay();
  g_lastBaseEpdMode = bank;
}

}  // namespace
#endif  // FREEINK_DRIVER_LGFX_EPD

bool setLgfxFastLut(int which) {
#if FREEINK_DRIVER_LGFX_EPD
  if (which == 0) {
    g_fastMode = lgfx::epd_mode::epd_fast;
  } else if (which == 1) {
    // Refuse on a board that parks the no-drive bank in the fastest slot.
    // Since the clean-bank work landed upstream, `epd_fastest` has two possible
    // meanings: a real short waveform, or a single 0u word that drives nothing
    // and exists only so normalizeForCleanBank() can repaint a background
    // without putting charge on the glass. On such a board this knob would make
    // every fast refresh a no-op, and the symptom -- a screen that stops
    // updating -- reads as a hang rather than as a setting. No board does this
    // today (every LgfxEpdConfig leaves lutFastest null), so the guard is here
    // to keep the knob honest when one does.
    if (g_noDriveBankAvailable) {
      return false;
    }
    g_fastMode = lgfx::epd_mode::epd_fastest;
  } else {
    return false;
  }
  return true;
#else
  (void)which;
  return false;
#endif
}

bool setLgfxWindowMode(int mode) {
#if FREEINK_DRIVER_LGFX_EPD
  if (mode < 0 || mode > 2) return false;
  g_windowMode = mode;
  return true;
#else
  (void)mode;
  return false;
#endif
}

bool setLgfxMinPassUs(uint32_t us) {
#if FREEINK_DRIVER_LGFX_EPD
  if (us > 100000) return false;
  g_minPassUs = us;
  return true;
#else
  (void)us;
  return false;
#endif
}

uint32_t getLgfxMinPassUs() {
#if FREEINK_DRIVER_LGFX_EPD
  return g_minPassUs;
#else
  return 0;
#endif
}

int getLgfxWindowMode() {
#if FREEINK_DRIVER_LGFX_EPD
  return g_windowMode;
#else
  return 0;
#endif
}

void getLgfxRefreshTiming(LgfxRefreshTiming& full, LgfxRefreshTiming& window) {
#if FREEINK_DRIVER_LGFX_EPD
  full = g_timeFull;
  window = g_timeWindow;
#else
  full = LgfxRefreshTiming{};
  window = LgfxRefreshTiming{};
#endif
}

int getLgfxFastLut() {
#if FREEINK_DRIVER_LGFX_EPD
  return g_fastMode == lgfx::epd_mode::epd_fastest ? 1 : 0;
#else
  return 0;
#endif
}

LgfxEpdDriver::LgfxEpdDriver(const LgfxEpdConfig& cfg) : _cfg(cfg) {}

PanelGeometry LgfxEpdDriver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

void LgfxEpdDriver::begin(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  g_hooks = &_cfg.power;
  g_dev.setup(_cfg, BoardConfig::ACTIVE.displayWidth, BoardConfig::ACTIVE.displayHeight);
  g_dev.init();
  g_dev.setRotation(_cfg.rotation);
  g_dev.setEpdMode(lgfx::epd_mode::epd_fast);
  g_cleanBankNeedsFreshBackground = _cfg.cleanBankNeedsFreshBackground;
  g_noDriveBankAvailable = _cfg.lutFastest != nullptr && _cfg.lutFastestStep == 1 && _cfg.lutFastest[0] == 0u;
  allocCanvas(BoardConfig::ACTIVE.displayWidth, BoardConfig::ACTIVE.displayHeight);
#endif
}

void LgfxEpdDriver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;
#if FREEINK_DRIVER_LGFX_EPD
  const uint32_t t0 = nowUs();
  fillCanvasBW(fb);  // expand the 1-bpp frame into the gray canvas
  const auto epdMode = epdModeFor(mode);
  if (epdMode == lgfx::epd_mode::epd_text) normalizeForCleanBank();
  g_lastBaseEpdMode = epdMode;
  const uint32_t scan = pushCanvas(g_lastBaseEpdMode);
  g_greyOnGlass = false;
  g_timeFull.scanUs = scan;
  g_timeFull.prepUs = nowUs() - t0 - scan;
  g_timeFull.x = 0;
  g_timeFull.y = 0;
  g_timeFull.w = g_w;
  g_timeFull.h = g_h;
  readTaskCounters(g_timeFull);
  if (turnOff) g_dev.sleep();
#else
  (void)fb;
  (void)mode;
  (void)turnOff;
#endif
}

void LgfxEpdDriver::displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y,
                                  uint16_t w, uint16_t h, bool turnOff) {
#if FREEINK_DRIVER_LGFX_EPD
  // Anything this path cannot do exactly goes the old way rather than half-way:
  // a misaligned or out-of-panel rectangle, no canvas, or grey on the glass.
  //
  // And a board whose clean bank needs a fresh background: normalizeForCleanBank()
  // decides from the LAST push alone whether pixels may still carry the clean
  // bank's tag. A whole-panel fast push re-tags every pixel; a window re-tags
  // only its band, so after one the rest may still be tagged clean and the next
  // clean would skip them while the check says it need not normalize. No board
  // sets the flag today (the T5 S3 Pro does not), so this costs nothing now and
  // keeps the window from quietly breaking that contract later.
  const bool usable = g_windowMode != 0 && g_canvas && fb && w > 0 && h > 0 && (x % 8) == 0 && (w % 8) == 0 &&
                      x + w <= g_w && y + h <= g_h && !g_greyOnGlass && !g_cleanBankNeedsFreshBackground;
  if (!usable) {
    display(bus, fb, prev, RefreshMode::Fast, turnOff);
    return;
  }
  const uint32_t t0 = nowUs();
  // The canvas stays a copy of the last frame written, band by band. Filling
  // only the band is safe because only the band is written to Panel_EPD below:
  // the "private shadow" trap in t5s3-partial-refresh.md section 2b is scoping
  // the fill while still pushing the whole sprite, which would push stale
  // pixels. The next whole-panel display() refills all of it anyway, and the
  // grey overlay reads it as its base (overlayCanvasGray).
  fillCanvasBWRect(fb, x, y, w, h);
  g_lastBaseEpdMode = g_fastMode;
  g_dev.waitDisplay();
  g_dev.setEpdMode(g_fastMode);
  applyScanScope();
  // One write transaction around the rows: Panel::endWrite() queues the
  // refresh (auto-display) only when the outermost transaction closes, so the
  // band reaches the panel task as one rectangle and not as h one-row frames.
  // The cast is the one t5s3-partial-refresh.md section 5 names: a plain
  // `const uint8_t*` would be read as rgb332.
  const auto* canvas = static_cast<const uint8_t*>(g_canvas->getBuffer());
  g_dev.startWrite();
  for (uint16_t row = 0; row < h; ++row) {
    const uint8_t* src = canvas + static_cast<uint32_t>(y + row) * g_w + x;
    g_dev.pushImage(x, y + row, w, 1, reinterpret_cast<const lgfx::grayscale_t*>(src));
  }
  g_dev.endWrite();
  const uint32_t t1 = nowUs();
  g_dev.waitDisplay();
  const uint32_t t2 = nowUs();
  g_timeWindow.prepUs = t1 - t0;
  g_timeWindow.scanUs = t2 - t1;
  g_timeWindow.x = x;
  g_timeWindow.y = y;
  g_timeWindow.w = w;
  g_timeWindow.h = h;
  readTaskCounters(g_timeWindow);
  if (turnOff) g_dev.sleep();
#else
  (void)x;
  (void)y;
  (void)w;
  (void)h;
  display(bus, fb, prev, RefreshMode::Fast, turnOff);
#endif
}

void LgfxEpdDriver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  if (g_lsb && lsb) memcpy(g_lsb, lsb, static_cast<size_t>(g_wb) * g_h);
#else
  (void)lsb;
#endif
}

void LgfxEpdDriver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  if (g_msb && msb) memcpy(g_msb, msb, static_cast<size_t>(g_wb) * g_h);
#else
  (void)msb;
#endif
}

void LgfxEpdDriver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                             uint16_t numRows) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  uint8_t* dstPlane = (plane == GrayPlane::Lsb) ? g_lsb : g_msb;
  if (!dstPlane || !rows) return;
  const uint32_t offset = static_cast<uint32_t>(yStart) * g_wb;
  memcpy(dstPlane + offset, rows, static_cast<size_t>(numRows) * g_wb);
#else
  (void)plane;
  (void)rows;
  (void)yStart;
  (void)numRows;
#endif
}

void LgfxEpdDriver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                                bool factoryMode) {
  (void)bus;
  (void)lut;
  (void)factoryMode;
#if FREEINK_DRIVER_LGFX_EPD
  (void)fb;             // the canvas from the base push IS the base; see overlayCanvasGray()
  overlayCanvasGray();  // darken only the pixels the planes select
  // Same mode as the B/W base push, and now actually the same: Panel_EPD's
  // per-pixel diff keys on the epd_mode LUT offset, so switching modes here
  // re-drives every pixel (full-screen flash). This was hardcoded to epd_fast
  // while display() maps HALF/FULL to epd_text, so a page refreshed with either
  // of those flashed when its AA pass ran.
  pushCanvas(g_lastBaseEpdMode);
  g_greyOnGlass = true;
  if (turnOff) g_dev.sleep();
#else
  (void)fb;
  (void)turnOff;
#endif
}

void LgfxEpdDriver::cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  if (!bw) return;
  fillCanvasBW(bw);
#else
  (void)bw;
#endif
}

void LgfxEpdDriver::deepSleep(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  g_dev.sleep();
#endif
}

// Per-board config injection. This driver has NO universal default — the bus pins
// and power hooks are entirely board-specific — so a LilyGo-class board defines
// `const LgfxEpdConfig& yourConfig();` in namespace freeink and builds with
// -DFREEINK_LGFX_EPD_CONFIG=yourConfig. The SDK's board-support libraries provide
// the default configs for FREEINK_DEVICE_LILYGO (BoardT5S3) and
// FREEINK_DEVICE_PAPERS3 (BoardPaperS3) builds.
#if FREEINK_DEVICE_LILYGO
const LgfxEpdConfig& lilygoT5S3LgfxConfig();
PanelDriver& lgfxEpdDriver() {
  static LgfxEpdDriver instance(lilygoT5S3LgfxConfig());
  return instance;
}
#elif FREEINK_DEVICE_PAPERS3 && !defined(FREEINK_LGFX_EPD_CONFIG)
const LgfxEpdConfig& m5PaperS3LgfxConfig();
PanelDriver& lgfxEpdDriver() {
  static LgfxEpdDriver instance(m5PaperS3LgfxConfig());
  return instance;
}
#elif defined(FREEINK_LGFX_EPD_CONFIG)
const LgfxEpdConfig& FREEINK_LGFX_EPD_CONFIG();
PanelDriver& lgfxEpdDriver() {
  static LgfxEpdDriver instance(FREEINK_LGFX_EPD_CONFIG());
  return instance;
}
#elif FREEINK_DRIVER_LGFX_EPD
#error "FREEINK_DRIVER_LGFX_EPD requires a board config: define `const LgfxEpdConfig& yourConfig();` in namespace freeink and build with -DFREEINK_LGFX_EPD_CONFIG=yourConfig"
#else
// Driver not selected in this build: provide a stub so the accessor still links if
// referenced. Never called (the facade only selects it under FREEINK_DRIVER_LGFX_EPD).
PanelDriver& lgfxEpdDriver() {
  static const LgfxEpdConfig kNone = {};
  static LgfxEpdDriver instance(kNone);
  return instance;
}
#endif

}  // namespace freeink
