#pragma once

// Raw-parallel EPD driver via LovyanGFX (bundled in M5GFX).
//
// For panels with NO on-glass controller/RAM — the MCU clocks every row/column
// over the ESP32-S3 LCD (i80) peripheral and an external PMIC generates the
// waveform rails. The LilyGo T5 S3 4.7" (ED047TC1, 960x540, 16-gray) is the
// reference. This is a different class from the SPI single-chip controllers
// (SSD1677/UC8253/ED2208); it can't use EpdBus, so usesExternalBus() == true and
// LovyanGFX's Panel_EPD/Bus_EPD own the bus (exactly like M5OfficialDriver wraps
// M5GFX for the PaperColor).
//
// The SDK owns the generic Panel_EPD/Bus_EPD wiring; the board owns only its
// power topology (PMIC + any IO-expander control lines), injected through
// LgfxEpdPowerHooks. Geometry comes from BoardProfile (ACTIVE.displayWidth/Height),
// like every other driver.
//
// Selection: linked only when -DFREEINK_DRIVER_LGFX_EPD=1 (derived from
// FREEINK_DEVICE_LILYGO), which also pulls m5stack/M5GFX into lib_deps. The board
// MUST supply a config via -DFREEINK_LGFX_EPD_CONFIG=yourConfig.

#include <LgfxEpdConfig.h>

#include "PanelDriver.h"

namespace freeink {

class LgfxEpdDriver : public PanelDriver {
 public:
  const char* controllerName() const override { return "LovyanGFX EPD"; }
  explicit LgfxEpdDriver(const LgfxEpdConfig& cfg);

  uint32_t spiHz() const override { return 0; }  // LovyanGFX owns the bus
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  bool usesExternalBus() const override { return true; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;

  // A real window. The base class drops the rectangle and pushes a whole panel
  // (PanelDriver.h), which on this board costs the same ~1.1 s as any frame.
  // Here only the band is expanded into the canvas and written to Panel_EPD, so
  // the CPU prep scales with the window; with the patched Panel_EPD
  // (scripts/patch_m5gfx.py in the firmware) the scan's PSRAM read does too.
  void displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y, uint16_t w,
                     uint16_t h, bool turnOff) override;

  // 16-gray path: the facade streams LSB/MSB 1-bpp planes (whole or in strips);
  // displayGray combines them with the B/W base into the panel's 8-bit gray canvas.
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Separate, true, false, false};
  }
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                uint16_t numRows) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;
  void cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) override;

 private:
  const LgfxEpdConfig& _cfg;
};

PanelDriver& lgfxEpdDriver();

// Pick which waveform table the non-clean refresh path uses, for comparing the
// two on the panel without a reflash: 0 = the board's tuned 11-pass table,
// 1 = its 7-pass 1-bit probe. Returns false for anything else.
//
// **A measurement hook, not a feature.** Switching re-arms every pixel, so the
// first frame after a change flashes and is not a valid timing sample. It exists
// because dose -- whether four drive passes still land a solid black on this
// glass -- cannot be judged from a framebuffer readback, only by eye on the
// device (T-273).
bool setLgfxFastLut(int which);
int getLgfxFastLut();

// How displayWindow() works, for timing the same binary three ways on one board:
// 0 = whole panel, as before 2026-12-14 (the base-class behaviour);
// 1 = scoped prep, whole-panel blit in the scan;
// 2 = scoped prep and scoped blit (the default).
// A measurement hook, same status as setLgfxFastLut().
bool setLgfxWindowMode(int mode);
int getLgfxWindowMode();

// Floor under one scan pass, in microseconds, 0-100000. A pixel holds its drive
// level from one gate pulse to the next, so the pass period is the dose each
// waveform step delivers; scoping the scan to a small band shortens it, and the
// tables were tuned at whole-panel pass lengths. 0 = no floor.
bool setLgfxMinPassUs(uint32_t us);
uint32_t getLgfxMinPassUs();

// Timing of the last whole-panel and the last window refresh, in microseconds,
// as the driver saw them: prep is fill + write into Panel_EPD, scan is the wait
// for the panel task. The last three fields come from the panel task itself
// (patched Panel_EPD): passes, rows actually blitted summed over the passes,
// and the task's own scan time. All zero where the build has no such driver.
struct LgfxRefreshTiming {
  uint32_t prepUs = 0;
  uint32_t scanUs = 0;
  uint16_t x = 0, y = 0, w = 0, h = 0;
  uint32_t passes = 0;
  uint32_t blitRows = 0;
  uint32_t taskScanUs = 0;
};
void getLgfxRefreshTiming(LgfxRefreshTiming& full, LgfxRefreshTiming& window);

}  // namespace freeink
