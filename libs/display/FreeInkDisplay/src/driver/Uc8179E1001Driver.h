#pragma once

// UC8179 panel driver — Seeed reTerminal E1001 (7.5" 800x480 B/W).
//
// Deliberately separate from Uc8179Driver (the Xteink X4 family): the E1001's glass is a
// plain 7.5" UC8179 module driven the GxEPD2 way — host programs PWR (0x01) and BTST,
// the panel is addressed at its visible size (no 600-gate padding), 1-bpp KW mode
// (DTM1 = OLD plane, DTM2 = NEW plane). The register sequence and refresh flow are the
// ones proven on retail units with a bring-up sketch (full refresh 1.6 s).
//
// B/W only. supportsAsyncDisplay() opts into the facade's snapshot-backed async path.
// displayStart loads NEW and fires DRF; displayFinish waits and re-syncs OLD using
// the supplied snapshot. Direct callers must keep that frame intact until finish.
// No panel SPI operations may interleave between start and finish.
//
// Single-buffer baseline: after every refresh the OLD plane is re-synced with the frame that
// was just shown, so the next fast refresh diffs against it. No grayscale.
//
// BUSY_N: low while busy, high when idle (BusyPolarity::UcIdleHigh).

#include "PanelDriver.h"

namespace freeink {

PanelDriver& uc8179E1001Driver();

// Waveform for fast (partial) updates; setQuickRefresh sets it (Fast = true):
//   false (the default): the panel's built-in waveform, about 770 ms, clean.
//   true: a one-phase waveform loaded into the registers, 24 frames at 200 Hz, about 180 ms; it drives
//         the ink less and leaves light traces.
void uc8179E1001SetFastWaveform(bool fast);
// Fast's frame count (setQuickFrames): reconfigures the next partial update, without SPI here.
bool uc8179E1001SetFastFrames(uint8_t frames);  // accepts 2..120 (test builds; with the frame rate)
uint8_t uc8179E1001FastFrames();
// Clear's frames (setQuickClearFrames): 2..200 at the register rate, or 0 for the panel's own partial waveform.
bool uc8179E1001SetClearFrames(uint8_t frames);
// Clear's default frames at 200 Hz: one phase of 40 (200 ms of ink, about 250 ms from DRF to idle). Tested on a
// real unit 2026-12-13 as the writing waveform (Refresh: Clear) with the cell-block cursor: 40 left no visible
// ghosting; 32 and below left traces. Fast (24) is the slightly ghosting, faster choice.
#ifndef FREEINK_E1001_CLEAR_FRAMES
#define FREEINK_E1001_CLEAR_FRAMES 40
#endif
#if FREEINK_E1001_TUNING
// Whole-screen refresh: the RAM write stays windowed, the waveform runs outside partial mode (GxEPD2's default).
void uc8179E1001SetWholeScan(bool on);
bool uc8179E1001WholeScan();
#endif
// The last finished refresh, for the app's timing log (times in microseconds; seq counts refreshes).
struct E1001LastRefresh {
  bool partial = false, fast = false, whole = false;
  uint8_t frames = 0;
  uint16_t x = 0, y = 0, w = 0, h = 0;
  uint32_t setupUs = 0, pushUs = 0, busyUs = 0, syncUs = 0, cycleUs = 0;
  uint16_t rateHz = 0;       // the register waveform's frame rate (0 for the panel's own and full)
  bool clear = false;        // a Clear frame (menus), not Fast
  uint32_t seq = 0;
};
const E1001LastRefresh& uc8179E1001LastRefresh();

}  // namespace freeink

// -DFREEINK_E1001_FAST_FRAMES=8..64 sets Fast's frames at 200 Hz (default 24, one phase). Clear remains OTP.
// -DFREEINK_E1001_PROFILE=1 logs setup/push, trigger-to-observed-idle, residual wait,
// OLD-plane sync and finish timings in microseconds. Trigger-to-idle includes any
// scheduling delay before finish; it is not an optical visibility measurement.
