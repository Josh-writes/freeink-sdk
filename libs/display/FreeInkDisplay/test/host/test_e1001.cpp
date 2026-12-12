#include <cassert>
#include <iostream>
#include <vector>

#include "driver/Uc8179E1001Driver.h"

#ifndef FREEINK_E1001_FAST_FRAMES
#define FREEINK_E1001_FAST_FRAMES 16
#endif

// Seeed reTerminal E1001: full refresh, windowed fast refresh, deep sleep and the
// register-waveform switch, checked against the real driver on a recording bus.
int main() {
  using namespace freeink;
  constexpr uint16_t W = 800, H = 480, WB = W / 8;
  constexpr size_t bytes = size_t(WB) * H;
  std::vector<uint8_t> fb(bytes);
  for (size_t i = 0; i < bytes; ++i) fb[i] = static_cast<uint8_t>(i * 37);

  EpdBus bus;
  auto& driver = uc8179E1001Driver();
  const auto g = driver.geometry();
  assert(g.width == W && g.height == H && g.widthBytes == WB && "geometry must come from the board profile");
  driver.begin(bus);
  assert(bus.resets == 1);

  // Full refresh: NEW = frame, OLD = its complement so every pixel is driven,
  // then OLD is re-synced to the frame on screen.
  driver.display(bus, fb.data(), nullptr, RefreshMode::Full, false);
  assert(bus.refreshes == 1 && !bus.partialAtRefresh);
  assert(bus.newAtRefresh == fb);
  for (size_t i = 0; i < bytes; ++i) assert(bus.oldAtRefresh[i] == static_cast<uint8_t>(~fb[i]));
  assert(bus.oldPlane == fb && "OLD plane must hold the shown frame after a full refresh");
  assert(bus.powered && "turnOff=false keeps the panel powered");

  // A fast refresh with nothing changed sends nothing.
  driver.display(bus, fb.data(), nullptr, RefreshMode::Fast, false);
  assert(bus.refreshes == 1 && "an unchanged frame must not refresh");

  // A fast refresh of a small change refreshes only its byte-aligned window.
  // Rows 100..109, pixels 203..250 -> bytes 25..31 -> x 200..255.
  for (int y = 100; y < 110; ++y)
    for (int x = 203; x <= 250; ++x) fb[size_t(y) * WB + x / 8] ^= static_cast<uint8_t>(0x80 >> (x % 8));
  const unsigned powerOnsBefore = bus.powerOns, powerOffsBefore = bus.powerOffs;
  driver.display(bus, fb.data(), nullptr, RefreshMode::Fast, false);
  assert(bus.refreshes == 2 && bus.partialAtRefresh);
  const std::vector<uint8_t> window = {0, 200, 0, 255, 0, 100, 0, 109, 0x01};
  assert(bus.ptl == window && "partial window must be the byte-aligned dirty box");
  assert(bus.newAtRefresh.size() == size_t(7) * 10);
  for (int r = 0; r < 10; ++r)
    for (int c = 0; c < 7; ++c) assert(bus.newAtRefresh[size_t(r) * 7 + c] == fb[size_t(100 + r) * WB + 25 + c]);
  assert(bus.oldPlane == bus.newAtRefresh && "OLD window must be re-synced after the fast refresh");
  assert(bus.powered && bus.powerOns == powerOnsBefore && bus.powerOffs == powerOffsBefore &&
         "a panel left powered by the full refresh goes straight into fast updates");

  // A second fast refresh reuses partial mode: no re-init, no extra power-on.
  fb[size_t(300) * WB + 10] ^= 0xFF;
  driver.display(bus, fb.data(), nullptr, RefreshMode::Fast, false);
  assert(bus.refreshes == 3 && bus.powerOns == powerOnsBefore && bus.powerOffs == powerOffsBefore);
  const std::vector<uint8_t> single = {0, 80, 0, 87, 1, 44, 1, 44, 0x01};
  assert(bus.ptl == single);

  // The register waveform: the next fast refresh re-initialises and uploads
  // six 42-byte tables (VCOM, WW, KW, WK, KK, border).
  uc8179E1001SetFastWaveform(true);
  bus.luts.clear();
  fb[size_t(5) * WB] ^= 0x01;
  driver.display(bus, fb.data(), nullptr, RefreshMode::Fast, false);
  assert(bus.luts.size() == 6);
  for (const auto& lut : bus.luts) assert(lut.size() == 42);
  assert(bus.luts[2][0] == 0x5A && bus.luts[3][0] == 0x84 && bus.luts[2][1] == 0 && bus.luts[2][3] == FREEINK_E1001_FAST_FRAMES && "KW/WK drive, one phase, selected frames");
#if FREEINK_E1001_TUNING
  // Runtime selection does no panel work until the current waveform is finished.
  assert(!uc8179E1001SetFastFrames(1));
  assert(!uc8179E1001SetFastFrames(121));
  for (uint8_t frames : {14, 12, 10, 8, 6, 16}) {
    fb[900] ^= 0x80;
    assert(driver.displayStart(bus, fb.data(), nullptr, RefreshMode::Fast, false));
    const auto commandsBefore = bus.commands.size();
    assert(uc8179E1001SetFastFrames(frames));
    assert(bus.commands.size() == commandsBefore);
    driver.displayFinish(bus, fb.data());
    bus.luts.clear();
    fb[901] ^= 0x80;
    driver.display(bus, fb.data(), nullptr, RefreshMode::Fast, false);
    assert(uc8179E1001FastFrames() == frames);
    assert(bus.luts.size() == 6 && bus.luts[2][1] == 0 && bus.luts[2][3] == frames);
  }
#endif
  // Clear is the same one-phase register waveform with more frames: the tables are rewritten with the rails up.
  uc8179E1001SetFastWaveform(false);
  bus.luts.clear();
  const auto offsBeforeClear = bus.powerOffs;
  fb[size_t(6) * WB] ^= 0x01;
  driver.display(bus, fb.data(), nullptr, RefreshMode::Fast, false);
  assert(bus.luts.size() == 6 && bus.luts[2][3] == FREEINK_E1001_CLEAR_FRAMES && "Clear: register tables");
  assert(bus.powerOffs == offsBeforeClear && "Fast <-> Clear rewrites the tables without a power cycle");
  // Clear frames 0: the panel's own partial waveform, no register tables.
  assert(uc8179E1001SetClearFrames(0));
  bus.luts.clear();
  fb[size_t(7) * WB] ^= 0x01;
  driver.display(bus, fb.data(), nullptr, RefreshMode::Fast, false);
  assert(bus.luts.empty() && "back on the built-in waveform: no register tables");
  assert(uc8179E1001SetClearFrames(FREEINK_E1001_CLEAR_FRAMES));

  // Deep sleep powers down and loses controller RAM: the next fast request is
  // promoted to a full refresh.
  driver.deepSleep(bus);
  assert(!bus.powered && bus.deepSleeps == 1);
  assert(bus.commands.back() == 0x07 && bus.lastPayload == std::vector<uint8_t>{0xA5});
  driver.begin(bus);
  fb[0] ^= 0xFF;
  driver.display(bus, fb.data(), nullptr, RefreshMode::Fast, true);
  assert(!bus.partialAtRefresh && bus.newAtRefresh == fb && "fast after deep sleep must be a full refresh");
  assert(!bus.powered && "turnOff=true powers the panel down after a full refresh");

  // displayWindow before a valid baseline falls back to a full refresh.
  driver.requestResync(0);
  const unsigned before = bus.refreshes;
  driver.displayWindow(bus, fb.data(), nullptr, 0, 0, 8, 8, false);
  assert(bus.refreshes == before + 1 && !bus.partialAtRefresh);

  // Deferred full: start may not wait or sync OLD. The facade can redraw the
  // live buffer, then supplies a retained snapshot at finish (at a different address).
  assert(driver.supportsAsyncDisplay());
  const unsigned waits = bus.refreshWaits;
  assert(driver.displayStart(bus, fb.data(), nullptr, RefreshMode::Full, false));
  assert(bus.refreshWaits == waits);
  const auto snapshot = fb;
  for (size_t i = 0; i < bytes; ++i) assert(bus.oldPlane[i] == static_cast<uint8_t>(~snapshot[i]));
  fb[10 * WB + 20] ^= 0xFF;
  driver.displayFinish(bus, snapshot.data());
  assert(bus.refreshWaits == waits + 1 && bus.oldPlane == snapshot);
  const auto commandsAfterFinish = bus.commands.size();
  driver.displayFinish(bus, snapshot.data());
  assert(bus.commands.size() == commandsAfterFinish && "finish is a no-op without a pending refresh");

  // The next dirty box is against the frame just shown, not the redrawn live buffer.
  const unsigned partialWaits = bus.refreshWaits;
  assert(driver.displayStart(bus, fb.data(), nullptr, RefreshMode::Fast, false));
  assert(bus.refreshWaits == partialWaits);
  assert(bus.ptl == std::vector<uint8_t>({0, 160, 0, 167, 0, 10, 0, 10, 1}));
  assert(bus.oldPlane == snapshot && "OLD must not be written before BUSY completes");
  const auto partialSnapshot = fb;
  fb[11 * WB + 21] ^= 0xFF;
  driver.displayFinish(bus, partialSnapshot.data());
  assert(bus.refreshWaits == partialWaits + 1);
  assert(bus.oldPlane == std::vector<uint8_t>({partialSnapshot[10 * WB + 20]}));
  assert(!bus.partialWindow && "finish must exit partial mode after OLD sync");
  assert(driver.displayStart(bus, fb.data(), nullptr, RefreshMode::Fast, false));
  assert(bus.ptl == std::vector<uint8_t>({0, 168, 0, 175, 0, 11, 0, 11, 1}));
  driver.displayFinish(bus, fb.data());
  const auto unchangedCommands = bus.commands.size();
  assert(!driver.displayStart(bus, fb.data(), nullptr, RefreshMode::Fast, false));
  driver.displayFinish(bus, fb.data());
  assert(bus.commands.size() == unchangedCommands && "unchanged async update has no pending work");

  // Full power-off is deferred until OLD has been synced; sleep/wake still forces a full.
  assert(driver.displayStart(bus, fb.data(), nullptr, RefreshMode::Full, true));
  assert(bus.powered);
  driver.displayFinish(bus, fb.data());
  assert(!bus.powered && bus.oldPlane == fb);
  driver.deepSleep(bus);
  driver.begin(bus);
  assert(driver.displayStart(bus, fb.data(), nullptr, RefreshMode::Fast, false));
  assert(!bus.partialAtRefresh);
  driver.displayFinish(bus, fb.data());

  // Windowed calls stay blocking; invalid windows do not underflow into huge transfers.
  const unsigned invalidBefore = bus.refreshes;
  driver.displayWindow(bus, fb.data(), nullptr, 800, 0, 8, 8, false);
  driver.displayWindow(bus, fb.data(), nullptr, 0, 0, 0, 8, false);
  assert(bus.refreshes == invalidBefore);
  driver.displayWindow(bus, fb.data(), nullptr, 797, 479, 20, 20, false);
  assert(bus.ptl == std::vector<uint8_t>({3, 24, 3, 31, 1, 223, 1, 223, 1}));
  assert(bus.oldPlane == std::vector<uint8_t>({fb[bytes - 1]}));

  std::cout << "E1001 UC8179: full, windowed fast, waveform switch, deferred snapshot sync and deep sleep passed\n";
  return 0;
}
