// Quick refresh on X4 Pro / X4 Classic glass that no device test has tuned (beta levels): every controller the
// boards ship with (SSD1677, UC8179, UC8279) reports untuned, offers three Fast frame counts, keeps the panel's own
// waveform for Clear and holds the rails between typing frames until powerOffBetweenFrames. The tuned UC8279 ZHX
// glass of the X4 Pro keeps its Clean / Fast.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>
#define private public
#include "FreeInkDisplay.h"
#include "src/driver/Ssd1677Driver.h"
#include "src/driver/Uc8179Driver.h"
#include "src/driver/Uc8279X4Driver.h"
#undef private

using namespace freeink;
using Bytes = std::vector<uint8_t>;

static Bytes page(unsigned marks) {
  Bytes b(48000, 0xFF);  // white with a few black bytes: text, not a dark frame
  for (unsigned i = 0; i < marks; ++i) b[1000 + i * 97] = 0x00;
  return b;
}

static unsigned count(const EpdBus& bus, uint8_t command) {
  unsigned n = 0;
  for (const auto& w : bus.writes) n += w.command == command;
  return n;
}

static bool wrote(const EpdBus& bus, uint8_t command, uint8_t value) {
  for (const auto& w : bus.writes)
    if (w.command == command && !w.bytes.empty() && w.bytes[0] == value) return true;
  return false;
}

static const Bytes* last(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command) return &i->bytes;
  return nullptr;
}

static void testUc8279() {
  using BoardConfig::Board;
  // Tuned: the X4 Pro's ZHX glass.
  BoardConfig::ACTIVE.board = Board::XteinkX4Pro;
  BoardConfig::ACTIVE.displayControllerVariant = 0x68;
  {
    Uc8279X4Driver d;
    assert(d.supportsQuickRefresh() && d.quickRefreshTuned() && d.quickBetaFrames(1) == 0);
  }
  // Untuned: other UC8279 glass on the X4 Pro, and the X4 Classic (any variant).
  for (auto board : {Board::XteinkX4Pro, Board::XteinkX4Classic}) {
    BoardConfig::ACTIVE.board = board;
    BoardConfig::ACTIVE.displayControllerVariant = board == Board::XteinkX4Pro ? 0x02 : 0x68;
    EpdBus bus;
    Uc8279X4Driver d;
    assert(d.supportsQuickRefresh() && !d.quickRefreshTuned());
    assert(d.quickBetaFrames(1) == 14 && d.quickBetaFrames(2) == 10 && d.quickBetaFrames(3) == 8 &&
           d.quickBetaFrames(0) == 0 && d.quickBetaFrames(4) == 0);
    d.begin(bus);
    const Bytes a = page(4), b = page(9), c = page(15);
    d.display(bus, a.data(), nullptr, RefreshMode::Full, true);   // the first frame: a full clean
    // Clear: the panel's own partial (no tables), rails held although the caller asks for power-off.
    d.setQuickRefresh(QuickRefresh::Clear);
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(count(bus, 0x22) == 0 && count(bus, 0x23) == 0 && count(bus, 0x02) == 0 && d._isScreenOn &&
           "beta Clear: panel's own waveform, rails held");
    // Fast at a beta level: the short waveform with that many frames, rails held.
    assert(d.setQuickFrames(d.quickBetaFrames(2)));
    d.setQuickRefresh(QuickRefresh::Fast);
    bus.clear();
    d.display(bus, c.data(), nullptr, RefreshMode::Fast, true);
    const Bytes* toWhite = last(bus, 0x22);
    assert(toWhite && (*toWhite)[1] == ((2 << 6) | 10) && count(bus, 0x02) == 0 && "beta Fast: 10 frames");
    // The X4 Classic leaves PLL alone, as its stock firmware does.
    assert((count(bus, 0x30) == 0) == (board == Board::XteinkX4Classic));
    bus.clear();
    d.powerOffBetweenFrames(bus);
    assert(count(bus, 0x02) == 1 && !d._isScreenOn);
    d.setQuickRefresh(QuickRefresh::Off);
    free(d._grayBase);
    free(d._typPrev);
  }
}

static void testSsd1677() {
  using BoardConfig::Board;
  BoardConfig::ACTIVE.board = Board::Sticky;
  {
    Ssd1677Driver d;
    assert(d.quickRefreshTuned() && d.quickBetaFrames(1) == 0);   // the Sticky keeps Clean / Fast
  }
  for (auto board : {Board::XteinkX4Pro, Board::XteinkX4Classic}) {
    BoardConfig::ACTIVE.board = board;
    EpdBus bus;
    Ssd1677Driver d;
    assert(d.supportsQuickRefresh() && !d.quickRefreshTuned());
    assert(d.quickBetaFrames(1) == 16 && d.quickBetaFrames(2) == 12 && d.quickBetaFrames(3) == 8);
    assert(d.quickClearFrames() == 0 && !d.setQuickClearFrames(20) && d.quickRateHz() == 100);
    d.begin(bus);
    const Bytes a = page(4), b = page(9), c = page(15);
    d.display(bus, a.data(), nullptr, RefreshMode::Fast, true);   // promoted to the first clean
    // Clear: the stock partial (0xFC), no short table, no power-down.
    d.setQuickRefresh(QuickRefresh::Clear);
    bus.clear();
    d.display(bus, b.data(), a.data(), RefreshMode::Fast, true);
    assert(wrote(bus, 0x22, 0xFC) && !wrote(bus, 0x22, 0x03) && count(bus, 0x32) == 0 && d._isScreenOn &&
           "beta Clear: vendor partial, rails held");
    // Fast at a beta level: both planes whole, the short table with that many frames, bare 0x0C.
    assert(d.setQuickFrames(d.quickBetaFrames(3)));
    d.setQuickRefresh(QuickRefresh::Fast);
    bus.clear();
    d.display(bus, c.data(), b.data(), RefreshMode::Fast, true);
    const Bytes* lut = last(bus, 0x32);
    assert(lut && lut->size() == 105 && (*lut)[50] == 8 && wrote(bus, 0x22, 0x0C) && !wrote(bus, 0x22, 0x03));
    assert(last(bus, 0x24)->size() == 48000 && last(bus, 0x26)->size() == 48000 && "both planes whole");
    assert(!wrote(bus, 0x22, 0xB0) && "the stock partial already loaded the OTP voltages");
    // A dark frame keeps the vendor partial.
    const Bytes dark(48000, 0x00);
    bus.clear();
    d.display(bus, dark.data(), c.data(), RefreshMode::Fast, true);
    assert(count(bus, 0x32) == 0 && wrote(bus, 0x22, 0xFC) && !wrote(bus, 0x22, 0x03));
    bus.clear();
    d.powerOffBetweenFrames(bus);
    assert(wrote(bus, 0x22, 0x03) && !d._isScreenOn);
    d.setQuickRefresh(QuickRefresh::Off);
  }
}

static void testUc8179() {
  using BoardConfig::Board;
  for (auto board : {Board::XteinkX4Pro, Board::XteinkX4Classic}) {
    BoardConfig::ACTIVE.board = board;
    EpdBus bus;
    Uc8179Driver d;
    assert(d.supportsQuickRefresh() && !d.quickRefreshTuned());
    assert(d.quickBetaFrames(1) == 32 && d.quickBetaFrames(2) == 24 && d.quickBetaFrames(3) == 16);
    d.begin(bus);
    const Bytes a = page(4), b = page(9), c = page(15);
    d.display(bus, a.data(), nullptr, RefreshMode::Full, true);
    // Clear: the panel's own partial (PSR REG cleared, no tables), rails held.
    d.setQuickRefresh(QuickRefresh::Clear);
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(count(bus, 0x22) == 0 && count(bus, 0x02) == 0 && count(bus, 0x30) == 0 && d._isScreenOn &&
           "beta Clear: panel's own waveform, rails held");
    // Fast: PLL 0x0F, KW to white / WK to black for the level's frames, PLL back to 50 Hz after, rails held.
    assert(d.setQuickFrames(d.quickBetaFrames(2)));
    d.setQuickRefresh(QuickRefresh::Fast);
    bus.clear();
    d.display(bus, c.data(), nullptr, RefreshMode::Fast, true);
    const Bytes* kw = last(bus, 0x22);
    const Bytes* wk = last(bus, 0x23);
    assert(kw && kw->size() == 42 && (*kw)[0] == 0x80 && (*kw)[1] == 24 && (*kw)[5] == 1);
    assert(wk && (*wk)[0] == 0x40 && (*wk)[1] == 24);
    assert(last(bus, 0x21) && (*last(bus, 0x21))[0] == 0x00 && "unchanged pixels see no drive");
    assert(wrote(bus, 0x30, 0x0F) && last(bus, 0x30) && (*last(bus, 0x30))[0] == 0x06 && count(bus, 0x02) == 0);
    assert(wrote(bus, 0x00, 0x3F) && "PSR REG=1 for the register tables");
    // A dark frame keeps the panel's own waveform.
    const Bytes dark(48000, 0x00);
    bus.clear();
    d.display(bus, dark.data(), nullptr, RefreshMode::Fast, true);
    assert(count(bus, 0x22) == 0 && count(bus, 0x30) == 0 && count(bus, 0x02) == 0);
    bus.clear();
    d.powerOffBetweenFrames(bus);
    assert(count(bus, 0x02) == 1 && !d._isScreenOn);
    // Quick refresh off: the caller's power-off is honoured again.
    d.setQuickRefresh(QuickRefresh::Off);
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(count(bus, 0x02) == 1);
#if defined(BOARD_HAS_PSRAM)
    free(d._grayBase);
#endif
  }
  // Other boards have no quick refresh on this driver.
  BoardConfig::ACTIVE.board = Board::XteinkX4;
  Uc8179Driver d;
  assert(!d.supportsQuickRefresh() && d.quickBetaFrames(1) == 0);
}

int main() {
  testUc8279();
  testSsd1677();
  testUc8179();
  std::puts("X4 Pro / X4 Classic beta quick refresh (SSD1677, UC8179, UC8279) passed");
}
