#include "Uc8179E1001Driver.h"

#include <BoardConfig.h>
#if FREEINK_DRIVER_UC8179_E1001

#include <Arduino.h>

#include <esp_heap_caps.h>
#include <stdlib.h>
#include <string.h>

namespace freeink {
namespace {

constexpr uint8_t CMD_PSR = 0x00;
constexpr uint8_t CMD_PWR = 0x01;
constexpr uint8_t CMD_POF = 0x02;
constexpr uint8_t CMD_PON = 0x04;
constexpr uint8_t CMD_BTST = 0x06;
constexpr uint8_t CMD_DSLP = 0x07;
constexpr uint8_t CMD_DTM1 = 0x10;  // OLD plane (KW mode)
constexpr uint8_t CMD_DRF = 0x12;
constexpr uint8_t CMD_DTM2 = 0x13;  // NEW plane (KW mode)
constexpr uint8_t CMD_DUSPI = 0x15;
constexpr uint8_t CMD_CDI = 0x50;
constexpr uint8_t CMD_TCON = 0x60;
constexpr uint8_t CMD_TRES = 0x61;
constexpr uint8_t CMD_PTL = 0x90;
constexpr uint8_t CMD_PTIN = 0x91;
constexpr uint8_t CMD_PTOUT = 0x92;
constexpr uint8_t CMD_CCSET = 0xE0;
constexpr uint8_t CMD_PWS = 0xE3;
constexpr uint8_t CMD_TSSET = 0xE5;
constexpr uint8_t CMD_LUTC = 0x20;  // VCOM, then 0x21 WW, 0x22 KW, 0x23 WK, 0x24 KK, 0x25 border

constexpr uint8_t TSSET_FULL = 0x5A;
constexpr uint8_t TSSET_PARTIAL = 0x6E;

// The typing waveform behind QuickRefresh::Fast: one phase of 24 frames at 200 Hz (PLL 0x0F), 120 ms of ink and
// about 180 ms from DRF to idle. Tested on a real unit 2026-12-13 with the cell-block cursor: at 50 Hz one phase of
// 8 frames (160 ms of ink) took 282 ms, and the same ink at 200 Hz 208 ms (the controller's fixed frames around the
// waveform shrink with the frame period); at 200 Hz 24 frames stayed clean, 16 (80 ms) and 8 looked instant but too
// ghosty. Two phases needed twice the time. Clear frames (menus, the first frame after one) and a full refresh
// remove what traces stay. 16 two-phase frames at 50 Hz was the 3.0.5 Fast.
#ifndef FREEINK_E1001_FAST_FRAMES
#define FREEINK_E1001_FAST_FRAMES 24
#endif
constexpr uint8_t kFastFrames = FREEINK_E1001_FAST_FRAMES;
static_assert(FREEINK_E1001_FAST_FRAMES >= 8 && FREEINK_E1001_FAST_FRAMES <= 64,
              "E1001 Fast runs 8..64 frames at 200 Hz");

uint8_t g_fastFrames = kFastFrames;   // setQuickFrames (test builds) changes it until restart
uint8_t fastFrames() { return g_fastFrames; }
// Clear (QuickRefresh::Clear, menus and the first note frame after one): the same one-phase register waveform at the
// same rate with more frames, or 0 = the panel's own partial waveform (OTP, about 900 ms). setQuickClearFrames
// (test builds) changes it until restart.
uint8_t g_clearFrames = FREEINK_E1001_CLEAR_FRAMES;
// Fast's shape: one phase, the drive alone (as the X4 Pro's quick waveform; the default), or two phases, a
// charge-balancing push the other way first (nextQuickShape, test builds): twice the time for the same frame count.
bool g_onePhase = true;

bool g_fast = false;         // uc8179E1001SetFastWaveform
bool g_modeChanged = false;  // the next fast update re-initialises with the other waveform
// The partial waveform the next frame uses: register frames, or 0 for the panel's own.
uint8_t activeFrames() { return g_fast ? g_fastFrames : g_clearFrames; }
// Fast's frame rate (PLL 0x30): 200 Hz; nextQuickRate (test builds) steps through the others. The Fast path writes
// PLL; once it has, every other initialisation writes the controller's default (50 Hz) back, so Clear and full
// refreshes run as the panel's own waveforms expect.
constexpr uint8_t kRateCodes[] = {0x06, 0x08, 0x0B, 0x0D, 0x0E, 0x0F};
constexpr uint16_t kRateHz[] = {50, 70, 100, 130, 150, 200};
constexpr uint8_t kDefaultRateIdx = 5;   // 200 Hz
uint8_t g_rateIdx = kDefaultRateIdx;
bool g_rateTouched = false;
#if FREEINK_E1001_TUNING
bool g_wholeScan = false;    // uc8179E1001SetWholeScan: partial-window RAM writes, refresh outside PTIN
#endif
E1001LastRefresh g_last;     // uc8179E1001LastRefresh

class Uc8179E1001Driver : public PanelDriver {
 public:
  // Geometry comes from the board profile (800x480 on the E1001).
  Uc8179E1001Driver()
      : _w(BoardConfig::ACTIVE.displayWidth),
        _h(BoardConfig::ACTIVE.displayHeight),
        _wb(BoardConfig::ACTIVE.displayWidth / 8),
        _bytes(static_cast<uint32_t>(BoardConfig::ACTIVE.displayWidth / 8) * BoardConfig::ACTIVE.displayHeight) {}

  const char* controllerName() const override { return "UC8179"; }
  uint32_t spiHz() const override {
#if FREEINK_E1001_TUNING && defined(FREEINK_E1001_TEST_SPI_HZ)
    static_assert(FREEINK_E1001_TEST_SPI_HZ >= 4000000 && FREEINK_E1001_TEST_SPI_HZ <= 10000000);
    return FREEINK_E1001_TEST_SPI_HZ;
#endif
    return BoardConfig::ACTIVE.displaySpiHz != 0 ? BoardConfig::ACTIVE.displaySpiHz : 4000000;
  }
  BusyPolarity busyPolarity() const override { return BusyPolarity::UcIdleHigh; }
  PanelGeometry geometry() const override { return {_w, _h, _wb, _bytes}; }

  void begin(EpdBus& bus) override {
    bus.reset(100);
    bus.waitBusy(" e1001_reset");
    _powered = false;
    _partialMode = false;
    _oldValid = false;
  }

  void deepSleep(EpdBus& bus) override {
    powerOff(bus);
    bus.cmd(CMD_DSLP);
    bus.data(0xA5);
    _oldValid = false;  // RAM contents are lost in deep sleep
  }

  void requestResync(uint8_t) override { _oldValid = false; }
  void skipInitialResync() override {}

  bool supportsAsyncDisplay() const override { return true; }

  // Quick refresh: Fast is the short register waveform, Clear and Off the panel's built-in partial waveform. Either
  // way only the changed box is refreshed and the rails stay up between frames, until powerOffBetweenFrames.
  bool supportsQuickRefresh() const override { return true; }
  void setQuickRefresh(QuickRefresh mode) override { uc8179E1001SetFastWaveform(mode == QuickRefresh::Fast); }
  uint8_t quickFrames() const override { return fastFrames(); }
  bool setQuickFrames(uint8_t frames) override { return uc8179E1001SetFastFrames(frames); }
  const char* quickShape() const override { return g_onePhase ? "one phase" : "two phases"; }
  bool nextQuickShape() override {
    g_onePhase = !g_onePhase;
    g_modeChanged = true;  // reload on the next changed frame, never touch SPI during BUSY
    return true;
  }
  int16_t quickClearFrames() const override { return g_clearFrames; }
  bool setQuickClearFrames(uint8_t frames) override { return uc8179E1001SetClearFrames(frames); }
  uint16_t quickRateHz() const override { return kRateHz[g_rateIdx]; }
  bool nextQuickRate() override {
    const uint8_t next = static_cast<uint8_t>((g_rateIdx + 1) % (sizeof(kRateHz) / sizeof(kRateHz[0])));
    // The same ink time at the new rate: frames x period stays as it was.
    auto rescale = [&](uint8_t n) {
      uint32_t f = (static_cast<uint32_t>(n) * kRateHz[next] + kRateHz[g_rateIdx] / 2) / kRateHz[g_rateIdx];
      return static_cast<uint8_t>(f < 2 ? 2 : f > 200 ? 200 : f);
    };
    g_fastFrames = rescale(g_fastFrames);
    if (g_clearFrames) g_clearFrames = rescale(g_clearFrames);
    g_rateIdx = next;
    g_modeChanged = true;
    return true;
  }
  void powerOffBetweenFrames(EpdBus& bus) override {
    if (_pending || !_powered) return;
    powerOff(bus);  // the next partial re-initialises (PON costs one wait)
  }

  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override {
    if (displayStart(bus, fb, prev, mode, turnOff)) displayFinish(bus, fb);
  }

  bool displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t*, RefreshMode mode, bool turnOff) override {
    if (!fb) return false;
    _startedUs = micros();
    if (mode == RefreshMode::Fast && _oldValid && _shown) {
      uint16_t x, y, w, h;
      if (!dirtyBox(fb, x, y, w, h)) return false;
      partialStart(bus, fb, x, y, w, h);
      // Preserve the existing partial-update policy: stay powered between updates.
      _pendingTurnOff = false;
    } else {
      fullStart(bus, fb);
      _pendingTurnOff = turnOff;
    }
    return true;
  }

  void displayFinish(EpdBus& bus, const uint8_t* fb) override {
    if (!_pending) return;
    const uint32_t waitStartedUs = micros();
    bus.waitRefreshComplete(_pendingPartial ? " e1001_DRF_part" : " e1001_DRF_full");
    const uint32_t idleUs = micros();
    if (_pendingPartial) {
      bus.cmd(CMD_PTOUT);
      bus.cmd(CMD_PTIN);
      setWindow(bus, _pendingX, _pendingY, _pendingCols * 8, _pendingH);
    }
    // Use the frame re-supplied at finish, never a cached pointer to the live framebuffer.
    // The facade retains this snapshot while the application draws the next frame.
    streamRows(bus, CMD_DTM1, fb, _pendingX / 8, _pendingCols, _pendingY, _pendingH, false);
    if (_pendingPartial) bus.cmd(CMD_PTOUT);
    _oldValid = true;
    const uint32_t syncedUs = micros();
    remember(fb);
    if (_pendingTurnOff) powerOff(bus);
    _pending = false;
    const uint32_t finishedUs = micros();
#if FREEINK_E1001_PROFILE
    Serial.printf("[E1001] %s waveform=%s frames=%u window=%u,%u,%u,%u "
                  "setup_us=%u push_us=%u trigger_to_finish_us=%u wait_us=%u sync_us=%u finish_us=%u cycle_us=%u\n",
                  _pendingPartial ? "partial" : "full", _pendingPartial && _pendingFast ? "register" : "OTP",
                  _pendingPartial && _pendingFast ? unsigned(_pendingFrames) : 0u,
                  unsigned(_pendingX), unsigned(_pendingY), unsigned(_pendingCols * 8), unsigned(_pendingH),
                  unsigned(_pushStartedUs - _startedUs), unsigned(_triggeredUs - _pushStartedUs),
                  unsigned(idleUs - _triggeredUs), unsigned(idleUs - waitStartedUs), unsigned(syncedUs - idleUs),
                  unsigned(finishedUs - syncedUs), unsigned(finishedUs - _startedUs));
#else
    (void)waitStartedUs;
#endif
    g_last.partial = _pendingPartial;
    g_last.fast = _pendingPartial && _pendingFast;
    g_last.frames = g_last.fast ? _pendingFrames : 0;
    g_last.whole = _pendingWhole;
    g_last.x = _pendingX;
    g_last.y = _pendingY;
    g_last.w = static_cast<uint16_t>(_pendingCols * 8);
    g_last.h = _pendingH;
    g_last.setupUs = _pushStartedUs - _startedUs;
    g_last.pushUs = _triggeredUs - _pushStartedUs;
    g_last.busyUs = idleUs - _triggeredUs;
    g_last.syncUs = syncedUs - idleUs;
    g_last.cycleUs = finishedUs - _startedUs;
    g_last.rateHz = g_last.fast ? kRateHz[g_rateIdx] : 0;
    g_last.clear = _pendingPartial && _pendingClear;
    g_last.seq++;
  }

  void displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y, uint16_t w,
                     uint16_t h, bool turnOff) override {
    if (!fb || !w || !h || x >= _w || y >= _h) return;
    if (!_oldValid) {
      display(bus, fb, prev, RefreshMode::Full, turnOff);
      return;
    }
    // Keep the window path blocking, as required by the facade's window API.
    if (w > _w - x) w = _w - x;
    if (h > _h - y) h = _h - y;
    _startedUs = micros();
    partialStart(bus, fb, x, y, w, h);
    _pendingTurnOff = false;
    displayFinish(bus, fb);
  }

 private:
  const uint16_t _w;
  const uint16_t _h;
  const uint16_t _wb;
  const uint32_t _bytes;
  bool _powered = false;
  bool _partialMode = false;
  bool _oldValid = false;
  bool _shown = false;          // _shadow holds the frame the panel is showing
  uint8_t* _shadow = nullptr;   // copy of the last frame sent, to find what changed
  bool _pending = false;
  bool _pendingPartial = false;
  bool _pendingTurnOff = false;
  uint16_t _pendingX = 0, _pendingY = 0, _pendingCols = 0, _pendingH = 0;
  bool _pendingWhole = false;   // this partial refreshed the whole screen (uc8179E1001SetWholeScan)
  bool _pendingFast = false;
  bool _pendingClear = false;
  uint8_t _pendingFrames = 0;
  bool _loadedReg = false;      // the partial mode runs a register waveform (else the panel's own)
  uint8_t _loadedFrames = 0;    // the register tables hold this many frames
  uint32_t _startedUs = 0, _pushStartedUs = 0, _triggeredUs = 0;

  void trigger(EpdBus& bus, bool partial, uint16_t x, uint16_t y, uint16_t cols, uint16_t h) {
    if (!partial) _pendingWhole = false;
    _pendingPartial = partial;
    _pendingX = x;
    _pendingY = y;
    _pendingCols = cols;
    _pendingH = h;
    bus.cmd(CMD_DRF);
    _pending = true;
    _pendingFast = activeFrames() > 0;   // a register waveform (Fast, or a quick Clear)
    _pendingFrames = activeFrames();
    _pendingClear = !g_fast;
    _triggeredUs = micros();
  }

  void remember(const uint8_t* fb) {
    if (!_shadow) {
      _shadow = static_cast<uint8_t*>(heap_caps_malloc(_bytes, MALLOC_CAP_SPIRAM));
      if (!_shadow) _shadow = static_cast<uint8_t*>(malloc(_bytes));
    }
    if (_shadow) {
      memcpy(_shadow, fb, _bytes);
      _shown = true;
    }
  }

  // Bounding box (byte-aligned columns) of what differs from the last frame; false if nothing did.
  bool dirtyBox(const uint8_t* fb, uint16_t& x, uint16_t& y, uint16_t& w, uint16_t& h) {
    int y0 = -1, y1 = -1, b0 = _wb, b1 = -1;
    for (uint16_t r = 0; r < _h; r++) {
      const uint8_t* a = fb + static_cast<uint32_t>(r) * _wb;
      const uint8_t* b = _shadow + static_cast<uint32_t>(r) * _wb;
      if (memcmp(a, b, _wb) == 0) continue;
      if (y0 < 0) y0 = r;
      y1 = r;
      int i = 0;
      while (a[i] == b[i]) i++;
      int j = _wb - 1;
      while (a[j] == b[j]) j--;
      if (i < b0) b0 = i;
      if (j > b1) b1 = j;
    }
    if (y0 < 0) return false;
    x = static_cast<uint16_t>(b0 * 8);
    w = static_cast<uint16_t>((b1 - b0 + 1) * 8);
    y = static_cast<uint16_t>(y0);
    h = static_cast<uint16_t>(y1 - y0 + 1);
    return true;
  }

  // Register waveform (GxEPD2 GDEY075T7 recipe, shortened): charge-balancing pre-phase, then the drive.
  void writeLut(EpdBus& bus, uint8_t reg, uint8_t levels, uint8_t frames) {
    bus.cmd(reg);
    for (int i = 0; i < 42; i++) {
      uint8_t b = 0;
      if (i == 0) b = levels;
      else if (i == 3 || (i == 1 && !g_onePhase)) b = frames;   // i == 1: the pre-phase, i == 3: the drive
      else if (i == 5) b = 1;
      bus.data(b);
    }
  }
  void loadRegisterWaveform(EpdBus& bus, uint8_t frames) {
    bus.cmd(0x30);  // PLL: the register waveforms' frame rate
    bus.data(kRateCodes[g_rateIdx]);
    g_rateTouched = g_rateIdx != 0;
    bus.cmd(CMD_PSR);
    bus.data(0x3F);  // KW mode, LUT from registers
    bus.cmd(CMD_CDI);
    bus.data(0x39);
    bus.data(0x07);
    writeLut(bus, CMD_LUTC, 0x00, frames);
    writeLut(bus, 0x21, 0x00, frames);
    writeLut(bus, 0x22, 0x5A, frames);
    writeLut(bus, 0x23, 0x84, frames);
    writeLut(bus, 0x24, 0x00, frames);
    writeLut(bus, 0x25, 0x00, frames);
    _loadedFrames = frames;
  }

  void initCommon(EpdBus& bus) {
    if (g_rateTouched) {  // a tuned Fast rate is not left for Clear or a full refresh
      bus.cmd(0x30);
      bus.data(kRateCodes[0]);
    }
    bus.cmd(CMD_PSR);
    bus.data(0x1F);  // KW mode, OTP LUT, scan up, shift right
    bus.cmd(CMD_PWR);
    bus.data(0x07);
    bus.data(0x07);
    bus.data(0x3F);
    bus.data(0x3F);
    bus.data(0x09);
    bus.cmd(CMD_BTST);
    bus.data(0x17);
    bus.data(0x17);
    bus.data(0x28);
    bus.data(0x17);
    bus.cmd(CMD_TRES);
    bus.data(_w >> 8);
    bus.data(_w & 0xFF);
    bus.data(_h >> 8);
    bus.data(_h & 0xFF);
    bus.cmd(CMD_DUSPI);
    bus.data(0x00);
    bus.cmd(CMD_CDI);
    bus.data(0x29);
    bus.data(0x07);
    bus.cmd(CMD_TCON);
    bus.data(0x22);
    bus.cmd(CMD_PWS);
    bus.data(0x22);
  }

  void powerOn(EpdBus& bus) {
    if (_powered) return;
    bus.cmd(CMD_PON);
    bus.waitBusy(" e1001_PON");
    _powered = true;
  }

  void powerOff(EpdBus& bus) {
    if (!_powered) return;
    bus.cmd(CMD_POF);
    bus.waitBusy(" e1001_POF");
    _powered = false;
    _partialMode = false;
  }

  // Stream rows [y, y+h) x bytes [xb, xb+cols) of `fb` into plane `ramCmd`, optionally complemented.
  void streamRows(EpdBus& bus, uint8_t ramCmd, const uint8_t* fb, uint16_t xb, uint16_t cols, uint16_t y,
                  uint16_t h, bool invert) {
    uint8_t chunk[128];  // one 800-px row per write; wider panels take several
    bus.cmd(ramCmd);
    auto txn = bus.beginTxn();
    for (uint16_t r = 0; r < h; r++) {
      const uint8_t* src = fb + static_cast<uint32_t>(y + r) * _wb + xb;
      if (invert) {
        for (uint16_t i = 0; i < cols; i += sizeof(chunk)) {
          const uint16_t n = static_cast<uint16_t>(cols - i) < sizeof(chunk) ? static_cast<uint16_t>(cols - i)
                                                                         : static_cast<uint16_t>(sizeof(chunk));
          for (uint16_t k = 0; k < n; k++) chunk[k] = static_cast<uint8_t>(~src[i + k]);
          txn.writeBytes(chunk, n);
        }
      } else {
        txn.writeBytes(src, cols);
      }
    }
  }

  void setWindow(EpdBus& bus, uint16_t xs, uint16_t y, uint16_t cols8, uint16_t h) {
    const uint16_t xe = static_cast<uint16_t>((xs + cols8 - 1) | 7);
    const uint16_t ye = static_cast<uint16_t>(y + h - 1);
    bus.cmd(CMD_PTL);
    bus.data(xs >> 8);
    bus.data(xs & 0xFF);
    bus.data(xe >> 8);
    bus.data(xe & 0xFF);
    bus.data(y >> 8);
    bus.data(y & 0xFF);
    bus.data(ye >> 8);
    bus.data(ye & 0xFF);
    bus.data(0x01);  // PT_SCAN: all rows (scanning only the window's rows was no faster, 2026-12-13)
  }

  // Flashing refresh: OLD plane = complement of the new frame, so every pixel is driven.
  void fullStart(EpdBus& bus, const uint8_t* fb) {
    powerOff(bus);  // re-init needs the booster off; also drops partial mode
    initCommon(bus);
    powerOn(bus);
    _pushStartedUs = micros();
    streamRows(bus, CMD_DTM2, fb, 0, _wb, 0, _h, false);
    streamRows(bus, CMD_DTM1, fb, 0, _wb, 0, _h, true);
    bus.cmd(CMD_CCSET);
    bus.data(0x02);
    bus.cmd(CMD_TSSET);
    bus.data(TSSET_FULL);
    trigger(bus, false, 0, 0, _wb, _h);
  }

  // Fast update of one window with the built-in or the register waveform (uc8179E1001SetFastWaveform).
  void partialStart(EpdBus& bus, const uint8_t* fb, uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    // Fast and Clear are both register waveforms (or Clear is the panel's own): switching between two register ones
    // rewrites the tables with the rails up (well under 1 ms); to or from the panel's own re-initialises.
    const uint8_t frames = activeFrames();
    const bool reg = frames > 0;
    if (_partialMode && reg != _loadedReg) powerOff(bus);
    if (!_partialMode) {
      initCommon(bus);
      if (reg) {
        loadRegisterWaveform(bus, frames);
      } else {
        bus.cmd(CMD_CCSET);
        bus.data(0x02);
        bus.cmd(CMD_TSSET);
        bus.data(TSSET_PARTIAL);
      }
      powerOn(bus);
      _partialMode = true;
    } else if (reg && (g_modeChanged || frames != _loadedFrames)) {
      loadRegisterWaveform(bus, frames);
    }
    _loadedReg = reg;
    g_modeChanged = false;
    const uint16_t xs = x & ~7u;
    const uint16_t xe = static_cast<uint16_t>((x + w - 1) | 7);
    const uint16_t cols = static_cast<uint16_t>((xe - xs + 1) / 8);

    _pushStartedUs = micros();
    bus.cmd(CMD_PTIN);
    setWindow(bus, xs, y, static_cast<uint16_t>(cols * 8), h);
    streamRows(bus, CMD_DTM2, fb, xs / 8, cols, y, h, false);
#if FREEINK_E1001_TUNING
    // Whole-screen refresh (GxEPD2's default for this glass, usePartialUpdateWindow = false, "for better image"):
    // the RAM write stays windowed, the waveform runs outside partial mode. Both planes outside the window already
    // hold the shown frame, so only the window's pixels change.
    _pendingWhole = g_wholeScan;
    if (g_wholeScan) bus.cmd(CMD_PTOUT);
#endif
    trigger(bus, true, xs, y, cols, h);
  }
};

}  // namespace

PanelDriver& uc8179E1001Driver() {
  static Uc8179E1001Driver instance;
  return instance;
}

void uc8179E1001SetFastWaveform(bool fast) {
  if (fast == g_fast) return;
  g_fast = fast;
  g_modeChanged = true;
}

bool uc8179E1001SetFastFrames(uint8_t frames) {
  if (frames < 2 || frames > 120) return false;   // test builds tune it; frames x period is the ink time
  if (frames != g_fastFrames) {
    g_fastFrames = frames;
    g_modeChanged = true;  // reload on the next changed frame, never touch SPI during BUSY
  }
  return true;
}
uint8_t uc8179E1001FastFrames() { return fastFrames(); }
bool uc8179E1001SetClearFrames(uint8_t frames) {
  if (frames == 1 || frames > 200) return false;   // 0 = the panel's own waveform
  g_clearFrames = frames;                           // picked up by the next partial frame
  return true;
}
#if FREEINK_E1001_TUNING
void uc8179E1001SetWholeScan(bool on) { g_wholeScan = on; }
bool uc8179E1001WholeScan() { return g_wholeScan; }
#endif
const E1001LastRefresh& uc8179E1001LastRefresh() { return g_last; }

}  // namespace freeink

#endif  // FREEINK_DRIVER_UC8179_E1001
