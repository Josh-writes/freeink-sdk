#include "Ssd2677Driver.h"

#include <BoardConfig.h>

#if FREEINK_DEVICE_PICCO || FREEINK_DEVICE_STICKY

#include <cstring>

#include "../lut/Ssd2677Luts.h"
#include "esp_heap_caps.h"

namespace freeink {
namespace {

struct InitCmd {
  uint8_t cmd;
  uint8_t len;
  uint8_t delayMs;
  bool waitBusy;
  uint8_t data[9];
};

// SE0400NQW47 init list (stock table at DROM 0x3c8246b4, run by FUN_4200b868).
constexpr InitCmd kPiccoInit[] = {
    {0x00, 2, 10, false, {0x27, 0x09}},
    {0x83, 9, 0, false, {0x00, 0x00, 0x03, 0x1F, 0x00, 0xC8, 0x02, 0xA8, 0x01}},
    {0x01, 6, 0, false, {0x07, 0xF0, 0x22, 0x20, 0x78, 0x22}},
    {0x06, 4, 0, false, {0x0F, 0x8B, 0x93, 0xC1}},
    {0xE7, 1, 0, false, {0xC1}},
    {0x50, 1, 0, false, {0x77}},
    {0x62, 8, 0, false, {0x98, 0x98, 0x98, 0x75, 0xCA, 0xB2, 0x98, 0x7E}},
    {0xE0, 1, 0, false, {0x10}},
    {0x65, 4, 0, false, {0x00, 0x00, 0x00, 0x00}},
    {0x30, 1, 0, false, {0x04}},
    {0x82, 1, 0, false, {0x28}},
    {0xE9, 1, 0, false, {0x01}},
};

// Sticky SSD2677 init list (Seeed stock v1.2.0, ssd2677_init_otp, table at DROM
// 0x3c292494). No LUT upload: waveforms come from OTP (see latchOtpWaveform).
constexpr InitCmd kStickyInit[] = {
    {0x00, 2, 0, true, {0x2F, 0x0E}},
    {0x06, 4, 0, false, {0x0F, 0x8B, 0x93, 0xC1}},
    {0xE7, 1, 0, false, {0xC1}},
    {0x30, 1, 0, false, {0x08}},
    {0x50, 1, 0, false, {0x77}},
    {0x62, 8, 0, false, {0x76, 0x76, 0x76, 0x5A, 0x9D, 0x8A, 0x76, 0x62}},
    {0x61, 4, 0, false, {0x03, 0x20, 0x02, 0xA8}},
    {0xE0, 1, 0, false, {0x10}},
    {0x65, 4, 0, false, {0x00, 0x00, 0x00, 0x00}},
    {0xE9, 1, 0, true, {0x01}},
};

// Stock's OTP waveform codes (0xE6) for 21..30 C: full 0xEE, partial 0x19.
// Fixed room-temperature bucket. Stock reads the panel temperature
// (CMD 0x40, a half-duplex read the shared SPI bus can't do mid-run) and picks
// E8/EB/EE/F1 and 08/0F/19/23 by <11/11-20/21-30/>=31 C.
constexpr uint8_t OTP_FULL_ROOM = 0xEE;
constexpr uint8_t OTP_FAST_ROOM = 0x19;
constexpr uint8_t OTP_GRAY_ROOM = 0xFA;  // stock: 0xF1 at 15 C and below, else 0xFA
// Sticky text AA: stock has none for this panel, so the overlay pass uploads the
// Picco SE0400NQW47's stock AA waveform (slot 5) over the latched OTP one. It
// was tuned for the Picco's glass, not the Sticky's.
constexpr const unsigned char* kStickyAaLut = lut_picco_se0400_gray;
// Never a stock OTP code: makes the next latch re-run reset + init.
constexpr uint8_t LATCH_REINIT = 0xFF;

bool isSticky() {
#if FREEINK_DEVICE_STICKY
  return BoardConfig::ACTIVE.board == BoardConfig::Board::Sticky;
#else
  return false;
#endif
}

constexpr uint8_t CMD_DATA = 0x10;
constexpr uint8_t CMD_LUT = 0x20;
constexpr uint8_t CMD_POWER_ON = 0x04;
constexpr uint8_t CMD_POWER_OFF = 0x02;
constexpr uint8_t CMD_REFRESH = 0x12;
constexpr uint8_t CMD_DEEP_SLEEP = 0x07;
constexpr uint16_t LUT_LEN = 535;

// 8 pixels of old + new -> two bytes of 2-bit pixels, old in the high bit,
// MSB-first (stock FUN_422869b4).
inline void packPixels(uint8_t oldByte, uint8_t newByte, uint8_t* out) {
  // Spread four bits into the even positions. A 16-byte flash table replaces
  // eight per-pixel shifts for every framebuffer byte, preserving wire order.
  static constexpr uint8_t spread[] = {0x00, 0x01, 0x04, 0x05, 0x10, 0x11, 0x14, 0x15,
                                       0x40, 0x41, 0x44, 0x45, 0x50, 0x51, 0x54, 0x55};
  out[0] = static_cast<uint8_t>((spread[oldByte >> 4] << 1) | spread[newByte >> 4]);
  out[1] = static_cast<uint8_t>((spread[oldByte & 15] << 1) | spread[newByte & 15]);
}

// 6-bit LUT count: value bits 0..5 on byte bits 4,7,6,1,0,3, active-low.
inline int lutCount(uint8_t v) {
  static constexpr uint8_t bits[6] = {4, 7, 6, 1, 0, 3};
  int n = 0;
  for (int i = 0; i < 6; ++i) n |= ((~v >> bits[i]) & 1) << i;
  return n;
}

// The inverse of lutCount (0..63).
inline uint8_t lutCountByte(uint8_t n) {
  static constexpr uint8_t bits[6] = {4, 7, 6, 1, 0, 3};
  uint8_t v = 0xFF;
  for (int i = 0; i < 6; ++i)
    if ((n >> i) & 1) v = static_cast<uint8_t>(v & ~(1u << bits[i]));
  return v;
}

// Quick refresh on the Sticky's SSD2677 (QuickRefresh; MicroSlate 3.0.6, first device test 2026-12-13). Stock fast
// on this Sticky: power on ~90 ms, OTP fast waveform 408 ms, power off ~150 ms, per key. Fast here is the Picco
// SE0400NQW47's own mode3 table (one phase: changing pixels driven white or black, then one settle frame, factory
// VCOM and levels) with its drive frames set, uploaded once while typing, rails held between frames. Clear: the same
// table with more frames, or 0 = the OTP fast waveform with the rails held. Frames run ~20 ms at the init's 0x30 = 0x08
// (the factory's dynamic rate). Device tests 2026-12-13: 0x30 = 0x0B..0x0F and the LUT header's last byte (0x02..0x20)
// left it at ~20 ms. SolarOS documents 0x30 = 1..5 as fixed 25/50/65/75/85 Hz (untried here; the same ink time takes
// the same time, so not a speed-up on its own). Fast 6 ~154 ms a frame (window on), Clean 12 ~301 ms, at 40 MHz SPI.
QuickRefresh g_quickMode = QuickRefresh::Off;
#ifndef FREEINK_STICKY2677_FAST_FRAMES
#define FREEINK_STICKY2677_FAST_FRAMES 6    // device test 2026-12-17: 6 with the row window and the cell block cursor looks right (7 was 2026-12-13's)
#endif
#ifndef FREEINK_STICKY2677_CLEAR_FRAMES
#define FREEINK_STICKY2677_CLEAR_FRAMES 12  // device test 2026-12-13: fewest with no ghosting (OTP fast ~480 ms)
#endif
uint8_t g_quickFast = FREEINK_STICKY2677_FAST_FRAMES;
uint8_t g_quickClear = FREEINK_STICKY2677_CLEAR_FRAMES;
uint8_t g_lastQuickFrames = 0;   // ssd2677LastQuickFrames
uint8_t g_windowMode = 1;   // 1 = a Fast frame sends only the rows that changed (0x83 window, y offset 0; device tested 2026-12-17); 0 off (test key)
uint16_t g_lastRows = 0;
uint32_t g_usStream = 0, g_usPower = 0, g_usWait = 0;   // ssd2677LastQuickUs: the last quick frame's phases

void buildQuickLut(uint8_t out[LUT_LEN], uint8_t frames) {
  memcpy(out, lut_picco_se0400_mode3, LUT_LEN);
  const uint8_t stock = lutCountByte(10);
  for (unsigned t = 0; t < 6; ++t) {
    uint8_t& len = out[7 + t * 88 + 3];   // group 0, phase 0: the drive
    if (len == stock) len = lutCountByte(frames);
  }
}

}  // namespace

int ssd2677LutDose(const unsigned char* lut, unsigned table) {
  // Level byte, active-low: white drive on bits 5/3/1, black on bits 2/0/6 (see Ssd2677Luts.h).
  static constexpr uint8_t white[3] = {5, 3, 1}, black[3] = {2, 0, 6};
  int dose = 0;
  for (unsigned group = 0; group < 8; ++group) {
    const unsigned char* g = lut + 7 + table * 88 + group * 11;
    int net = 0;
    for (unsigned phase = 0; phase < 8; ++phase) {
      if (phase % 4 == 3) continue;
      const uint8_t levels = pgm_read_byte(&g[1 + phase / 4]);
      const int frames = lutCount(pgm_read_byte(&g[3 + phase]));
      if (!((levels >> black[phase % 4]) & 1)) net += frames;
      if (!((levels >> white[phase % 4]) & 1)) net -= frames;
    }
    dose += net * lutCount(pgm_read_byte(&g[0]));
  }
  return dose;
}

uint32_t Ssd2677Driver::spiHz() const {
  if (BoardConfig::ACTIVE.displaySpiHz != 0) return BoardConfig::ACTIVE.displaySpiHz;
  // The Sticky: 40 MHz, as its SSD1677 runs (quick refresh sends the 96,000-byte old+new burst before every frame).
  if (isSticky()) return 40000000;
  return 20000000;
}

PanelGeometry Ssd2677Driver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  return {w, h, static_cast<uint16_t>(w / 8), static_cast<uint32_t>(w / 8) * h};
}

uint8_t ssd2677LastQuickFrames() { return g_lastQuickFrames; }
uint16_t ssd2677LastQuickRows() { return g_lastRows; }
uint8_t ssd2677NextWindowMode() {
  g_windowMode = static_cast<uint8_t>((g_windowMode + 1) % 2);
  return g_windowMode;
}
void ssd2677LastQuickUs(uint32_t& stream, uint32_t& power, uint32_t& wait) {
  stream = g_usStream;
  power = g_usPower;
  wait = g_usWait;
}

bool Ssd2677Driver::supportsQuickRefresh() const { return isSticky(); }
void Ssd2677Driver::setQuickRefresh(QuickRefresh mode) { g_quickMode = mode; }
uint8_t Ssd2677Driver::quickFrames() const { return isSticky() ? g_quickFast : 0; }
bool Ssd2677Driver::setQuickFrames(uint8_t frames) {
  if (!isSticky() || frames < 2 || frames > 63) return false;
  g_quickFast = frames;
  return true;
}
int16_t Ssd2677Driver::quickClearFrames() const { return isSticky() ? g_quickClear : -1; }
bool Ssd2677Driver::setQuickClearFrames(uint8_t frames) {
  if (!isSticky() || frames == 1 || frames > 63) return false;
  g_quickClear = frames;
  return true;
}
uint16_t Ssd2677Driver::quickRateHz() const { return isSticky() ? 50 : 0; }   // measured ~20 ms a frame

void Ssd2677Driver::initPanel(EpdBus& bus) {
  if (isSticky()) {
    // Stock reset: RST low 20 ms, then 10 ms before talking to the panel.
    const int8_t rst = bus.pins().rst;
    digitalWrite(rst, LOW);
    delay(20);
    digitalWrite(rst, HIGH);
    delay(10);
  } else {
    bus.reset();
  }
  bus.waitBusy(" SSD2677 reset");
  const InitCmd* list = isSticky() ? kStickyInit : kPiccoInit;
  const size_t count = isSticky() ? sizeof(kStickyInit) / sizeof(kStickyInit[0]) : sizeof(kPiccoInit) / sizeof(kPiccoInit[0]);
  for (size_t i = 0; i < count; ++i) {
    const InitCmd& c = list[i];
    bus.cmd(c.cmd);
    bus.data(c.data, c.len);
    if (c.delayMs) delay(c.delayMs);
    if (c.waitBusy) bus.waitBusy(" SSD2677 init");
  }
  // Sticky's final command already waits for completion. Keep the final
  // wait for init tables without a per-command wait on their last entry.
  if (!list[count - 1].waitBusy) bus.waitBusy(" SSD2677 init");
  _needsPowerOn = true;
  _latchedWaveform = 0;
  _imageRetained = false;
  _quickLut = 0;   // reset drops the uploaded table and the frame rate
}

// Sticky: select the OTP waveform for the next frame (stock
// ssd2677_latch_*_waveform). Stock re-runs reset + init whenever the waveform
// changes, then latches it before the frame data.
void Ssd2677Driver::latchOtpWaveform(EpdBus& bus, uint8_t code) {
  if (_latchedWaveform != 0 && _latchedWaveform != code) initPanel(bus);
  bus.cmd(0xE0);
  bus.data(0x12);
  bus.cmd(0xE6);
  bus.data(code);
  bus.cmd(0xA5);
  bus.waitBusy(" SSD2677 latch");
  delay(10);
  _latchedWaveform = code;
}

void Ssd2677Driver::begin(EpdBus& bus) {
  initPanel(bus);
  const PanelGeometry g = geometry();
  _textAa.allocate(true, g.widthBytes, g.height);

  _needsInitialFull = true;
  _glassUnknown = true;
  _grayPending = _grayMaskReady = false;
  // Retained old-plane: this panel takes old+new as one 2bpp burst, so the old
  // plane must exactly equal what is physically on the glass. The host can't
  // supply it — CrossPoint builds single-buffer (EINK_DISPLAY_SINGLE_BUFFER_MODE),
  // so `prev` is always null — so the driver keeps its own, exactly like stock
  // (its old buffer at obj+0x1020). Seed it white (0xFF), matching stock's
  // FUN_4200b07c(obj, 0xFF) in panel begin, so the first full clears any image.
  const uint32_t size = geometry().bufferSize;
  if (!_old) _old = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (_old) memset(_old, 0xFF, size);
}

void Ssd2677Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)prev;  // unused: single-buffer host passes null; we track our own old plane
  _textAa.invalidate();
  _imageRetained = false;
  // First paint after init clears the panel with the full waveform (stock forces
  // mode 0 on the first frame).
  if (_needsInitialFull) mode = RefreshMode::Full;
  // Gray pixels left by the last gray pass start opposite their target so the
  // differential waveform drives each of them.
  if (_grayPending && _old && _lsb) {
    for (uint32_t i = 0; i < geometry().bufferSize; ++i)
      _old[i] = (_old[i] & ~_lsb[i]) | (~fb[i] & _lsb[i]);
  }
  _grayPending = false;
  if (isSticky()) {
    // OTP waveforms: a full refresh sends old == new (every pixel driven to its
    // level) and powers off; a fast one diffs against the retained old plane
    // and keeps the rails on (stock).
    // Differential refresh needs a real previous frame. On allocation failure,
    // send old == new with the full waveform so black pixels can still clear.
    const bool fast = mode == RefreshMode::Fast && _old != nullptr;
    const bool quick = fast && g_quickMode != QuickRefresh::Off;
    const uint8_t frames = !quick ? 0 : g_quickMode == QuickRefresh::Fast ? g_quickFast : g_quickClear;
    // A mostly black frame (dark mode) keeps the OTP waveform: short drives are untested light-on-dark.
    uint32_t blackBytes = 0;
    if (frames)
      for (uint32_t i = 0; i < geometry().bufferSize; i += 8) blackBytes += fb[i] == 0x00;
    g_lastQuickFrames = 0;
    if (frames && blackBytes * 2 <= geometry().bufferSize / 8) {
      // A latched OTP waveform is cleared by reset + init before a RAM table runs (as for the AA pass).
      if (_latchedWaveform != 0 && _latchedWaveform != LATCH_REINIT) initPanel(bus);
      const uint32_t t0 = micros();
      // Window experiment: only the rows that changed since the last frame, when a test key switched it on.
      uint16_t rowA = 0, rowB = 0xFFFF;
      if (g_windowMode && g_quickMode == QuickRefresh::Fast) {   // Clean covers the whole panel
        const uint16_t wb = geometry().widthBytes, h = geometry().height;
        uint16_t first = h, last = 0;
        for (uint16_t r = 0; r < h; ++r) {
          if (memcmp(_old + static_cast<uint32_t>(r) * wb, fb + static_cast<uint32_t>(r) * wb, wb) != 0) {
            if (first == h) first = r;
            last = r;
          }
        }
        if (first < h && static_cast<uint16_t>(last - first + 1) < h) {
          rowA = static_cast<uint16_t>(h - 1 - last);   // the panel takes rows bottom-to-top
          rowB = static_cast<uint16_t>(h - 1 - first);
        }
      }
      if (rowB != 0xFFFF) {
        const uint16_t ys = rowA, ye = rowB + 1;
        const uint16_t xe = geometry().width - 1;
        bus.cmd(0x83);
        const uint8_t w[9] = {0x00, 0x00, static_cast<uint8_t>(xe >> 8), static_cast<uint8_t>(xe & 0xFF),
                              static_cast<uint8_t>(ys >> 8), static_cast<uint8_t>(ys & 0xFF),
                              static_cast<uint8_t>(ye >> 8), static_cast<uint8_t>(ye & 0xFF), 0x01};
        bus.data(w, 9);
        _windowed = true;
        g_lastRows = static_cast<uint16_t>(rowB - rowA + 1);
      } else {
        leaveWindow(bus);
        g_lastRows = geometry().height;
      }
      sendPacked(bus, _old, fb, false, rowA, rowB);
      const uint16_t key = frames;
      if (_quickLut != key) {
        uint8_t lut[LUT_LEN];
        buildQuickLut(lut, frames);
        bus.cmd(CMD_LUT);
        bus.data(lut, LUT_LEN);
        _quickLut = key;
      }
      const uint32_t t1 = micros();
      powerOn(bus);   // blocking only for the first frame after a power-down or init
      const uint32_t t2 = micros();
      bus.cmd(CMD_REFRESH);
      bus.data(0x00);
      bus.waitRefreshComplete("quick refresh");
      g_usStream = t1 - t0;
      g_usPower = t2 - t1;
      g_usWait = micros() - t2;
      _latchedWaveform = LATCH_REINIT;   // the next OTP latch re-runs init
      g_lastQuickFrames = frames;
      memcpy(_old, fb, geometry().bufferSize);
      _needsInitialFull = false;
      return;
    }
    leaveWindow(bus);
    latchOtpWaveform(bus, fast ? OTP_FAST_ROOM : OTP_FULL_ROOM);
    sendPacked(bus, fast ? _old : fb, fb);
    // Quick refresh holds the rails between fast frames whatever turnOff says (MicroSlate asks for it on every
    // refresh); the app powers the panel down after an idle pause (powerOffBetweenFrames).
    powerAndRefresh(bus, !fast || (turnOff && !quick));
    if (_old) memcpy(_old, fb, geometry().bufferSize);
    _needsInitialFull = false;
    return;
  }
  // Old plane = our retained last-displayed frame (seeded white in begin). A
  // differential refresh needs old to match the glass; without this the panel
  // would see old==new on every incremental update and move nothing (the whole
  // reason non-full frames ghosted). _old == nullptr (alloc failed) falls back to
  // an all-white old plane in sendPacked.
  if (!_old) mode = RefreshMode::Full;
  // The first frame after a book page still erases reading-depth blacks, so it
  // keeps the reading waveform (reader menu, footnotes over a page).
  const bool reading = _readerRefresh || _afterReader;
  _afterReader = _readerRefresh;
  // BOOX presents book pages and UI screen redraws with mode 2 and powers off;
  // only small interaction updates (highlight moves) use mode 3 with the rails on.
  // A redraw changes over 1/8 of the frame.
  const uint32_t size = geometry().bufferSize;
  if (_glassUnknown && _old) {
    // First paint after begin(): the glass holds whatever was shown before
    // (the sleep screen after a wake), not the white the old plane is seeded
    // with. Clean to white first, with every pixel taken as black so each one
    // gets the white drive; the paint below then starts from white.
    memset(_old, 0x00, size);
    sendPacked(bus, _old, nullptr);
    refreshWith(bus, lut_picco_se0400_full, true);
    memset(_old, 0xFF, size);
  }
  _glassUnknown = false;
  bool redraw = reading;
  if (mode == RefreshMode::Fast && !redraw && _old) {
    uint32_t changed = 0;
    for (uint32_t i = 0; i < size; ++i) changed += _old[i] != fb[i];
    redraw = changed > size / 8;
  }
  // Undriven blacks fade: on a dark background erased white text shows as deeper
  // black, and in UI dither old dots show through. Drive every black pixel as
  // white-to-black so old and fresh black match. In light mode only on UI redraws,
  // and only where the frame changed: re-driving static text and reader pages
  // builds up ghosts.
  if (mode == RefreshMode::Fast && (_darkBackground || (redraw && !reading)) && _old) {
    for (uint32_t i = 0; i < size; ++i)
      if (_darkBackground || _old[i] != fb[i]) _old[i] |= static_cast<uint8_t>(~fb[i]);
  }
  // Real old plane for every mode: old == new gives each pixel the no-change drive.
  sendPacked(bus, _old, fb);
  const auto* fastLut = redraw ? lut_picco_se0400_fast : lut_picco_se0400_mode3;
  const bool keepPower = mode == RefreshMode::Fast && !redraw;
  refreshWith(bus, mode == RefreshMode::Fast ? fastLut : lut_picco_se0400_full, !keepPower);
  if (_old) memcpy(_old, fb, size);  // new becomes old for the next frame
  _needsInitialFull = false;
}

void Ssd2677Driver::leaveWindow(EpdBus& bus) {
  if (!_windowed) return;
  _windowed = false;
  initPanel(bus);   // reset drops the window; the next frame covers the whole panel
}

// 8 pixels of old + new as 16 bits: the old byte's bits on the odd positions, the new byte's on the even ones.
static uint16_t g_spread8[256];
static bool g_spread8Ready = false;
static void buildSpread8() {
  for (int b = 0; b < 256; ++b) {
    uint16_t v = 0;
    for (int i = 0; i < 8; ++i)
      if (b & (0x80 >> i)) v |= static_cast<uint16_t>(1u << (14 - 2 * i));   // bit 7 -> bit 14 ... bit 0 -> bit 0
    g_spread8[b] = v;
  }
  g_spread8Ready = true;
}

void Ssd2677Driver::sendPacked(EpdBus& bus, const uint8_t* hi, const uint8_t* lo, bool exclusive, uint16_t rowFrom,
                               uint16_t rowTo) {
  const PanelGeometry g = geometry();
  if (!g_spread8Ready) buildSpread8();
  if (rowTo >= g.height) rowTo = static_cast<uint16_t>(g.height - 1);
  static uint8_t chunk[1024];
  // The Sticky panel scans rows bottom-to-top relative to the framebuffer
  // (stock mirrors in software); the Picco takes them in order.
  const bool reversed = isSticky();
  bus.cmd(CMD_DATA);
  auto txn = bus.beginTxn();
  uint16_t n = 0;
  for (uint16_t r = rowFrom; r <= rowTo; ++r) {
    const uint32_t row = static_cast<uint32_t>(reversed ? g.height - 1 - r : r) * g.widthBytes;
    for (uint16_t xb = 0; xb < g.widthBytes; ++xb) {
      // A null plane is all white (0xFF), stock's begin-time seed.
      const uint8_t low = lo ? lo[row + xb] : 0xFF;
      const uint8_t high = hi ? hi[row + xb] : 0xFF;
      const uint16_t v = static_cast<uint16_t>((g_spread8[exclusive ? static_cast<uint8_t>(high & ~low) : high] << 1) | g_spread8[low]);
      chunk[n] = static_cast<uint8_t>(v >> 8);
      chunk[n + 1] = static_cast<uint8_t>(v);
      n += 2;
      if (n == sizeof(chunk)) {
        txn.writeBytes(chunk, n);
        n = 0;
      }
    }
  }
  if (n) txn.writeBytes(chunk, n);
}

void Ssd2677Driver::powerOffBetweenFrames(EpdBus& bus) {
  if (_needsPowerOn) return;
  bus.cmd(CMD_POWER_OFF);
  bus.data(0x00);
  bus.waitBusy(" SSD2677 power off");
  _needsPowerOn = true;
}

void Ssd2677Driver::powerOn(EpdBus& bus) {
  if (_needsPowerOn) {
    bus.cmd(CMD_POWER_ON);
    bus.waitBusy(" SSD2677 power on");
    _needsPowerOn = false;
  }
}

void Ssd2677Driver::powerAndRefresh(EpdBus& bus, bool turnOff) {
  powerOn(bus);
  bus.cmd(CMD_REFRESH);
  bus.data(0x00);
  bus.waitRefreshComplete("refresh");
  if (turnOff) powerOffBetweenFrames(bus);
}

void Ssd2677Driver::refreshWith(EpdBus& bus, const unsigned char* lut, bool turnOff) {
  bus.cmd(CMD_LUT);
  bus.data(lut, LUT_LEN);
  powerAndRefresh(bus, turnOff);
}

bool Ssd2677Driver::ensureLsb() {
  if (!_lsb) _lsb = static_cast<uint8_t*>(heap_caps_malloc(geometry().bufferSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  return _lsb != nullptr;
}

void Ssd2677Driver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
  if (_textAa.active()) { _textAa.stage(0, lsb, 0, geometry().height); return; }
  if (!lsb) return;
  _imageRetained = false;
  if (!_absoluteGray) ensureLsb();
  _grayMaskReady = false;
  if (_lsb) memcpy(_lsb, lsb, geometry().bufferSize);
}

void Ssd2677Driver::beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback,
                                   bool turnOff) {
  leaveWindow(bus);
  _imageRetained = false;
  if (mode == GrayscaleMode::Overlay && _readerRefresh && _textAa.ready()) {
    // The page is presented by displayGray; only a clean needs its own refresh.
    if (fallback != RefreshMode::Fast || _needsInitialFull) display(bus, fb, nullptr, fallback, false);
    _absoluteGray = false;
    _textAa.begin(fb);
    return;
  }
  _textAa.invalidate();
  _absoluteGray = mode == GrayscaleMode::Absolute;
  if (_absoluteGray) {
    _grayPending = false;
    // The caller still has the B/W base here. On allocation failure display it
    // before the renderer reuses its framebuffer for the two image planes.
    if ((!isSticky() && !_old) || !ensureLsb()) display(bus, fb, nullptr, RefreshMode::Full, true);
    return;
  }
  if (isSticky() && mode == GrayscaleMode::Overlay && fallback == RefreshMode::Fast && !_needsInitialFull && _old) {
    // Give every incoming ink pixel the stock white-to-black pulse, even if
    // the last B/W base called it black before AA lightened it. For incoming
    // white, keep the real prior bit so old ink clears and blank paper holds.
    // The synchronous display below replaces this transition mask with fb.
    const uint32_t size = geometry().bufferSize;
    for (uint32_t i = 0; i < size; ++i) _old[i] |= static_cast<uint8_t>(~fb[i]);
  }
  displayGrayscaleBase(bus, fb, fallback, turnOff);
}

void Ssd2677Driver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  if (_textAa.active()) { _textAa.stage(1, msb, 0, geometry().height); return; }
  if (!msb || !_lsb) return;
  if (_absoluteGray) {
    if (isSticky()) {
      latchOtpWaveform(bus, OTP_GRAY_ROOM);
      sendPacked(bus, msb, _lsb);
    } else if (_old) {
      // Stock powers on before the image upload. Stage it until presentation
      // so cancellation during plane upload never leaves the rails on. The MSB
      // approximates the new B/W state. Force a full refresh even on cancellation
      // because the previous B/W history is no longer available.
      memcpy(_old, msb, geometry().bufferSize);
      _needsInitialFull = true;
    }
    return;
  }
  // Sticky: the B/W base latched an OTP waveform (E0 12 / E6 / A5). Re-run reset
  // + init so the gray LUT runs from the same controller state as on the Picco,
  // which never latches one. Reset leaves the glass as it is.
  if (isSticky()) initPanel(bus);
  // Stock (0x4228b030): MSB mask in the high bit, LSB mask in the low bit.
  // The Picco's stock AA powers on before the upload (0x4200bad0).
  if (!isSticky()) powerOn(bus);
  // lut_picco_se0400_gray (both boards) lightens code 01 by 3 frames and code
  // 10 by 4 and leaves code 11 undriven. Dark pixels set both masks, so they
  // go out as 01; light pixels (MSB only) stay 10.
  sendPacked(bus, msb, _lsb, true);
  if (!isSticky()) {
    // The vendor retains the MSB mask to correct the next B/W transition.
    memcpy(_lsb, msb, geometry().bufferSize);
    _grayMaskReady = true;
  }
}

void Ssd2677Driver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                                bool factoryMode) {
  leaveWindow(bus);
  (void)lut;
  (void)factoryMode;
  if (_textAa.active()) {
    if (!_textAa.compose()) { _textAa.invalidate(); _needsInitialFull = true; return; }
    // Text codes: white plane in the high bit, gray / driven-white plane in the low bit.
    // Sticky: a latched OTP waveform is cleared by reset + init before a RAM
    // table runs, as for its overlay AA. The Picco powers on before the upload.
    if (!isSticky()) powerOn(bus);
    else if (_latchedWaveform != 0 && _latchedWaveform != LATCH_REINIT) initPanel(bus);
    sendPacked(bus, _textAa.high(), _textAa.low());
    refreshWith(bus, lut_picco_se0400_text, true);  // stock reader pages power off
    if (isSticky()) _latchedWaveform = LATCH_REINIT;
    const auto* text = lut_picco_se0400_text;
    _textAa.finish(ssd2677LutDose(text, 1), ssd2677LutDose(text, 2), ssd2677LutDose(text, 3), ssd2677LutDose(text, 4));
    // B/W history: the page's base, with its gray pixels flagged so the next
    // B/W frame drives each of them to its target.
    const uint32_t size = geometry().bufferSize;
    if (_old) memcpy(_old, _textAa.base(), size);
    if (_old && ensureLsb()) {
      for (uint32_t i = 0; i < size; ++i) _lsb[i] = static_cast<uint8_t>(_textAa.low()[i] & ~_textAa.high()[i]);
      _grayPending = true;
    } else {
      _needsInitialFull = true;
    }
    _grayMaskReady = false;
    _afterReader = true;  // the next B/W frame erases reading-depth ink
    return;
  }
  if (_absoluteGray) {
    _absoluteGray = false;
    if (!_lsb || (!isSticky() && !_old)) return;  // beginGrayscale presented the B/W fallback.
    // Stock powers off after the image. The glass now holds gray a differential
    // refresh can't clear, so the next B/W frame is a full one.
    if (isSticky()) {
      powerAndRefresh(bus, true);
    } else {
      powerOn(bus);
      sendPacked(bus, _old, _lsb);
      refreshWith(bus, lut_picco_se0400_image, turnOff);
      _imageRetained = true;
    }
    _needsInitialFull = true;
    return;
  }
  if (isSticky()) {
    // Overlay (AA): the base is on the glass and the masks are in controller
    // RAM; nudge them gray with the uploaded AA waveform. That replaces the
    // latched OTP waveform, so the next frame re-runs init before latching.
    if (!_lsb) return;  // nothing staged; `fb` may hold a gray plane by now
    refreshWith(bus, kStickyAaLut, turnOff);
    _latchedWaveform = LATCH_REINIT;
    return;
  }
  if (!_lsb) {  // planes never staged: plain B/W
    // An inverted base is already on the glass; `fb` holds the logical frame.
    if (!_darkBackground) display(bus, fb, nullptr, RefreshMode::Full, turnOff);
    return;
  }
  refreshWith(bus, lut_picco_se0400_gray, true);
  _grayPending = _grayMaskReady;
  _grayMaskReady = false;
  // Preserve the base outside the gray mask; masked pixels are driven on the next frame.
}

#if FREEINK_DEVICE_PICCO
bool Ssd2677Driver::displayRetainedGrayscaleOverlay(EpdBus& bus, const uint8_t* fb, uint16_t x, uint16_t y,
                                                    uint16_t w, uint16_t h) {
  leaveWindow(bus);
  const PanelGeometry g = geometry();
  if (!_imageRetained || !w || !h || x >= g.width || y >= g.height || w > g.width - x || h > g.height - y)
    return false;
  // Resend the image planes with the rectangle's pixels taken from fb (black 00, white 11).
  powerOn(bus);
  bus.cmd(CMD_DATA);
  {
    static uint8_t chunk[1024];
    auto txn = bus.beginTxn();
    uint16_t n = 0;
    for (uint32_t i = 0; i < g.bufferSize; ++i) {
      uint8_t mask = 0;
      const uint16_t row = i / g.widthBytes;
      if (fb && row >= y && row < y + h) {
        const uint16_t column = (i % g.widthBytes) * 8;
        for (uint8_t bit = 0; bit < 8; ++bit)
          if (column + bit >= x && column + bit < x + w) mask |= 0x80 >> bit;
      }
      const uint8_t bw = fb ? fb[i] & mask : 0;
      packPixels((_old[i] & ~mask) | bw, (_lsb[i] & ~mask) | bw, &chunk[n]);
      n += 2;
      if (n == sizeof(chunk)) {
        txn.writeBytes(chunk, n);
        n = 0;
      }
    }
    if (n) txn.writeBytes(chunk, n);
  }
  refreshWith(bus, lut_picco_se0400_image, true);
  return true;
}
#endif

void Ssd2677Driver::cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
  // A skipped text pass still owes the caller its deferred B/W page.
  if (_textAa.active()) display(bus, bw ? bw : _textAa.base(), nullptr, RefreshMode::Fast, true);
}

void Ssd2677Driver::deepSleep(EpdBus& bus) {
  _textAa.invalidate();
  powerOffBetweenFrames(bus);
  // Stock (FUN_4200b608): 0x07 with the 0xA5 check code.
  bus.cmd(CMD_DEEP_SLEEP);
  bus.data(0xA5);
  _needsPowerOn = true;
  _needsInitialFull = true;
}

PanelDriver& ssd2677Driver() {
  static Ssd2677Driver instance;
  return instance;
}

}  // namespace freeink

#endif  // FREEINK_DEVICE_PICCO || FREEINK_DEVICE_STICKY
