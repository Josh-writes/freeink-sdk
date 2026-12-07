#include <cassert>
#include <cstring>
#include <vector>
#include <cstdio>
#define private public
#include "FreeInkDisplay.h"
#undef private

using Bytes = std::vector<uint8_t>;
static Bytes lastPlane(const freeink::EpdBus& bus, uint8_t command) {
  for (auto it = bus.writes.rbegin(); it != bus.writes.rend(); ++it)
    if (it->command == command) return it->bytes;
  return {};
}
int main() {
  using D = freeink::FreeInkDisplay;
  D d(0, 0, 0, 0, 0, 0);
  d.begin();
  assert(std::strcmp(d.getControllerName(), "UC8179") == 0 && d.supportsAsyncRefresh());
  d.getFrameBuffer()[100] = 0;
  const Bytes first(d.getFrameBuffer(), d.getFrameBuffer() + d.getBufferSize());
  d.triggerDisplayAsync(D::FULL_REFRESH);
  assert(d.isRefreshPending());
  // The application redraws immediately; finish must use the facade snapshot.
  std::memset(d.getFrameBuffer(), 0xaa, d.getBufferSize());
  d.waitRefreshComplete();
  assert(!d.isRefreshPending() && lastPlane(d._bus, 0x10) == first);
  std::memcpy(d.getFrameBuffer(), first.data(), first.size());
  d.getFrameBuffer()[205] ^= 0xff;
  const Bytes next(d.getFrameBuffer(), d.getFrameBuffer() + d.getBufferSize());
  d._bus.clear();
  d.triggerDisplayAsync(D::FAST_REFRESH);
  assert(d.isRefreshPending());
  assert(lastPlane(d._bus, 0x90) == Bytes({0, 40, 0, 47, 0, 2, 0, 2, 1}));
  assert(lastPlane(d._bus, 0x10).empty());
  d.getFrameBuffer()[306] ^= 0xff;
  d.finishDisplayAsync();
  assert(lastPlane(d._bus, 0x10) == Bytes({next[205]}));
  // Starting the next frame drains any prior refresh and still diffs against
  // the actual shown frame. In single-buffer mode the async snapshot is reused.
  d._bus.clear();
  d.triggerDisplayAsync(D::FAST_REFRESH);
  assert(d.isRefreshPending());
  assert(lastPlane(d._bus, 0x90) == Bytes({0, 48, 0, 55, 0, 3, 0, 3, 1}));
  const Bytes final(d._pendingSingleBufferFrame, d._pendingSingleBufferFrame + d.getBufferSize());
  d.getFrameBuffer()[407] ^= 0xff;
  d.deepSleep();
  assert(!d.isRefreshPending() && lastPlane(d._bus, 0x10) == Bytes({final[306]}));
  assert(d._bus.writes.back().command == 0x07);
  // Inversion is the facade's blocking fallback, including with an async driver.
  d.begin();
  d.setInverted(true);
  d.triggerDisplayAsync(D::FULL_REFRESH);
  assert(!d.isRefreshPending());
  d.releaseBuffers();
  std::puts("E1001 facade: async snapshot, next dirty window, sleep drain and inverted fallback passed");
}
