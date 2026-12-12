#pragma once

#include <stdint.h>

namespace freeink {

// Typing-speed B/W refresh (MicroSlate). A driver that reports supportsQuickRefresh() can draw an ordinary Fast frame
// with a short panel-specific waveform and keep its rails powered between frames (the application powers them down
// after an idle pause with powerOffBetweenFrames()). Clear drives the changed pixels for longer, so it leaves less
// ghosting; Fast is quicker and leaves a little more. Off is the driver's own refresh. A driver that does not
// support it ignores the setting.
enum class QuickRefresh : uint8_t { Off, Clear, Fast };

}  // namespace freeink
