#pragma once
#include <Arduino.h>
#include "sys/input.h"

// Navigation without buttons:
//  - joystick HAT, in lists: up / down move (held = repeat), a press = A
//    (open / change), left = C (back). On the home screen: a press = A.
//  - body flick, in lists (setting "振ってメニュー"): a quick flick toward the
//    screen's top edge moves up, toward the bottom edge moves down. The
//    rebound of the flick is ignored.
// Both follow the screen (UI-readable axes, flip setting), not the mouse
// direction settings.
namespace nav {

enum Mode : uint8_t { NONE = 0, PRESS = 1, LIST = 2 };

Key poll(uint32_t nowMs, Mode m);  // call every tick while mode != NONE; Key::None if nothing
void reset();                      // call while mode == NONE: re-arms

}  // namespace nav
