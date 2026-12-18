#pragma once
#include <Arduino.h>

// Pointer engine: turns body turning (Mode::Gyro, air mouse: the pointer
// follows the turn rate and stops when the hand stops), the joystick HAT
// (Mode::Stick) or both added together (Mode::Mix) and the buttons into BLE
// mouse reports. Runs only while a mouse app is open. Each input uses its own
// settings (speed, up side, reversal), also when mixed.
//   A            left button (hold to drag); Mix: dictation (voice.h), and any
//                button ends it again. The pointer rests meanwhile.
//   B (tap)      right click
//   B + stick    scroll (vertical wheel / horizontal pan); no right click
//   B + turn     (Gyro, Mix) the same with the body's turn
//   HAT press    (Stick) scroll mode on / off: the stick scrolls
//                instead of moving the pointer until pressed again
//   Mix stick    up / down = scroll, left / right = select (left button
//                held while the stick moves the pointer, until centered);
//                HAT press = left button while held (click / drag)
//   A + B        recenter (B held then A at any time, or A then B within 0.2 s;
//                a left press is held back 0.2 s so a chord never clicks)
namespace mouse {

enum class Source : uint8_t { None, Joystick, Tilt, Both };
enum class Mode : uint8_t { Gyro, Stick, Mix };

void setActive(bool on, Mode m = Mode::Gyro);  // enter / leave (leaving releases buttons)
Mode mode();
bool active();
void tick(uint32_t nowMs); // call every loop; does nothing when inactive
void recenter();           // HAT: capture center (the gyro needs none)

Source source();
const char* sourceName(Source s);
float vx();                // stick deflection + turn rate, -1..1, screen axes (y down)
float vy();
uint8_t buttons();         // bit0 left, bit1 right
bool scrolling();
bool selecting();           // Mix: stick left/right selection (left button held)
bool scrollLatched();       // stick mode: scroll mode switched on with the HAT press
bool hanging();            // Mix: hung by the strap (HAT end down), the gyro is ignored
uint32_t chordCount();     // A+B recenters so far (the UI shows a toast on change)
void testHold(bool a, bool b);  // test hook: OR these into the physical A / B state

}  // namespace mouse
