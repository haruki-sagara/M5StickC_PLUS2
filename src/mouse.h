#pragma once
#include <Arduino.h>

// Pointer engine: turns body tilt (Mode::Gyro), the joystick HAT
// (Mode::Stick) or both added together (Mode::Mix) and the buttons into BLE
// mouse reports. Runs only while a mouse app is open. Each input uses its own
// settings (speed, up side, reversal), also when mixed.
//   A            left button (hold to drag)
//   B (tap)      right click
//   B + stick    scroll (vertical wheel / horizontal pan); no right click
//   HAT press    (Stick, Mix) scroll mode on / off: the stick scrolls
//                instead of moving the pointer until pressed again
//   A + B        recenter (B held then A at any time, or A then B within 0.2 s;
//                a left press is held back 0.2 s so a chord never clicks)
namespace mouse {

enum class Source : uint8_t { None, Joystick, Tilt, Both };
enum class Mode : uint8_t { Gyro, Stick, Mix };

void setActive(bool on, Mode m = Mode::Gyro);  // enter / leave (leaving releases buttons)
Mode mode();
bool active();
void tick(uint32_t nowMs); // call every loop; does nothing when inactive
void recenter();           // tilt: current pose becomes neutral; HAT: capture center

Source source();
const char* sourceName(Source s);
float vx();                // shaped input, -1..1, screen axes (y down)
float vy();
uint8_t buttons();         // bit0 left, bit1 right
bool scrolling();
bool scrollLatched();       // stick mode: scroll mode switched on with the HAT press
uint32_t autoZeros();       // times the tilt neutral was re-taken because the body was still
uint32_t chordCount();     // A+B recenters so far (the UI shows a toast on change)
void testSkewNeutral(float g);  // test hook: shifts the tilt neutral as if the body had moved
void testHold(bool a, bool b);  // test hook: OR these into the physical A / B state

}  // namespace mouse
