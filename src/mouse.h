#pragma once
#include <Arduino.h>

// Pointer engine: turns the joystick HAT (or body tilt as a fallback) and
// the buttons into BLE mouse reports. Runs only while mouse mode is active.
//   A            left button (hold to drag); the HAT button is also left
//   B (tap)      right click
//   B + stick    scroll (vertical wheel / horizontal pan); no right click
//   A + B        recenter (A then B within 80 ms, or B held then A)
namespace mouse {

enum class Source : uint8_t { None, Joystick, Tilt };

void setActive(bool on);   // enter / leave mouse mode (leaving releases buttons)
bool active();
void tick(uint32_t nowMs); // call every loop; does nothing when inactive
void recenter();           // tilt: current pose becomes neutral; HAT: capture center

Source source();
const char* sourceName(Source s);
float vx();                // shaped input, -1..1, screen axes (y down)
float vy();
uint8_t buttons();         // bit0 left, bit1 right
bool scrolling();
uint32_t autoZeros();
uint32_t chordCount();     // A+B recenters so far (the UI shows a toast on change)
void testSkewNeutral(float g);
void testHold(bool a, bool b);  // test hook: OR these into the physical A / B state  // test hook: shifts the tilt neutral as if the body had moved      // times the tilt neutral was re-taken because the body was still

}  // namespace mouse
