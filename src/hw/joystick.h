#pragma once
#include <Arduino.h>

// Joystick HAT abstraction (preparation; NOT yet verified on hardware).
// Supported by register maps from M5Stack docs/libraries:
//   - Hat Mini JoyC (U156)  I2C 0x54 on G0/G26
//   - Hat Joystick  (U073)  I2C 0x38 on G0/G26
namespace joystick {

enum class Type : uint8_t { None, MiniJoyC, HatJoystick };

struct State {
  bool valid;     // false when the last read failed
  float x, y;     // -1.0 .. +1.0 after centering and dead zone
  int rawX, rawY; // driver-specific raw values (for diagnostics)
  bool pressed;
};

Type detect();          // probes the HAT bus; safe to call any time
Type type();
const char* typeName(Type t);
bool read(State& out);  // call at most ~100 Hz
void setDeadZone(float dz);  // 0..0.5, default 0.08
void captureCenter();        // treat the current raw position as center

}  // namespace joystick
