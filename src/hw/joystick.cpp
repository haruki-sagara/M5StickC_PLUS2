#include "joystick.h"
#include "../sys/diag.h"
#include "extbus.h"
#include "../sys/settings.h"

namespace joystick {
namespace {

constexpr uint8_t MINIJOYC_ADDR = 0x54;
constexpr uint8_t MINIJOYC_POS8 = 0x20;   // X @0x20, Y @0x21 (int8, 0 = center; measured at rest: -1 / +1)
constexpr uint8_t MINIJOYC_BTN = 0x30;    // 1 byte, 0 = pressed (measured: 1 at rest)
constexpr uint32_t MINIJOYC_HZ = 100000;
constexpr uint8_t HATJOY_ADDR = 0x38;
constexpr uint8_t HATJOY_CONV = 0x02;     // x(int8), y(int8), btn (0 = pressed)

Type s_type = Type::None;
float s_dead = 0.08f;
int s_cx = 0, s_cy = 0;   // raw center
int s_span = 128;         // raw distance from center to full deflection
int s_lastRawX = 0, s_lastRawY = 0;
uint8_t s_failStreak = 0;

float shape(int raw, int center) {
  float v = (float)(raw - center) / (float)s_span;
  if (v > 1) v = 1;
  if (v < -1) v = -1;
  float a = fabsf(v);
  if (a < s_dead) return 0;
  // rescale so output starts at 0 just outside the dead zone
  float r = (a - s_dead) / (1.0f - s_dead);
  return v < 0 ? -r : r;
}

}  // namespace

Type detect() {
  if (extbus::hatLocked()) return s_type;  // the microphone has the pins: still there, just not readable
  Type t = Type::None;
  if (extbus::probe(Bus::Hat, MINIJOYC_ADDR)) t = Type::MiniJoyC;
  else if (extbus::probe(Bus::Hat, HATJOY_ADDR)) t = Type::HatJoystick;
  if (t != s_type) diag::logf("joystick: %s", typeName(t));
  s_type = t;
  s_failStreak = 0;
  if (t == Type::MiniJoyC) { s_cx = s_cy = 0; s_span = 127; }
  if (t == Type::HatJoystick) { s_cx = s_cy = 0; s_span = 127; }
  return t;
}

Type type() { return s_type; }

const char* typeName(Type t) {
  switch (t) {
    case Type::MiniJoyC: return "Mini JoyC (0x54)";
    case Type::HatJoystick: return "Joystick HAT (0x38)";
    default: return "none";
  }
}

bool read(State& out) {
  out = State{};
  if (s_type == Type::None) return false;
  if (extbus::hatLocked() || !extbus::select(Bus::Hat)) return false;
  bool ok = false;
  if (s_type == Type::MiniJoyC) {
    uint8_t p[2], b = 0;
    // One byte per transfer, write(reg)+STOP then read, as the M5 library
    // does. Measured: a repeated start, or a 2-byte read (fails after the
    // first byte), leaves the hat's MCU holding SCL low until its power is
    // cut (reseating the hat).
    ok = extbus::readRegStop(MINIJOYC_ADDR, MINIJOYC_POS8, &p[0], 1, MINIJOYC_HZ) &&
         extbus::readRegStop(MINIJOYC_ADDR, MINIJOYC_POS8 + 1, &p[1], 1, MINIJOYC_HZ) &&
         extbus::readRegStop(MINIJOYC_ADDR, MINIJOYC_BTN, &b, 1, MINIJOYC_HZ);
    if (ok) {
      out.rawX = (int8_t)p[0];
      out.rawY = (int8_t)p[1];
      out.pressed = (b == 0);
    }
  } else {
    uint8_t d[3];
    ok = extbus::readReg(HATJOY_ADDR, HATJOY_CONV, d, 3);
    if (ok) {
      out.rawX = (int8_t)d[0];
      out.rawY = (int8_t)d[1];
      out.pressed = (d[2] == 0);
    }
  }
  if (!ok) {
    // Several consecutive failures = HAT removed; stop polling until re-detected.
    if (++s_failStreak >= 10) {
      diag::logf("joystick: lost after %u failed reads", s_failStreak);
      s_type = Type::None;
    }
    return false;
  }
  s_failStreak = 0;
  s_lastRawX = out.rawX;
  s_lastRawY = out.rawY;
  out.x = shape(out.rawX, s_cx);
  out.y = shape(out.rawY, s_cy);
  out.valid = true;
  return true;
}

void setDeadZone(float dz) {
  if (dz < 0) dz = 0;
  if (dz > 0.5f) dz = 0.5f;
  s_dead = dz;
}

void screenXY(const State& s, float& x, float& y) {
  // Mini JoyC on the HAT header, body held with the UI readable (landscape,
  // A on the right): pushing right = HAT -Y, pushing up (toward the screen's
  // top edge) = HAT +X. Measured on the device (0.5.0).
  x = -s.y;
  y = -s.x;
  if (settings::get().flip) { x = -x; y = -y; }
}

void captureCenter() {
  s_cx = s_lastRawX;
  s_cy = s_lastRawY;
}

}  // namespace joystick
