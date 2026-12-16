#include "nav.h"
#include "hw/joystick.h"
#include "motion.h"
#include "sys/diag.h"
#include "sys/settings.h"

namespace nav {
namespace {

constexpr uint32_t STICK_PERIOD_MS = 20;    // HAT read rate (3 I2C transfers each)
constexpr uint32_t REDETECT_MS = 2000;
constexpr float STICK_ON = 0.55f;           // deflection that counts as a push
constexpr float STICK_OFF = 0.30f;          // back below this = released
constexpr uint32_t REPEAT_FIRST_MS = 450;   // held: first repeat after
constexpr uint32_t REPEAT_MS = 160;         //       then every

// Flick: acceleration along the screen's vertical axis minus a slowly
// following baseline (gravity and how the body is held).
constexpr float BASE_FOLLOW = 0.08f;        // per sample (~100 Hz): ~0.12 s
constexpr float FLICK_ON = 0.60f;           // g above the baseline = a flick
constexpr float FLICK_QUIET = 0.25f;        // must settle below this before the next one
constexpr uint32_t FLICK_DEAD_MS = 450;     // ignore the rebound (opposite peak)

bool s_armed = false;           // stick: centered and released since reset
int s_stickDir = 0;             // -1 up, +1 down, 2 right, -2 left, 0 none
bool s_stickBtn = false;
uint32_t s_stickNext = 0, s_lastRead = 0, s_lastDetect = 0;

bool s_flickReady = false;
float s_base = 0;
bool s_flickQuiet = false;      // settled since the last flick
uint32_t s_flickUntil = 0;      // dead time after a flick

Key moveKey(int dir) { return dir < 0 ? Key::BLong : Key::B; }  // lists: B-long = previous

Key pollStick(uint32_t now) {
  if (joystick::type() == joystick::Type::None) {
    if (now - s_lastDetect >= REDETECT_MS) {
      s_lastDetect = now;
      joystick::detect();
    }
    s_armed = false;
    return Key::None;
  }
  if (now - s_lastRead < STICK_PERIOD_MS) return Key::None;
  s_lastRead = now;
  joystick::State st;
  if (!joystick::read(st)) return Key::None;
  float x, y;
  joystick::screenXY(st, x, y);
  const float ax = fabsf(x), ay = fabsf(y);
  if (!s_armed) {
    // Nothing until the stick is back at the center and released (e.g. right
    // after leaving the stick mouse with the stick still pushed).
    if (ax < STICK_OFF && ay < STICK_OFF && !st.pressed) { s_armed = true; s_stickDir = 0; s_stickBtn = false; }
    return Key::None;
  }
  Key out = Key::None;
  if (st.pressed && !s_stickBtn) out = Key::A;
  s_stickBtn = st.pressed;
  if (out != Key::None) return out;

  int dir = 0;
  if (ay >= ax && ay >= STICK_ON) dir = y < 0 ? -1 : 1;
  else if (ax > ay && ax >= STICK_ON) dir = x > 0 ? 2 : -2;
  if (s_stickDir != 0) {
    // Held: keep the direction until released below STICK_OFF.
    bool still = (abs(s_stickDir) == 1) ? (ay >= STICK_OFF && (y < 0) == (s_stickDir < 0))
                                        : (ax >= STICK_OFF && (x > 0) == (s_stickDir > 0));
    if (!still) { s_stickDir = 0; return Key::None; }
    if (abs(s_stickDir) == 1 && (int32_t)(now - s_stickNext) >= 0) {
      s_stickNext = now + REPEAT_MS;
      return moveKey(s_stickDir);
    }
    return Key::None;  // left: once per push
  }
  if (!dir) return Key::None;
  s_stickDir = dir;
  s_stickNext = now + REPEAT_FIRST_MS;
  if (dir == 2) return Key::None;  // right does nothing (only a press opens)
  if (dir == -2) return Key::C;
  return moveKey(dir);
}

Key pollFlick(uint32_t now) {
  if (!settings::get().menuTilt || !motion::available()) { s_flickReady = false; return Key::None; }
  if (!motion::fresh()) return Key::None;
  float ax, ay, az;
  motion::accel(ax, ay, az);
  // +X = toward the top of the UI. Moving the body that way reads as extra
  // +X acceleration first (then the opposite while it stops).
  float v = settings::get().flip ? -ax : ax;
  if (!s_flickReady) { s_base = v; s_flickReady = true; s_flickQuiet = false; s_flickUntil = now; return Key::None; }
  const float hp = v - s_base;
  s_base += hp * BASE_FOLLOW;
  if ((int32_t)(now - s_flickUntil) < 0) return Key::None;  // rebound
  if (fabsf(hp) < FLICK_QUIET) { s_flickQuiet = true; return Key::None; }
  if (!s_flickQuiet || fabsf(hp) < FLICK_ON) return Key::None;
  s_flickQuiet = false;
  s_flickUntil = now + FLICK_DEAD_MS;
  diag::logf("nav: flick %s (%.2f g)", hp > 0 ? "up" : "down", hp);
  return moveKey(hp > 0 ? -1 : 1);
}

}  // namespace

Key poll(uint32_t now, Mode m) {
  if (m == NONE) return Key::None;
  Key k = pollStick(now);
  if (m == PRESS) return k == Key::A ? k : Key::None;
  if (k != Key::None) return k;
  return pollFlick(now);
}

void reset() {
  s_armed = false;
  s_stickDir = 0;
  s_flickReady = false;
}

}  // namespace nav
