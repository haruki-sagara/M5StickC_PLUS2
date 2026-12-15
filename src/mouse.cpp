#include "mouse.h"
#include <M5Unified.h>
#include "config.h"
#include "hw/blehid.h"
#include "hw/joystick.h"
#include "motion.h"
#include "sys/diag.h"
#include "sys/input.h"
#include "sys/settings.h"

namespace mouse {
namespace {

constexpr float TILT_DEAD_G = 0.08f;   // ignore small hand tremor
constexpr float TILT_FULL_G = 0.45f;   // ~27 degrees = full speed
constexpr float SCROLL_MAX = 18.0f;    // wheel notches per second at full deflection
constexpr uint32_t REDETECT_MS = 2000;
// A then B within this window = the A+B chord (recenter). The left press is
// held back for this long so a chord never leaks a left click to the host;
// the pointer holds still meanwhile, so a drag still starts where A went down.
// 80 ms was too short for two fingers on two faces of the body (measured on
// the device: no physical chord registered at all).
constexpr uint32_t CHORD_MS = 200;
// Tilt safety: a body that is put down at an angle must not keep moving the
// pointer. When it is still (gyro below REST_GYRO_DPS and accel varying less
// than REST_SPAN_G) for REST_MS, the current pose becomes the new neutral.
// Measured at rest: accel noise about +/-0.003 g. The gyro is bias-corrected
// by the motion service (raw bias reached ~3.6 dps when warm, which kept this
// detector from ever firing).
constexpr float REST_GYRO_DPS = 1.5f;
constexpr float REST_SPAN_G = 0.02f;
constexpr uint32_t REST_MS = 800;
// Neutral at entry: skip the first samples, then average fresh ones.
constexpr uint8_t BASE_SKIP = 4;
constexpr uint8_t BASE_SAMPLES = 16;

bool s_active = false;
bool s_armed = false;          // false until every button is released after entry
Source s_src = Source::None;
float s_vx = 0, s_vy = 0;
float s_accX = 0, s_accY = 0, s_accW = 0, s_accP = 0;
float s_tiltX0 = 0, s_tiltY0 = 0;
uint8_t s_btn = 0, s_sentBtn = 0;
bool s_bDown = false, s_bScrolled = false;
uint32_t s_bSince = 0;
uint8_t s_rightPulse = 0;      // ticks left to hold a tap-generated right click
bool s_scroll = false;
uint32_t s_last = 0, s_lastSend = 0, s_lastDetect = 0;

bool s_baseReady = false;
uint8_t s_baseN = 0;
float s_baseSumX = 0, s_baseSumY = 0;
struct RestWindow {
  uint32_t since;
  float minX, maxX, minY, maxY, sumX, sumY;
  uint16_t n;
} s_rest{};
uint32_t s_autoZeros = 0;

bool s_aDown = false;
bool s_aPending = false;       // A is down but its left press is not sent yet
uint32_t s_aSince = 0;
bool s_leftOn = false;         // left press reported for the current A hold
uint8_t s_leftPulse = 0;       // quick A tap shorter than CHORD_MS
bool s_chord = false;          // A+B chord active: everything muted until both released
uint32_t s_chords = 0;
bool s_testA = false, s_testB = false;

float shape(float v, float dead, float full) {
  float a = fabsf(v);
  if (a <= dead) return 0;
  float r = (a - dead) / (full - dead);
  if (r > 1) r = 1;
  return v < 0 ? -r : r;
}

// Returns false unless the IMU delivered a new sample (never reuses stale data).
bool readTiltRaw(float& x, float& y, float* gyroDps = nullptr) {
  if (!motion::fresh()) return false;
  float ax, ay, az;
  motion::accel(ax, ay, az);
  if (gyroDps) *gyroDps = motion::gyroMag();
  // Same axes as the Sensor screen's bubble, inverted: the pointer moves
  // "downhill". Flipped display = rotated 180 degrees = both axes negated.
  // NOTE: direction not yet confirmed by physically tilting the device.
  x = ay;
  y = ax;
  if (settings::get().flip) { x = -x; y = -y; }
  return true;
}

void restStart(uint32_t now, float x, float y) {
  s_rest = {now, x, x, y, y, x, y, 1};
}

// Feeds one sample; returns true (with the mean pose) when the body has been
// still for REST_MS.
bool restUpdate(uint32_t now, float x, float y, float gyro, float& mx, float& my) {
  if (gyro >= REST_GYRO_DPS) { restStart(now, x, y); return false; }
  RestWindow& r = s_rest;
  r.minX = fminf(r.minX, x); r.maxX = fmaxf(r.maxX, x);
  r.minY = fminf(r.minY, y); r.maxY = fmaxf(r.maxY, y);
  if (r.maxX - r.minX > REST_SPAN_G || r.maxY - r.minY > REST_SPAN_G) { restStart(now, x, y); return false; }
  r.sumX += x; r.sumY += y; r.n++;
  if (now - r.since < REST_MS) return false;
  mx = r.sumX / r.n;
  my = r.sumY / r.n;
  restStart(now, x, y);
  return true;
}

void clearMotion() {
  s_vx = s_vy = 0;
  s_accX = s_accY = s_accW = s_accP = 0;
}

// Emits the integer part of an accumulator, keeping the remainder.
int8_t take(float& acc) {
  float v = acc;
  if (v > 127) v = 127;
  if (v < -127) v = -127;
  int8_t i = (int8_t)v;  // truncates toward zero
  acc -= i;
  return i;
}

}  // namespace

void setActive(bool on) {
  if (on == s_active) return;
  s_active = on;
  clearMotion();
  s_rightPulse = s_leftPulse = 0;
  s_bDown = s_bScrolled = s_scroll = false;
  s_aDown = s_aPending = s_leftOn = s_chord = false;
  if (on) {
    s_armed = false;
    if (joystick::type() == joystick::Type::None) joystick::detect();
    recenter();
    s_last = s_lastDetect = millis();
  } else {
    // Never leave a button stuck down on the host.
    if (s_sentBtn) blehid::sendMouse(0, 0, 0);
    s_btn = s_sentBtn = 0;
  }
  diag::logf("mouse: %s", on ? "on" : "off");
}

bool active() { return s_active; }

void recenter() {
  if (joystick::type() != joystick::Type::None) {
    joystick::State st;
    if (joystick::read(st)) joystick::captureCenter();
  }
  // Tilt neutral is (re)built from fresh samples in tick().
  s_baseReady = false;
  s_baseN = 0;
  s_baseSumX = s_baseSumY = 0;
  clearMotion();
}

void tick(uint32_t now) {
  if (!s_active) return;
  uint32_t dtMs = now - s_last;
  s_last = now;
  if (dtMs > 50) dtMs = 50;  // after a stall, do not jump
  const float dt = dtMs / 1000.0f;

  // ---- input source ----------------------------------------------------
  bool stickBtn = false;
  float x = 0, y = 0;
  if (joystick::type() != joystick::Type::None) {
    joystick::State st;
    s_src = Source::Joystick;
    if (joystick::read(st)) {
      x = st.x;
      y = -st.y;  // HAT: +y is up; HID: +y is down
      stickBtn = st.pressed;
    }
  } else if (settings::get().tilt) {
    s_src = Source::Tilt;
    float tx, ty, gyro = 0;
    bool fresh = readTiltRaw(tx, ty, &gyro);
    if (fresh && !s_baseReady) {
      if (++s_baseN > BASE_SKIP) { s_baseSumX += tx; s_baseSumY += ty; }
      if (s_baseN >= BASE_SKIP + BASE_SAMPLES) {
        s_tiltX0 = s_baseSumX / BASE_SAMPLES;
        s_tiltY0 = s_baseSumY / BASE_SAMPLES;
        s_baseReady = true;
        restStart(now, tx, ty);
      }
    } else if (fresh) {
      float mx, my;
      if (restUpdate(now, tx, ty, gyro, mx, my)) {
        bool moved = fabsf(mx - s_tiltX0) > TILT_DEAD_G * 0.5f || fabsf(my - s_tiltY0) > TILT_DEAD_G * 0.5f;
        s_tiltX0 = mx;
        s_tiltY0 = my;
        if (moved) {
          s_autoZeros++;
          s_accX = s_accY = 0;
          diag::logf("mouse: tilt neutral re-taken (body still)");
        }
      }
    }
    if (s_baseReady) {
      // Between fresh samples keep the last vector instead of dropping to 0.
      if (fresh) {
        s_vx = shape(tx - s_tiltX0, TILT_DEAD_G, TILT_FULL_G);
        s_vy = shape(ty - s_tiltY0, TILT_DEAD_G, TILT_FULL_G);
      }
      x = s_vx;
      y = s_vy;
    }
  } else {
    s_src = Source::None;
  }
  if (s_src != Source::Joystick && now - s_lastDetect >= REDETECT_MS) {
    s_lastDetect = now;
    if (joystick::detect() != joystick::Type::None) recenter();
  }
  float m = sqrtf(x * x + y * y);
  if (m > 1) { x /= m; y /= m; m = 1; }
  s_vx = x;
  s_vy = y;

  // ---- buttons -----------------------------------------------------------
  const bool aDown = M5.BtnA.isPressed() || s_testA;
  const bool bDown = M5.BtnB.isPressed() || s_testB;
  if (!s_armed) {
    if (aDown || bDown || stickBtn) { clearMotion(); return; }
    s_armed = true;
  }
  const bool aPressed = aDown && !s_aDown;
  const bool bPressed = bDown && !s_bDown;
  // A+B chord = recenter. It needs a deliberate press, so holding B to scroll
  // never recenters by itself:
  //  - A pressed while B is down (B first, at any time; also both in the
  //    same tick). Pressing B tilts the body, so B alone often turns into a
  //    scroll before A arrives; a scroll in progress does not block this.
  //  - B pressed while A's left press is still held back (A first, within
  //    CHORD_MS). Once the left press has reached the host it is a drag.
  if (!s_chord && bPressed && aDown && s_leftOn) {
    diag::logf("mouse: B during drag (A held %lu ms), no recenter", (unsigned long)(now - s_aSince));
  }
  if (!s_chord && ((aPressed && bDown) || (bPressed && aDown && s_aPending))) {
    s_chord = true;
    s_chords++;
    s_aPending = false;
    s_rightPulse = s_leftPulse = 0;
    recenter();
    diag::logf("mouse: A+B recenter");
  }
  s_aDown = aDown;
  if (bPressed) { s_bSince = now; s_bScrolled = false; }
  if (s_chord) {
    s_bDown = bDown;
    if (!aDown && !bDown) s_chord = false;
    s_btn = stickBtn ? 0x01 : 0;
    s_scroll = false;
    clearMotion();
    m = 0;
  } else {
    // A: left press after the chord window; a tap shorter than it is a click.
    if (aPressed) { s_aPending = true; s_aSince = now; }
    if (s_aPending && aDown && now - s_aSince >= CHORD_MS) { s_aPending = false; s_leftOn = true; }
    if (!aDown) {
      if (s_aPending) {
        // A tap: click where A went down. Motion held back during the tap is
        // mostly the jolt of pressing the button, so it is dropped.
        s_leftPulse = 2;
        s_accX = s_accY = 0;
      }
      s_aPending = false;
      s_leftOn = false;
    }
    // B: tap = right click, B + stick = scroll.
    if (bDown && m > 0) s_bScrolled = true;
    if (!bDown && s_bDown && !s_bScrolled && now - s_bSince < timing::LONG_PRESS_MS) {
      s_rightPulse = 2;  // tap: press now, release on a later report
    }
    s_bDown = bDown;
    s_scroll = bDown && s_bScrolled;

    uint8_t btn = 0;
    if (s_leftOn || stickBtn) btn |= 0x01;
    if (s_leftPulse) { btn |= 0x01; s_leftPulse--; }
    if (s_rightPulse) { btn |= 0x02; s_rightPulse--; }
    s_btn = btn;
  }
  const uint8_t btn = s_btn;

  // ---- motion --------------------------------------------------------------
  if (s_scroll) {
    // squared curve: fine control near center
    s_accW += -y * m * SCROLL_MAX * dt;  // stick up / tilt away = scroll up
    s_accP += x * m * SCROLL_MAX * dt;
  } else if (m > 0) {
    const float speed = settings::mouseSpeedPxPerS();
    s_accX += x * m * speed * dt;
    s_accY += y * m * speed * dt;
  }

  if (!blehid::ready()) {
    // Nothing to send to: drop motion so the pointer does not jump on connect.
    s_accX = s_accY = s_accW = s_accP = 0;
    s_sentBtn = 0;
    return;
  }

  // While A's meaning is open (click, drag or chord), the pointer holds still.
  // Motion keeps accumulating (bounded) and follows the press if it is a drag.
  if (s_aPending) {
    s_accX = constrain(s_accX, -127.0f, 127.0f);
    s_accY = constrain(s_accY, -127.0f, 127.0f);
    s_accW = s_accP = 0;
    return;
  }

  // One report per connection interval at most (never faster than the loop).
  uint32_t minGap = blehid::connIntervalUs() / 1000;
  if (minGap < timing::LOOP_PERIOD_MS) minGap = timing::LOOP_PERIOD_MS;
  bool btnChanged = (btn != s_sentBtn);
  if (!btnChanged && now - s_lastSend < minGap) return;

  // A button change goes out alone, so the host applies it before any motion
  // (a drag starts exactly where the button went down).
  int8_t dx = 0, dy = 0, w = 0, p = 0;
  if (!btnChanged) { dx = take(s_accX); dy = take(s_accY); w = take(s_accW); p = take(s_accP); }
  if (!btnChanged && !dx && !dy && !w && !p) return;
  if (blehid::sendMouse(btn, dx, dy, w, p)) {
    s_sentBtn = btn;
    s_lastSend = now;
    input::noteUse();
  }
}

Source source() { return s_src; }

const char* sourceName(Source s) {
  switch (s) {
    case Source::Joystick: return "HAT";
    case Source::Tilt: return "傾き";
    default: return "なし";
  }
}

float vx() { return s_vx; }
float vy() { return s_vy; }
uint8_t buttons() { return s_btn; }
bool scrolling() { return s_scroll; }
uint32_t autoZeros() { return s_autoZeros; }
uint32_t chordCount() { return s_chords; }
void testHold(bool a, bool b) {
  s_testA = a;
  s_testB = b;
}
void testSkewNeutral(float g) {
  s_tiltX0 += g;
  s_tiltY0 += g;
}

}  // namespace mouse
