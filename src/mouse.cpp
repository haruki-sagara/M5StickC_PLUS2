#include "mouse.h"
#include <M5Unified.h>
#include "config.h"
#include "hw/blehid.h"
#include "hw/joystick.h"
#include "motion.h"
#include "sys/diag.h"
#include "sys/input.h"
#include "sys/settings.h"
#include "voice.h"

namespace mouse {
namespace {

// Gyro (air mouse): the pointer follows how fast the body turns, so it stops
// as soon as the hand stops (no neutral pose, nothing to drift away from).
//  - left / right = turning about the vertical (gravity) axis
//  - up / down    = tipping the pointing end up / down (about the user's
//                   horizontal "right" axis, chosen by the up-side setting)
// The bias is removed by the motion service; below GYRO_DEAD_DPS is tremor.
constexpr float GYRO_DEAD_DPS = 1.5f;
// Speed curve: slow turns are scaled down (fine aim), fast ones up.
// gain = clamp(GYRO_CURVE_MIN + rate / GYRO_CURVE_DPS, MIN, MAX)
// 0.35 + rate/150, then 0.6 + rate/100, were still too slow (user feedback).
constexpr float GYRO_CURVE_MIN = 0.8f, GYRO_CURVE_MAX = 1.6f, GYRO_CURVE_DPS = 100.0f;
// px per degree at gain 1 = speed setting (px/s) / this (800 -> 20 px/deg;
// 60 was too slow).
constexpr float GYRO_PX_DIV = 40.0f;
constexpr float GYRO_SCROLL_DEG = 6.0f;    // degrees of turn per wheel notch
constexpr float GYRO_SHOW_DPS = 150.0f;    // rate drawn at the pad's edge
constexpr float GYRO_B_SCROLL_DPS = 25.0f; // B + a turn this fast = scroll, not right click
constexpr uint32_t GYRO_BTN_MUTE_MS = 120; // a button press shakes the body: hold the pointer
constexpr float GRAV_LP = 0.08f;           // gravity low-pass per sample
// Mix: hung from the strap (the hole is at the A / USB end, so the HAT end
// points down) the body swings and turns by itself; the gyro is then ignored.
// "Down" = the HAT end (+Y) within HANG_IN of straight down; it counts as
// picked up again only after leaving HANG_OUT for HANG_EXIT_MS (a swing does
// not flicker it).
constexpr float HANG_IN_COS = -0.819f;     // cos(145 deg): within 35 deg of down
constexpr float HANG_OUT_COS = -0.643f;    // cos(130 deg): more than 50 deg from down
constexpr uint32_t HANG_EXIT_MS = 300;
// Mix: stick gestures. Leaving the center, the stick's first clear direction
// picks the gesture until it is back at the center:
//   up / down    scroll (wheel)
//   left / right select: left button held, the stick moves the pointer
//                (both axes) like a drag, released back at the center
// HAT press: the left button, held while pressed (click or drag). A long
// press used to be a right click, which made dragging impossible.
constexpr float GEST_DECIDE = 0.30f;       // deflection that decides the gesture
constexpr uint32_t PUSH_SETTLE_MS = 150;   // after a press: the knob wobbles, no new gesture
enum class Gest : uint8_t { Idle, Scroll, Select };
constexpr float SCROLL_MAX = 18.0f;    // wheel notches per second at full deflection
// Mix has its own stick scroll curve (user request), notches per second:
// slow up to the knee (SLOW * deflection^2), then a straight line up to MAX.
constexpr float MIX_SCROLL_MAX = 540.0f;
constexpr float MIX_SCROLL_SLOW = 54.0f;
constexpr float MIX_SCROLL_KNEE = 0.5f;
constexpr float MIX_GYRO_SCROLL_GAIN = 15.0f;  // Mix, B + turn: times GYRO_SCROLL_DEG's rate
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
Mode s_mode = Mode::Gyro;
bool s_armed = false;          // false until every button is released after entry
Source s_src = Source::None;
float s_vx = 0, s_vy = 0;
float s_accX = 0, s_accY = 0, s_accW = 0, s_accP = 0;
float s_up[3] = {0, 0, 0};      // low-passed gravity (up) in body axes
bool s_upOk = false;
bool s_hanging = false;          // Mix: hung by the strap, gyro ignored
uint32_t s_hangOutSince = 0;
uint32_t s_gyroMuteUntil = 0;
uint32_t s_lastGyro = 0;         // millis of the previous IMU sample used
uint8_t s_btn = 0, s_sentBtn = 0;
bool s_bDown = false, s_bScrolled = false;
uint32_t s_bSince = 0;
uint8_t s_rightPulse = 0;      // ticks left to hold a tap-generated right click
bool s_scroll = false;
bool s_scrollLatch = false;    // HAT press toggles: the stick scrolls
bool s_stickBtnWas = false;
Gest s_gest = Gest::Idle;      // Mix only
bool s_stickCentered = false;  // a gesture starts only after the stick was seen centered
uint32_t s_pushUp = 0;
bool s_pushBlock = false;     // this HAT press does not count (it overlapped an A+B chord)
uint32_t s_last = 0, s_lastSend = 0, s_lastDetect = 0;

bool s_aDown = false;
bool s_aPending = false;       // A is down but its left press is not sent yet
uint32_t s_aSince = 0;
bool s_leftOn = false;         // left press reported for the current A hold
uint8_t s_leftPulse = 0;       // quick A tap shorter than CHORD_MS
bool s_chord = false;          // A+B chord active: everything muted until both released
uint32_t s_chords = 0;
bool s_testA = false, s_testB = false;
bool s_voiceMute = false;      // Mix: the press that ended the dictation does nothing else

// One fresh IMU sample -> turn of the body this sample, in degrees, as
// pointer axes (x right, y down) before the reversal settings. Returns false
// when no new sample arrived (never reuses stale data).
bool readGyroTurn(float dt, float& dx, float& dy) {
  if (!motion::fresh()) return false;
  float a[3], w[3];
  motion::accel(a[0], a[1], a[2]);
  motion::gyro(w[0], w[1], w[2]);
  if (!s_upOk) { for (int i = 0; i < 3; ++i) s_up[i] = a[i]; s_upOk = true; }
  else for (int i = 0; i < 3; ++i) s_up[i] += (a[i] - s_up[i]) * GRAV_LP;
  float n = sqrtf(s_up[0] * s_up[0] + s_up[1] * s_up[1] + s_up[2] * s_up[2]);
  if (n < 0.3f) return false;  // free fall / violent shake: no usable "up"
  const float u[3] = {s_up[0] / n, s_up[1] / n, s_up[2] / n};
  // The user's right in body axes (IMU: +X = UI top, +Y = UI left; flip
  // rotates the UI 180 degrees). The up-side setting turns the grip by 90s.
  const Settings& cfg = settings::get();
  const float sg = cfg.flip ? -1.0f : 1.0f;
  float r[3] = {0, 0, 0};
  switch (cfg.gyroUp & 3) {
    case 1: r[0] = -sg; break;  // UI right is up: right = UI bottom
    case 2: r[1] = sg; break;   // upside down: right = UI left
    case 3: r[0] = sg; break;   // UI left is up: right = UI top
    default: r[1] = -sg; break; // right = UI right
  }
  // Horizontal part of "right" (the axis the pointing end tips about).
  float d = r[0] * u[0] + r[1] * u[1] + r[2] * u[2];
  float h[3] = {r[0] - d * u[0], r[1] - d * u[1], r[2] - d * u[2]};
  float hn = sqrtf(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
  if (hn < 0.35f) { h[0] = r[0]; h[1] = r[1]; h[2] = r[2]; hn = 1; }  // "right" points up/down: use it as is
  // Turning left about "up" is positive (right-hand rule): pointer x = -yaw.
  // Tipping the pointing end up is positive about "right": pointer y (down) = -pitch.
  float yaw = w[0] * u[0] + w[1] * u[1] + w[2] * u[2];
  float pitch = (w[0] * h[0] + w[1] * h[1] + w[2] * h[2]) / hn;
  float vx = -yaw, vy = -pitch;
  float rate = sqrtf(vx * vx + vy * vy);
  if (rate <= GYRO_DEAD_DPS) { dx = dy = 0; return true; }
  float k = (rate - GYRO_DEAD_DPS) / rate;  // soft dead zone: no step at its edge
  dx = vx * k * dt;
  dy = vy * k * dt;
  return true;
}

void clearMotion() {
  s_vx = s_vy = 0;
  s_accX = s_accY = s_accW = s_accP = 0;
}

// Per-input direction settings, in screen axes (x right, y down): first the
// "up" side (pushing / tilting toward that side moves the pointer up), then
// the reversals. Applies to the pointer and to scrolling.
void orient(float& x, float& y, bool stick) {
  const Settings& cfg = settings::get();
  const float ix = x, iy = y;
  switch (stick ? cfg.stickUp : cfg.gyroUp) {
    case 1: x = iy;  y = -ix; break;  // up = screen right
    case 2: x = -ix; y = -iy; break;  // up = screen bottom
    case 3: x = -iy; y = ix;  break;  // up = screen left
    default: break;                   // up = screen top
  }
  if (stick ? cfg.stickInvX : cfg.gyroInvX) x = -x;
  if (stick ? cfg.stickInvY : cfg.gyroInvY) y = -y;
}

// Scales (x, y) down to length 1 if longer; returns the resulting length.
float clampUnit(float& x, float& y) {
  float m = sqrtf(x * x + y * y);
  if (m > 1) { x /= m; y /= m; m = 1; }
  return m;
}

// Stick scroll speed (notches per second) at deflection m, 0..1.
float stickScrollRate(float m, bool mix) {
  if (!mix) return m * m * SCROLL_MAX;
  if (m <= MIX_SCROLL_KNEE) return m * m * MIX_SCROLL_SLOW;
  constexpr float atKnee = MIX_SCROLL_KNEE * MIX_SCROLL_KNEE * MIX_SCROLL_SLOW;
  return atKnee + (MIX_SCROLL_MAX - atKnee) * (m - MIX_SCROLL_KNEE) / (1.0f - MIX_SCROLL_KNEE);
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

void setActive(bool on, Mode m) {
  if (on == s_active && (!on || m == s_mode)) return;
  if (on && s_active) setActive(false);
  s_active = on;
  if (on) s_mode = m;
  clearMotion();
  s_rightPulse = s_leftPulse = 0;
  s_bDown = s_bScrolled = s_scroll = false;
  s_scrollLatch = s_stickBtnWas = false;
  s_gest = Gest::Idle;
  s_stickCentered = s_pushBlock = false;
  s_aDown = s_aPending = s_leftOn = s_chord = s_voiceMute = false;
  if (on) {
    s_armed = false;
    s_src = Source::None;
    s_upOk = false;
    s_hanging = false;
    s_hangOutSince = 0;
    s_gyroMuteUntil = 0;
    s_lastGyro = 0;
    if (s_mode != Mode::Gyro && joystick::type() == joystick::Type::None) joystick::detect();
    recenter();
    s_last = s_lastDetect = millis();
  } else {
    voice::stop();
    // Never leave a button stuck down on the host.
    if (s_sentBtn) blehid::sendMouse(0, 0, 0);
    s_btn = s_sentBtn = 0;
  }
  diag::logf("mouse: %s%s", on ? "on" : "off", on ? (s_mode == Mode::Stick ? " (stick)" : s_mode == Mode::Mix ? " (mix)" : " (gyro)") : "");
}

bool active() { return s_active; }
Mode mode() { return s_mode; }

void recenter() {
  if (s_mode != Mode::Gyro && joystick::type() != joystick::Type::None) {
    joystick::State st;
    if (joystick::read(st)) joystick::captureCenter();
  }
  // The gyro has no neutral (it follows turning, not the pose).
  clearMotion();
}

static void updateHanging(uint32_t now) {
  const float n = sqrtf(s_up[0] * s_up[0] + s_up[1] * s_up[1] + s_up[2] * s_up[2]);
  if (n < 0.3f) return;  // no usable "up": keep the current state
  const float c = s_up[1] / n;  // +1 = HAT end up, -1 = HAT end down
  if (!s_hanging) {
    if (c < HANG_IN_COS) { s_hanging = true; s_hangOutSince = 0; diag::logf("mouse: hanging, gyro off"); }
  } else if (c > HANG_OUT_COS) {
    if (!s_hangOutSince) s_hangOutSince = now ? now : 1;
    if (now - s_hangOutSince >= HANG_EXIT_MS) { s_hanging = false; diag::logf("mouse: picked up, gyro on"); }
  } else {
    s_hangOutSince = 0;
  }
}

void tick(uint32_t now) {
  if (!s_active) return;
  uint32_t dtMs = now - s_last;
  s_last = now;
  if (dtMs > 50) dtMs = 50;  // after a stall, do not jump
  const float dt = dtMs / 1000.0f;

  // ---- input sources ---------------------------------------------------
  const bool useStick = s_mode != Mode::Gyro;
  const bool useTilt = s_mode != Mode::Stick;
  bool stickBtn = false, haveStick = false, haveTilt = false;
  float sx = 0, sy = 0, gx = 0, gy = 0;
  if (useStick) {
    if (joystick::type() != joystick::Type::None) {
      haveStick = true;
      joystick::State st;
      if (joystick::read(st)) {
        joystick::screenXY(st, sx, sy);  // screen axes; HID +y is down too
        stickBtn = st.pressed;
      }
    } else if (now - s_lastDetect >= REDETECT_MS) {
      s_lastDetect = now;
      if (joystick::detect() != joystick::Type::None) recenter();
    }
  }
  // Gyro: degrees turned this tick (gtx, gty) and the turn rate (dps).
  float gtx = 0, gty = 0, gRate = 0;
  if (useTilt) {
    haveTilt = true;
    // The IMU may deliver less often than the loop runs: integrate over the
    // time since the previous sample, not the loop's tick.
    float gdt = s_lastGyro ? (now - s_lastGyro) / 1000.0f : dt;
    if (gdt > 0.05f) gdt = 0.05f;
    if (motion::fresh()) s_lastGyro = now;
    if (readGyroTurn(gdt, gtx, gty)) {
      const Settings& cfg = settings::get();
      if (cfg.gyroInvX) gtx = -gtx;
      if (cfg.gyroInvY) gty = -gty;
      if (gdt > 0) {
        gRate = sqrtf(gtx * gtx + gty * gty) / gdt;
        gx = gtx / gdt / GYRO_SHOW_DPS;
        gy = gty / gdt / GYRO_SHOW_DPS;
      }
    }
    if (s_mode == Mode::Mix && s_upOk) {
      updateHanging(now);
      if (s_hanging) gtx = gty = gRate = gx = gy = 0;
    }
  }
  s_src = haveStick && haveTilt ? Source::Both : haveStick ? Source::Joystick : haveTilt ? Source::Tilt : Source::None;
  orient(sx, sy, true);
  // Stick: squared curve (fine control near the center) at its own speed.
  const float ms = clampUnit(sx, sy);
  const float speedS = settings::mouseSpeedPxPerS(true);
  float vxPx = sx * ms * speedS;
  float vyPx = sy * ms * speedS;
  // Gyro: pixels for the degrees turned, with the speed curve.
  float gk = GYRO_CURVE_MIN + gRate / GYRO_CURVE_DPS;
  if (gk > GYRO_CURVE_MAX) gk = GYRO_CURVE_MAX;
  const float pxPerDeg = settings::mouseSpeedPxPerS(false) / GYRO_PX_DIV * gk;
  // Shown deflection (stick plus turn rate), at most 1.
  clampUnit(gx, gy);
  float x = sx * ms + gx, y = sy * ms + gy;
  clampUnit(x, y);
  s_vx = x;
  s_vy = y;
  const bool gyroMuted = (int32_t)(now - s_gyroMuteUntil) < 0;

  // ---- buttons -----------------------------------------------------------
  const bool aDown = M5.BtnA.isPressed() || s_testA;
  const bool bDown = M5.BtnB.isPressed() || s_testB;
  if (!s_armed) {
    if (aDown || bDown || stickBtn) { clearMotion(); return; }
    s_stickBtnWas = false;
    s_armed = true;
  }
  const bool aPressed = aDown && !s_aDown;
  const bool bPressed = bDown && !s_bDown;
  if (aDown != s_aDown || bDown != s_bDown || stickBtn != s_stickBtnWas) s_gyroMuteUntil = now + GYRO_BTN_MUTE_MS;
  // Mix, dictation: any button ends it. The pointer rests: the stick cannot be
  // read and the body is held up to the mouth.
  if (voice::busy() || s_voiceMute) {
    if ((aPressed || bPressed) && !s_voiceMute) { voice::stop(); s_voiceMute = true; }
    if (!aDown && !bDown) s_voiceMute = false;
    s_aDown = aDown;
    s_bDown = bDown;
    s_bScrolled = true;  // letting go of B is no right click
    s_aPending = s_leftOn = s_scroll = false;
    s_rightPulse = s_leftPulse = 0;
    s_gest = Gest::Idle;
    s_stickCentered = false;
    s_stickBtnWas = stickBtn;
    s_pushBlock = true;
    s_btn = 0;
    clearMotion();
    if (s_sentBtn && blehid::sendMouse(0, 0, 0)) s_sentBtn = 0;
    return;
  }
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
    s_btn = 0;
    s_scroll = false;
    s_stickBtnWas = stickBtn;  // a press during the chord does not toggle
    s_pushBlock = true;        // nor press the left button
    s_gest = Gest::Idle;
    s_stickCentered = false;
    clearMotion();
  } else {
    // A: left press after the chord window; a tap shorter than it is a click.
    // Mix: A starts the dictation instead, at the same moments.
    if (aPressed) { s_aPending = true; s_aSince = now; }
    if (s_mode == Mode::Mix && s_aPending && (!aDown || now - s_aSince >= CHORD_MS)) {
      s_aPending = false;
      voice::start();
    }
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
    if (bDown && (ms > 0 || gRate >= GYRO_B_SCROLL_DPS)) s_bScrolled = true;
    if (!bDown && s_bDown && !s_bScrolled && now - s_bSince < timing::LONG_PRESS_MS) {
      s_rightPulse = 2;  // tap: press now, release on a later report
    }
    s_bDown = bDown;
    if (s_mode == Mode::Mix) {
      // HAT press = left button while held (sent at once: click or drag).
      if (stickBtn && !s_stickBtnWas) { s_pushBlock = false; diag::logf("mouse: HAT press, left down"); }
      if (!stickBtn && s_stickBtnWas) s_pushUp = now;
      // Stick gesture: decided once per excursion from the center.
      if (ms == 0) {
        if (s_gest == Gest::Select) diag::logf("mouse: select end");
        s_gest = Gest::Idle;
        s_stickCentered = true;
      } else if (s_gest == Gest::Idle && s_stickCentered && !bDown && !stickBtn &&
                 now - s_pushUp >= PUSH_SETTLE_MS && ms >= GEST_DECIDE) {
        s_gest = fabsf(sx) > fabsf(sy) ? Gest::Select : Gest::Scroll;
        s_stickCentered = false;
        diag::logf("mouse: stick %s", s_gest == Gest::Select ? "select (left held)" : "scroll");
      }
    } else if (stickBtn && !s_stickBtnWas) {
      // HAT press: scroll mode on / off (on the press, once per press).
      s_scrollLatch = !s_scrollLatch;
      s_accX = s_accY = s_accW = s_accP = 0;
      diag::logf("mouse: scroll mode %s", s_scrollLatch ? "on" : "off");
    }
    s_stickBtnWas = stickBtn;
    s_scroll = (bDown && s_bScrolled) || s_scrollLatch;

    uint8_t btn = 0;
    if (s_leftOn || s_gest == Gest::Select) btn |= 0x01;
    if (s_mode == Mode::Mix && stickBtn && !s_pushBlock) btn |= 0x01;
    if (s_leftPulse) { btn |= 0x01; s_leftPulse--; }
    if (s_rightPulse) { btn |= 0x02; s_rightPulse--; }
    s_btn = btn;
  }
  const uint8_t btn = s_btn;

  // ---- motion --------------------------------------------------------------
  if (s_chord) {
    // muted (cleared above)
  } else {
    // Stick role. Stick app: moves, or scrolls (B / scroll mode). Mix: its
    // gesture; with none, B + stick still scrolls.
    // Stick scroll: stickScrollRate() along the stick's direction (up = scroll up).
    const bool mix = s_mode == Mode::Mix;
    const float scrollK = ms > 0 ? stickScrollRate(ms, mix) / ms : 0;  // per unit of sx / sy
    const float gyroScrollK = mix ? MIX_GYRO_SCROLL_GAIN : 1.0f;
    if (mix && s_gest == Gest::Scroll) {
      s_accW += -sy * scrollK * dt;
    } else if (mix && s_gest == Gest::Select) {
      s_accX += vxPx * dt;
      s_accY += vyPx * dt;
    } else if (s_scroll) {
      s_accW += -sy * scrollK * dt;
      s_accP += sx * scrollK * dt;
    } else if (!mix) {
      s_accX += vxPx * dt;
      s_accY += vyPx * dt;
    }
    // Gyro: notches / pixels per degree turned (tip the end up = scroll up).
    if (!gyroMuted && s_scroll) {
      s_accW += -gty / GYRO_SCROLL_DEG * gyroScrollK;
      s_accP += gtx / GYRO_SCROLL_DEG * gyroScrollK;
    } else if (!gyroMuted) {
      s_accX += gtx * pxPerDeg;
      s_accY += gty * pxPerDeg;
    }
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

  // Reports still waiting for the radio: keep adding the motion up meanwhile.
  if (blehid::congested()) return;
  bool btnChanged = (btn != s_sentBtn);
  if (!btnChanged && now - s_lastSend < timing::LOOP_PERIOD_MS) return;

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
    case Source::Tilt: return "ジャイロ";
    case Source::Both: return "ジャイロ+HAT";
    default: return "なし";
  }
}

float vx() { return s_vx; }
float vy() { return s_vy; }
uint8_t buttons() { return s_btn; }
bool scrolling() { return s_scroll || s_gest == Gest::Scroll; }
bool selecting() { return s_gest == Gest::Select; }
bool scrollLatched() { return s_scrollLatch; }
bool hanging() { return s_active && s_hanging; }
uint32_t chordCount() { return s_chords; }
void testHold(bool a, bool b) {
  s_testA = a;
  s_testB = b;
}

}  // namespace mouse
