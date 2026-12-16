#include "motion.h"
#include <M5Unified.h>
#include "hw/blehid.h"
#include "sys/diag.h"
#include "sys/settings.h"

namespace motion {
namespace {

constexpr float DEG = 0.01745329252f;
constexpr float KP = 2.0f;                // gravity correction gain (1/s)
constexpr float KP_START = 10.0f;         // fast settle right after the filter starts
constexpr uint32_t START_MS = 1000;
constexpr float ACC_MIN = 0.85f, ACC_MAX = 1.15f;  // trust gravity only near 1 g
// Rest window for bias learning. Spans (max - min) rather than magnitudes, so
// the bias itself does not hide a resting body.
constexpr uint32_t STILL_MS = 600;
constexpr float STILL_ACC_SPAN = 0.02f;   // g
constexpr float STILL_GYRO_SPAN = 1.2f;   // dps
constexpr uint16_t STILL_MIN_N = 20;
constexpr uint32_t STREAM_MS = 20;
constexpr float H = 0.70710678f;  // cos 45 = sin 45 (quarter turns)

bool s_ok = false;
bool s_fresh = false;
float s_a[3] = {0, 0, 1};
float s_raw[3] = {0, 0, 0};
float s_g[3] = {0, 0, 0};
float s_bias[3] = {0, 0, 0};
bool s_biasOk = false;
uint32_t s_biasN = 0;
uint32_t s_lastUs = 0;

struct Window {
  uint32_t since;
  float aMin[3], aMax[3], gMin[3], gMax[3], gSum[3];
  uint16_t n;
} s_w{};

uint8_t s_need = 0;
bool s_stream = false;
bool s_fusing = false;
uint32_t s_fuseSince = 0;
bool s_settled = false;   // heading re-taken once the fast start phase ends
Quat s_q{1, 0, 0, 0};     // body -> world (world +Z up, heading free)
Quat s_view{1, 0, 0, 0};  // world -> view, rebuilt by zero()
uint32_t s_lastStream = 0, s_lastBle = 0;
uint32_t s_bleOkAt = 0;   // last attitude report the BLE stack accepted

Quat mul(const Quat& a, const Quat& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
          a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
// v' = q v q*
void rotate(const Quat& q, const float v[3], float o[3]) {
  float tx = 2 * (q.y * v[2] - q.z * v[1]), ty = 2 * (q.z * v[0] - q.x * v[2]), tz = 2 * (q.x * v[1] - q.y * v[0]);
  o[0] = v[0] + q.w * tx + (q.y * tz - q.z * ty);
  o[1] = v[1] + q.w * ty + (q.z * tx - q.x * tz);
  o[2] = v[2] + q.w * tz + (q.x * ty - q.y * tx);
}
void normalize(Quat& q) {
  float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n < 1e-6f) { q = {1, 0, 0, 0}; return; }
  q.w /= n; q.x /= n; q.y /= n; q.z /= n;
}

void winStart(uint32_t now) {
  s_w.since = now;
  for (int i = 0; i < 3; ++i) {
    s_w.aMin[i] = s_w.aMax[i] = s_a[i];
    s_w.gMin[i] = s_w.gMax[i] = s_w.gSum[i] = s_raw[i];
  }
  s_w.n = 1;
}

void winFeed(uint32_t now) {
  for (int i = 0; i < 3; ++i) {
    s_w.aMin[i] = fminf(s_w.aMin[i], s_a[i]); s_w.aMax[i] = fmaxf(s_w.aMax[i], s_a[i]);
    s_w.gMin[i] = fminf(s_w.gMin[i], s_raw[i]); s_w.gMax[i] = fmaxf(s_w.gMax[i], s_raw[i]);
    if (s_w.aMax[i] - s_w.aMin[i] > STILL_ACC_SPAN || s_w.gMax[i] - s_w.gMin[i] > STILL_GYRO_SPAN) {
      winStart(now);
      return;
    }
  }
  for (int i = 0; i < 3; ++i) s_w.gSum[i] += s_raw[i];
  s_w.n++;
  if (now - s_w.since < STILL_MS || s_w.n < STILL_MIN_N) return;
  for (int i = 0; i < 3; ++i) s_bias[i] = s_w.gSum[i] / s_w.n;
  if (!s_biasOk) diag::logf("motion: gyro bias learned %+.2f %+.2f %+.2f dps", s_bias[0], s_bias[1], s_bias[2]);
  s_biasOk = true;
  s_biasN++;
  winStart(now);
}

// Roll / pitch from gravity, heading 0.
Quat fromGravity() {
  float roll = atan2f(s_a[1], s_a[2]);
  float pitch = atan2f(-s_a[0], sqrtf(s_a[1] * s_a[1] + s_a[2] * s_a[2]));
  float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
  return {cr * cp, sr * cp, cr * sp, -sr * sp};
}

// One Mahony step. q maps body to world; world +Z is up.
void fuse(float dt, uint32_t now) {
  float gx = s_g[0] * DEG, gy = s_g[1] * DEG, gz = s_g[2] * DEG;
  float ax = s_a[0], ay = s_a[1], az = s_a[2];
  float n = sqrtf(ax * ax + ay * ay + az * az);
  if (n > ACC_MIN && n < ACC_MAX) {
    ax /= n; ay /= n; az /= n;
    const Quat& q = s_q;
    // "up" predicted in body axes
    float vx = 2 * (q.x * q.z - q.w * q.y);
    float vy = 2 * (q.w * q.x + q.y * q.z);
    float vz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;
    float ex = ay * vz - az * vy, ey = az * vx - ax * vz, ez = ax * vy - ay * vx;
    float kp = (now - s_fuseSince < START_MS) ? KP_START : KP;
    gx += kp * ex; gy += kp * ey; gz += kp * ez;
  }
  Quat q = s_q;
  float h = 0.5f * dt;
  s_q.w += h * (-q.x * gx - q.y * gy - q.z * gz);
  s_q.x += h * (q.w * gx + q.y * gz - q.z * gy);
  s_q.y += h * (q.w * gy - q.x * gz + q.z * gx);
  s_q.z += h * (q.w * gz + q.x * gy - q.y * gx);
  normalize(s_q);
}

void updateFusing(uint32_t now) {
  bool want = s_ok && (s_need || s_stream);
  if (want == s_fusing) return;
  s_fusing = want;
  if (want) {
    // Start from gravity; the heading is taken from the starting pose.
    s_q = fromGravity();
    zero();
    s_fuseSince = now;
    s_settled = false;
  }
}

}  // namespace

void begin() {
  s_ok = M5.Imu.isEnabled();
  s_lastUs = micros();
  winStart(millis());
}

void tick(uint32_t now) {
  s_fresh = false;
  if (!s_ok) return;
  if (!M5.Imu.update()) {
    updateFusing(now);
    return;
  }
  uint32_t us = micros();
  float dt = (us - s_lastUs) * 1e-6f;
  s_lastUs = us;
  if (dt > 0.05f) dt = 0.05f;  // after a stall, do not over-rotate
  M5.Imu.getAccel(&s_a[0], &s_a[1], &s_a[2]);
  M5.Imu.getGyro(&s_raw[0], &s_raw[1], &s_raw[2]);
  for (int i = 0; i < 3; ++i) s_g[i] = s_raw[i] - s_bias[i];
  s_fresh = true;
  winFeed(now);

  bool was = s_fusing;
  updateFusing(now);
  if (s_fusing && was) {
    fuse(dt, now);
    // The first gravity sample is noisy (measured 1-2 degrees off); once the
    // fast start phase has settled, take the heading again.
    if (!s_settled && now - s_fuseSince >= START_MS) { s_settled = true; zero(); }
  }

  if (s_stream && now - s_lastStream >= STREAM_MS) {
    s_lastStream = now;
    Quat p = pose();
    Serial.printf("Q %.4f %.4f %.4f %.4f\n", p.w, p.x, p.y, p.z);
  }
  // BLE: while the 3D app is open, the pose goes to the paired host all the
  // time, like the mouse (game-pad report; a viewer page just listens).
  if (s_fusing && (s_need & NEED_SCREEN) && blehid::ready() && now - s_lastBle >= STREAM_MS) {
    s_lastBle = now;
    Quat p = pose();
    int16_t q[4] = {(int16_t)lroundf(p.w * 32767), (int16_t)lroundf(p.x * 32767),
                    (int16_t)lroundf(p.y * 32767), (int16_t)lroundf(p.z * 32767)};
    uint8_t flags = (s_biasOk ? 0x01 : 0) | (s_settled ? 0x02 : 0) | (settings::get().flip ? 0x04 : 0);
    if (blehid::sendOrient(q, flags)) s_bleOkAt = now ? now : 1;
  }
}

bool available() { return s_ok; }
bool fresh() { return s_fresh; }
void accel(float& x, float& y, float& z) { x = s_a[0]; y = s_a[1]; z = s_a[2]; }
void gyro(float& x, float& y, float& z) { x = s_g[0]; y = s_g[1]; z = s_g[2]; }
float gyroMag() { return sqrtf(s_g[0] * s_g[0] + s_g[1] * s_g[1] + s_g[2] * s_g[2]); }
bool biasLearned() { return s_biasOk; }
uint32_t biasUpdates() { return s_biasN; }
void bias(float& x, float& y, float& z) { x = s_bias[0]; y = s_bias[1]; z = s_bias[2]; }

void need(uint8_t who, bool on) {
  if (on) s_need |= who;
  else s_need &= ~who;
  updateFusing(millis());
}

bool fusing() { return s_fusing; }

Quat pose() {
  Quat p = mul(s_view, s_q);
  normalize(p);
  if (p.w < 0) p = {-p.w, -p.x, -p.y, -p.z};  // one sign, so the stream never flips
  return p;
}

// Only the heading is free (no magnetometer); tilt stays true to gravity.
// The view's "right" is the body's UI-right (-Y, or +Y when the UI is flipped)
// laid flat. A body standing on its end has no usable UI-right: its screen
// normal is taken as "toward the viewer" instead.
void zero() {
  const float uiRight[3] = {0, settings::get().flip ? 1.0f : -1.0f, 0};
  const float screen[3] = {0, 0, 1};
  float r[3], t[3];
  rotate(s_q, uiRight, r);
  float rx = r[0], ry = r[1];
  if (rx * rx + ry * ry < 0.35f * 0.35f) {
    rotate(s_q, screen, t);
    rx = -t[1];  // right = toward x up
    ry = t[0];
  }
  float psi = atan2f(ry, rx);
  // world -> view: turn the heading away (right -> +X), then Z-up to Y-up.
  Quat yaw{cosf(psi / 2), 0, 0, -sinf(psi / 2)};
  Quat up{H, -H, 0, 0};
  s_view = mul(up, yaw);
  normalize(s_view);
  diag::logf("motion: heading re-taken");
}

// From two body directions in the view frame: the UI-right (long side) and
// the screen normal. Unlike Euler angles these stay steady for a body lying
// flat on a desk, the most common pose (singular only standing on its end).
void euler(float& yaw, float& pitch, float& roll) {
  const float uiRight[3] = {0, settings::get().flip ? 1.0f : -1.0f, 0};
  const float screen[3] = {0, 0, 1};
  Quat p = pose();
  float r[3], f[3];
  rotate(p, uiRight, r);
  rotate(p, screen, f);
  yaw = atan2f(-r[2], r[0]) / DEG;                    // + = turned to the right
  pitch = asinf(fmaxf(-1, fminf(1, f[1]))) / DEG;     // + = screen facing up
  roll = -asinf(fmaxf(-1, fminf(1, r[1]))) / DEG;     // + = right end down (clockwise)
}

void setStream(bool on) {
  if (on == s_stream) return;
  s_stream = on;
  updateFusing(millis());
  diag::logf("motion: stream %s", on ? "on" : "off");
}

bool streaming() { return s_stream; }

bool sendingBle() { return s_bleOkAt && (int32_t)(millis() - s_bleOkAt) < 500; }

}  // namespace motion
