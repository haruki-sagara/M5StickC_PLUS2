#pragma once
#include <Arduino.h>

// Motion service: the only reader of the IMU. Every user (pointer engine,
// sensor screen, 3D view, console) reads through here, so no two readers race
// for "fresh" samples.
//  - Gyro bias is learned whenever the body rests. It drifts with temperature
//    (measured about 3 dps at 39 C), enough to break rest detection and to
//    spin the heading by hundreds of degrees per minute if left in.
//  - An orientation estimate (Mahony filter: gyro + gravity) runs only while
//    someone needs it. There is no magnetometer, so the heading (yaw) slowly
//    drifts; zero() re-takes the heading. Tilt always follows gravity.
// Body axes (IMU, as in M5Stack's axis diagram): +Z out of the screen, +Y along
// the long side toward the screen end (away from button A and USB; the left
// end when the UI is upright, flip off), +X along the short side (top of the UI).
// View frame (pose()): +x right, +y up (against gravity), +z toward the viewer.
// The viewer stands where the body's UI-right pointed to the right at zero().
namespace motion {

struct Quat {
  float w, x, y, z;
};

void begin();
void tick(uint32_t nowMs);  // call every loop, before any user

bool available();           // IMU found
bool fresh();               // a new sample arrived this tick
void accel(float& x, float& y, float& z);  // g (reads +1 on the axis pointing up)
void gyro(float& x, float& y, float& z);   // dps, bias removed
float gyroMag();            // |gyro| in dps, bias removed
bool biasLearned();
uint32_t biasUpdates();
void bias(float& x, float& y, float& z);   // dps

// Orientation. Owners set their bit; the filter runs while any bit is set.
// NEED_SCREEN = the 3D app is open: the pose also goes to the paired BLE host.
enum : uint8_t { NEED_SCREEN = 1, NEED_STREAM = 2 };
void need(uint8_t who, bool on);
bool fusing();
Quat pose();                // body -> view frame
void zero();                // heading: the body's current UI-right becomes view right
// Degrees, 0/0/0 = upright (UI readable, screen facing the viewer):
// yaw + = turned to the right, pitch + = screen facing up (+90 = flat on a
// desk), roll + = turned clockwise (right end down).
void euler(float& yaw, float& pitch, float& roll);

// Serial stream for the PC 3D viewer: "Q w x y z" lines at about 50 Hz.
void setStream(bool on);
bool streaming();
bool sendingBle();          // attitude reports reached the BLE stack in the last 0.5 s

}  // namespace motion
