#pragma once
#include <Arduino.h>

// BLE HID mouse transport (NimBLE). One host at a time, bonded with
// "Just Works" pairing. Thread model: NimBLE callbacks only update flags;
// reports are sent from the loop task.
namespace blehid {

enum class State : uint8_t {
  Off,          // stack not started or disabled
  Advertising,  // waiting for a host
  Connected,    // link up, not yet encrypted
  Ready,        // encrypted + host subscribed to the input report
};

bool begin(const char* name);  // starts the stack once; idempotent
void setEnabled(bool on);      // runtime on/off without tearing the stack down
void tick(uint32_t nowMs);     // battery level, advertising watchdog
State state();
const char* stateName(State s);
bool ready();

// buttons: bit0 left, bit1 right, bit2 middle
bool sendMouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel = 0, int8_t pan = 0);

int bondCount();
void refreshHost();            // "Service Changed": the host re-reads the GATT table
bool forgetAll();              // deletes bonds; drops the current link
const char* peerAddress();     // "" when not connected
uint32_t connIntervalUs();     // 0 when not connected
uint32_t sentReports();
uint32_t failedReports();

// Attitude for the PC 3D viewer, on the same bonded HID link as the mouse: a
// game-pad collection (report 2) that browsers read with the Gamepad API, no
// picker or permission needed. Axes X, Y, Z, Rx = w, x, y, z (Q15); buttons
// 1-8 = flags (bit0 gyro bias learned, bit1 settled, bit2 UI flipped).
bool sendOrient(const int16_t q[4], uint8_t flags);
uint32_t orientSent();

}  // namespace blehid
