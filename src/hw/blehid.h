#pragma once
#include <Arduino.h>

// Bluetooth link to the PC. Since 0.7.0 this is classic Bluetooth (Bluedroid),
// not BLE: one paired device is a mouse + game pad + keyboard (HID) and a
// headset microphone (HFP hands-free, 16 kHz mSBC). Windows takes a microphone
// only over classic Bluetooth. The name "blehid" is kept for its callers.
// Thread model: the stack's callbacks only update flags and counters; reports
// are sent from the loop task.
namespace blehid {

enum class State : uint8_t {
  Off,          // stack not started or disabled
  Advertising,  // waiting for a host (discoverable and connectable)
  Connected,    // the headset is linked, the mouse is not yet
  Ready,        // HID connected
};

bool begin(const char* name);  // starts the stack once; idempotent
void setEnabled(bool on);      // runtime on/off without tearing the stack down
void tick(uint32_t nowMs);     // logs, reconnecting to the paired host
State state();
const char* stateName(State s);
bool ready();
// While on, the link stays awake. Otherwise the host lets it sleep for about a
// second at a time (Windows does so for headsets), and a report waits that long.
void setLowLatency(bool on);
bool congested();              // reports are queued up: wait before the next one

// buttons: bit0 left, bit1 right, bit2 middle
bool sendMouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel = 0, int8_t pan = 0);
// One key with modifiers (HID usage codes); (0, 0) releases everything.
bool sendKey(uint8_t modifiers, uint8_t key);

int bondCount();
bool forgetAll();              // deletes bonds; drops the current link
const char* peerAddress();     // "" when not connected
uint32_t sentReports();
uint32_t failedReports();

// Headset microphone. The host opens and closes the audio link (it does so
// when a program starts / stops recording from this device).
bool micLink();                // the headset service is connected
bool audioOpen();              // the host is recording
// Fills buf with sz bytes of 16 kHz mono int16 and returns sz, or returns 0
// when that much is not there yet. Called from the Bluetooth task. Without a
// source the host receives silence.
using MicSource = uint32_t (*)(uint8_t* buf, uint32_t sz);
void setMicSource(MicSource src);

// Attitude for the PC 3D viewer, on the same HID link as the mouse: a
// game-pad collection (report 2) that browsers read with the Gamepad API, no
// picker or permission needed. Axes X, Y, Z, Rx = w, x, y, z (Q15); buttons
// 1-8 = flags (bit0 gyro bias learned, bit1 settled, bit2 UI flipped).
bool sendOrient(const int16_t q[4], uint8_t flags);
uint32_t orientSent();

}  // namespace blehid
