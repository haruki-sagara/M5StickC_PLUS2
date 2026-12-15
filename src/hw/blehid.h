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
bool forgetAll();              // deletes bonds; drops the current link
const char* peerAddress();     // "" when not connected
uint32_t connIntervalUs();     // 0 when not connected
uint32_t sentReports();
uint32_t failedReports();

}  // namespace blehid
