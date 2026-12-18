#pragma once
#include <Arduino.h>

// Dictation with the PC: opens Windows voice typing (Win+H) and speaks to it
// through the stick's own microphone, as a Bluetooth headset. The microphone
// runs only between start() and the end of the dictation, never because some
// other program on the PC opened it. While it runs the HAT cannot be read
// (shared pin), so only A / B / C can end it from the stick.
namespace voice {

enum class State : uint8_t {
  Idle,
  Opening,    // Win+H sent, Windows has not opened the microphone yet
  Listening,
  Closing,    // second Win+H sent, Windows has not closed it yet
};

void start();              // nothing when busy; on a missing link only a notice
void stop();               // ends the dictation
void tick(uint32_t nowMs);
State state();
bool busy();
const char* takeNotice();  // a message for the user once, else nullptr

}  // namespace voice
