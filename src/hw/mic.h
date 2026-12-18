#pragma once
#include <Arduino.h>

// Built-in PDM microphone (SPM1423: clock G0, data G34), 16 kHz mono.
// G0 is also the HAT bus' SDA, so start() takes the HAT bus away and stop()
// gives it back: the stick cannot be read while the microphone runs. The
// buzzer shares the I2S unit and is silenced meanwhile.
namespace mic {

bool start();
void stop();       // waits until the pins are free again (a few ms)
bool running();
void feed(bool on);  // false: run warm, keep nothing (before the host listens)
// Exactly sz bytes of int16 samples, or 0 when there is not that much yet.
// For one consumer, on any task.
uint32_t read(uint8_t* buf, uint32_t sz);
uint16_t level();  // loudness of the last 50 ms, 0..32767
uint32_t dropped();  // bytes lost because the consumer was late

}  // namespace mic
