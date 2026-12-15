#pragma once
#include <Arduino.h>

// Battery monitoring and display / power idle management.
namespace power {

enum class Screen : uint8_t { On, Dim, Off };

void begin();
// Returns true when the input that woke the screen must be swallowed.
bool onActivity();
void tick(uint32_t nowMs);
void applyBrightness();

int batteryMv();          // filtered, 0 until first sample
int batteryPercent();     // 0..100 from a LiPo discharge curve
bool externalPowerGuess();// heuristic only (no VBUS sense on PLUS2)
bool lowBattery();
Screen screen();

// History for the battery graph (oldest first)
size_t historyCount();
int historyAt(size_t i);   // mV

[[noreturn]] void shutdown(const char* why);

}  // namespace power
