#pragma once
#include <Arduino.h>

// Boot diagnostics, crash streak tracking, safe mode, and a RAM log ring.
namespace diag {

void begin();                 // call once, as early as possible
void tick(uint32_t nowMs);    // clears the crash streak after stable uptime

bool safeMode();
uint32_t bootCount();         // boots since last power-on (RTC memory)
uint8_t crashStreak();        // consecutive abnormal resets
const char* resetReasonText();
bool lastResetAbnormal();

// Loop timing statistics (microseconds)
void noteLoopTime(uint32_t us);
uint32_t loopMaxUs();
uint32_t loopAvgUs();
void resetLoopStats();
// Logs a stage of the main loop that took longer than `limitMs`.
void noteStage(const char* stage, uint32_t us, uint32_t limitMs = 100);

// RAM log (also mirrored to Serial)
void logf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void dumpLog(Print& out);

}  // namespace diag
