#include "diag.h"
#include <esp_system.h>
#include <stdarg.h>
#include "../config.h"

namespace diag {
namespace {

// Survives software resets / panics / watchdog resets, but not power cycles.
struct RtcState {
  uint32_t magic;
  uint32_t bootCount;
  uint8_t crashStreak;
};
RTC_NOINIT_ATTR RtcState s_rtc;
constexpr uint32_t RTC_MAGIC = 0x5B1C0DE2;

esp_reset_reason_t s_reason = ESP_RST_UNKNOWN;
bool s_safe = false;
bool s_streakCleared = false;

uint32_t s_loopMax = 0;
uint64_t s_loopSum = 0;
uint32_t s_loopN = 0;

constexpr size_t LOG_LINES = 24;
constexpr size_t LOG_WIDTH = 72;
char s_log[LOG_LINES][LOG_WIDTH];
size_t s_logHead = 0;   // next slot
size_t s_logCount = 0;

bool isAbnormal(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
    case ESP_RST_BROWNOUT:
      return true;
    default:
      return false;
  }
}

}  // namespace

void begin() {
  s_reason = esp_reset_reason();
  if (s_rtc.magic != RTC_MAGIC || s_reason == ESP_RST_POWERON) {
    s_rtc.magic = RTC_MAGIC;
    s_rtc.bootCount = 0;
    s_rtc.crashStreak = 0;
  }
  s_rtc.bootCount++;
  if (isAbnormal(s_reason)) {
    if (s_rtc.crashStreak < 255) s_rtc.crashStreak++;
  } else {
    s_rtc.crashStreak = 0;
  }
  s_safe = s_rtc.crashStreak >= SAFE_MODE_CRASHES;
  logf("boot #%lu reset=%s streak=%u%s", (unsigned long)s_rtc.bootCount,
       resetReasonText(), s_rtc.crashStreak, s_safe ? " SAFE MODE" : "");
}

void tick(uint32_t nowMs) {
  if (!s_streakCleared && nowMs >= timing::STABLE_UPTIME_MS) {
    s_streakCleared = true;
    if (s_rtc.crashStreak) {
      logf("stable for %lus, crash streak cleared",
           (unsigned long)(timing::STABLE_UPTIME_MS / 1000));
    }
    s_rtc.crashStreak = 0;
  }
}

bool safeMode() { return s_safe; }
uint32_t bootCount() { return s_rtc.bootCount; }
uint8_t crashStreak() { return s_rtc.crashStreak; }
bool lastResetAbnormal() { return isAbnormal(s_reason); }

const char* resetReasonText() {
  switch (s_reason) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

void noteLoopTime(uint32_t us) {
  if (us > s_loopMax) s_loopMax = us;
  s_loopSum += us;
  s_loopN++;
}
uint32_t loopMaxUs() { return s_loopMax; }
uint32_t loopAvgUs() { return s_loopN ? (uint32_t)(s_loopSum / s_loopN) : 0; }
void resetLoopStats() {
  s_loopMax = 0;
  s_loopSum = 0;
  s_loopN = 0;
}
void noteStage(const char* stage, uint32_t us, uint32_t limitMs) {
  if (us >= limitMs * 1000) logf("slow: %s %lu ms", stage, (unsigned long)(us / 1000));
}

void logf(const char* fmt, ...) {
  char* line = s_log[s_logHead];
  int n = snprintf(line, LOG_WIDTH, "[%7lu] ", (unsigned long)millis());
  if (n < 0) n = 0;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line + n, LOG_WIDTH - n, fmt, ap);
  va_end(ap);
  s_logHead = (s_logHead + 1) % LOG_LINES;
  if (s_logCount < LOG_LINES) s_logCount++;
  Serial.println(line);
}

void dumpLog(Print& out) {
  size_t start = (s_logHead + LOG_LINES - s_logCount) % LOG_LINES;
  for (size_t i = 0; i < s_logCount; ++i) {
    out.println(s_log[(start + i) % LOG_LINES]);
  }
}

}  // namespace diag
