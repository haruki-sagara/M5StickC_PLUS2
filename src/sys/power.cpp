#include "power.h"
#include <M5Unified.h>
#include <esp_sleep.h>
#include "../config.h"
#include "diag.h"
#include "input.h"
#include "settings.h"

namespace power {
namespace {

constexpr int MEDIAN_N = 5;
int s_raw[MEDIAN_N] = {0};
int s_rawIdx = 0;
bool s_rawFilled = false;
float s_filtered = 0;
uint32_t s_lastSample = 0;

constexpr size_t HIST_N = 180;  // 180 x 10 s = 30 min
int16_t s_hist[HIST_N];
size_t s_histHead = 0, s_histCount = 0;
uint32_t s_lastHist = 0;

Screen s_screen = Screen::On;
uint32_t s_criticalSince = 0;

int median5(const int* v) {
  int t[MEDIAN_N];
  memcpy(t, v, sizeof(t));
  for (int i = 1; i < MEDIAN_N; ++i) {
    int x = t[i], j = i - 1;
    while (j >= 0 && t[j] > x) { t[j + 1] = t[j]; --j; }
    t[j + 1] = x;
  }
  return t[MEDIAN_N / 2];
}

void sample() {
  int mv = M5.Power.getBatteryVoltage();
  if (mv <= 0 || mv > 5000) return;  // reject impossible readings
  if (!s_rawFilled) {
    for (int i = 0; i < MEDIAN_N; ++i) s_raw[i] = mv;
    s_rawFilled = true;
    s_filtered = mv;
    return;
  }
  s_raw[s_rawIdx] = mv;
  s_rawIdx = (s_rawIdx + 1) % MEDIAN_N;
  s_filtered += 0.25f * (median5(s_raw) - s_filtered);
}

void pushHistory() {
  s_hist[s_histHead] = (int16_t)batteryMv();
  s_histHead = (s_histHead + 1) % HIST_N;
  if (s_histCount < HIST_N) s_histCount++;
}

void setScreen(Screen s) {
  if (s == s_screen) return;
  if (s == Screen::Off) {
    M5.Display.setBrightness(0);
    M5.Display.sleep();
  } else {
    if (s_screen == Screen::Off) M5.Display.wakeup();
    M5.Display.setBrightness(s == Screen::Dim ? 8 : settings::brightnessValue());
  }
  s_screen = s;
}

}  // namespace

void begin() {
  sample();
  pushHistory();
  s_lastSample = s_lastHist = millis();
  diag::logf("battery %d mV (%d%%)", batteryMv(), batteryPercent());
}

bool onActivity() {
  bool swallow = (s_screen == Screen::Off);
  setScreen(Screen::On);
  return swallow;
}

void applyBrightness() {
  if (s_screen == Screen::On) M5.Display.setBrightness(settings::brightnessValue());
}

void tick(uint32_t now) {
  if (now - s_lastSample >= timing::BAT_SAMPLE_MS) {
    s_lastSample = now;
    sample();
  }
  if (now - s_lastHist >= timing::BAT_HISTORY_MS) {
    s_lastHist = now;
    pushHistory();
  }

  // Idle handling. Holding a button counts as activity.
  // Signed difference: an event queued after `now` was sampled (e.g. by the
  // console in the same tick) must read as "just now", not as a wrapped
  // ~49-day idle time that would trigger auto power-off.
  int32_t since = (int32_t)(now - input::lastActivityMs());
  uint32_t idle = (input::anyHeld() || since < 0) ? 0 : (uint32_t)since;
  uint32_t dimMs = settings::dimAfterMs();
  uint32_t offMs = settings::screenOffMs();
  Screen want = Screen::On;
  if (offMs && idle >= offMs) want = Screen::Off;
  else if (dimMs && idle >= dimMs) want = Screen::Dim;
  if (want != s_screen && want != Screen::On) setScreen(want);

  // Auto power-off also counts non-key use (pointer movement) as activity.
  int32_t sinceUse = (int32_t)(now - input::lastUseMs());
  uint32_t idleUse = sinceUse < 0 ? 0 : (uint32_t)sinceUse;
  uint32_t idleAll = idle < idleUse ? idle : idleUse;
  bool ext = externalPowerGuess();
  uint32_t apo = settings::autoPowerOffMs();
  if (apo && !ext && idleAll >= apo) shutdown("auto power off (idle)");

  int mv = batteryMv();
  if (!ext && mv > 0 && mv < battery::CRITICAL_MV) {
    if (!s_criticalSince) {
      s_criticalSince = now ? now : 1;
      diag::logf("battery critical: %d mV", mv);
    } else if (now - s_criticalSince >= battery::CRITICAL_GRACE_MS) {
      shutdown("battery critical");
    }
  } else {
    s_criticalSince = 0;
  }
}

int batteryMv() { return (int)(s_filtered + 0.5f); }

int batteryPercent() {
  static const int16_t mv[] = {3300, 3400, 3500, 3600, 3650, 3700, 3750, 3800, 3900, 4000, 4100, 4200};
  static const int8_t pc[] = {0, 1, 4, 10, 18, 28, 40, 50, 65, 79, 90, 100};
  int v = batteryMv();
  if (v <= mv[0]) return 0;
  constexpr int N = sizeof(mv) / sizeof(mv[0]);
  if (v >= mv[N - 1]) return 100;
  for (int i = 1; i < N; ++i) {
    if (v < mv[i]) return pc[i - 1] + (pc[i] - pc[i - 1]) * (v - mv[i - 1]) / (mv[i] - mv[i - 1]);
  }
  return 100;
}

// PLUS2 has no VBUS sense pin, so external power is inferred:
//  - voltage near the charger's CV level, or
//  - voltage rising over the last ~2 minutes (a battery-only device only falls).
bool externalPowerGuess() {
  int mv = batteryMv();
  if (mv >= battery::USB_GUESS_MV) return true;
  constexpr size_t WINDOW = 12;  // 12 x 10 s
  size_t n = s_histCount;
  if (n < 4) return false;
  size_t from = n > WINDOW ? n - WINDOW : 0;
  int lo = 10000;
  for (size_t i = from; i < n; ++i) lo = min(lo, historyAt(i));
  return mv - lo >= battery::CHARGE_RISE_MV;
}
bool lowBattery() { int v = batteryMv(); return v > 0 && v < battery::LOW_MV && !externalPowerGuess(); }
Screen screen() { return s_screen; }

size_t historyCount() { return s_histCount; }
int historyAt(size_t i) {
  size_t start = (s_histHead + HIST_N - s_histCount) % HIST_N;
  return s_hist[(start + i) % HIST_N];
}

void shutdown(const char* why) {
  diag::logf("shutdown: %s", why);
  settings::saveIfDirty();
  Serial.flush();
  // Pulses HOLD (G4) low. On battery this cuts power. On USB power the board
  // stays alive, and M5Unified falls back to deep sleep woken by G35.
  M5.Power.powerOff();
  // Fallback: should not be reached, but never return into a half-off state.
  esp_sleep_enable_ext0_wakeup((gpio_num_t)pins::BTN_PWR, 0);
  esp_deep_sleep_start();
}

}  // namespace power
