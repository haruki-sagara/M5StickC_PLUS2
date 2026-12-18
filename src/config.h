#pragma once
#include <stdint.h>

// ---- Firmware identity --------------------------------------------------
#define FW_NAME    "StickBase"
#define FW_VERSION "0.7.0"
// Bluetooth name. Not just "StickBase": a PC that still has the BLE mouse of
// 0.6.0 paired lists that one under the old name.
#define BT_NAME    "StickBase Mic"

// ---- M5StickC PLUS2 pin map (official docs, K016-P2) --------------------
namespace pins {
constexpr int HOLD      = 4;   // power hold: HIGH keeps the board powered
constexpr int BAT_ADC   = 38;  // battery voltage (1/2 divider)
constexpr int BTN_A     = 37;
constexpr int BTN_B     = 39;
constexpr int BTN_PWR   = 35;  // "Button C", also the wake button
constexpr int LED_IR    = 19;  // red LED and IR emitter share this pin
constexpr int BUZZER    = 2;
constexpr int HAT_SDA   = 0;   // HAT header (Mini JoyC library default); also the microphone clock
constexpr int MIC_DATA  = 34;
constexpr int HAT_SCL   = 26;
constexpr int GROVE_SDA = 32;  // HY2.0-4P yellow
constexpr int GROVE_SCL = 33;  // HY2.0-4P white
}  // namespace pins

// ---- Timing ---------------------------------------------------------------
namespace timing {
constexpr uint32_t LOOP_PERIOD_MS      = 10;    // input poll / main tick
constexpr uint32_t WDT_TIMEOUT_S       = 8;     // loop task watchdog
constexpr uint32_t BAT_SAMPLE_MS       = 1000;  // battery ADC sample period
constexpr uint32_t BAT_HISTORY_MS      = 10000; // battery history point
constexpr uint32_t STABLE_UPTIME_MS    = 60000; // clears the crash streak
constexpr uint32_t LONG_PRESS_MS       = 600;
}  // namespace timing

// ---- Battery thresholds (mV, filtered) ----------------------------------
namespace battery {
constexpr int LOW_MV          = 3450;  // warning banner
constexpr int CRITICAL_MV     = 3300;  // forced power-off after grace time
constexpr uint32_t CRITICAL_GRACE_MS = 30000;
constexpr int USB_GUESS_MV    = 4230;  // above this we assume external power
constexpr int CHARGE_RISE_MV  = 12;    // rise within ~2 min => charging
}  // namespace battery

// Consecutive abnormal resets before booting into safe mode
constexpr uint8_t SAFE_MODE_CRASHES = 3;
