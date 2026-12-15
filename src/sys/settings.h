#pragma once
#include <Arduino.h>

// Persistent settings stored in NVS as one versioned, CRC-checked blob.
// Every field is range-checked on load, so a corrupt or old blob can never
// put the device into an unusable state.
struct Settings {
  uint8_t brightness;   // index into kBrightnessLevels
  uint8_t dimAfter;     // index into kDimOptions
  uint8_t offAfter;     // index into kScreenOffOptions
  uint8_t autoPowerOff; // index into kAutoPowerOffOptions
  uint8_t flip;         // 0 = normal, 1 = rotated 180 degrees
  uint8_t beep;         // 0 = off, 1 = on
  // --- v2 ---
  uint8_t ble;          // 0 = off, 1 = on (Bluetooth mouse)
  uint8_t mouseSpeed;   // index into kMouseSpeeds
  uint8_t tilt;         // 0 = off, 1 = tilt the body to move when no HAT
};

namespace settings {

// Option tables (shared with the UI so labels and values stay in sync)
constexpr uint8_t kBrightnessLevels[] = {24, 56, 96, 160, 255};
constexpr uint16_t kDimOptions[]        = {0, 10, 30, 60};      // s, 0 = never
constexpr uint16_t kScreenOffOptions[]  = {0, 30, 60, 120};     // s, 0 = never
constexpr uint16_t kAutoPowerOffOptions[] = {0, 5, 10, 30};     // min, 0 = never
constexpr uint16_t kMouseSpeeds[] = {300, 500, 800, 1200, 1800}; // px/s at full deflection

void begin(bool useDefaults);   // useDefaults: safe mode skips NVS
Settings& get();
void markDirty();
bool saveIfDirty();             // returns true when written
void resetToDefaults();         // also saves
void print(Print& out);
bool setByName(const char* name, int value);  // console helper

uint8_t brightnessValue();
uint32_t dimAfterMs();
uint32_t screenOffMs();
uint32_t autoPowerOffMs();
uint16_t mouseSpeedPxPerS();

}  // namespace settings
