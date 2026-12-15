#pragma once
#include <Arduino.h>

// One event per physical action. Short = released before LONG_PRESS_MS,
// Long = fired once when the hold threshold is reached (no event on release).
enum class Key : uint8_t {
  None,
  A, B, C,            // short presses (C = power-side button, G35)
  ALong, BLong, CLong,
};

namespace input {

void begin();
void poll();                // call after M5.update()
Key next();                 // pops one event, Key::None when empty
void inject(Key k);         // console / test hook
bool anyHeld();             // any button currently down
uint32_t lastActivityMs();
// Non-key use (e.g. pointer movement). Keeps the device from auto powering
// off, but does not wake or hold the screen on.
void noteUse();
uint32_t lastUseMs();
// Counts as a key press for dimming / screen off (no event, no wake).
// For screens that are watched while the body moves (the 3D view).
void noteActivity();
const char* name(Key k);
Key parse(const char* s);   // "a","b","c","A","B","C" (upper = long)

}  // namespace input
