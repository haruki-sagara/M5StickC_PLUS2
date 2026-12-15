#include "input.h"
#include <M5Unified.h>
#include "../config.h"

namespace input {
namespace {

constexpr uint8_t QSIZE = 8;
Key s_q[QSIZE];
uint8_t s_head = 0, s_tail = 0;
uint32_t s_lastActivity = 0;
uint32_t s_lastUse = 0;
bool s_longFired[3] = {false, false, false};

void push(Key k) {
  uint8_t n = (s_head + 1) % QSIZE;
  if (n == s_tail) return;  // full: drop newest rather than block
  s_q[s_head] = k;
  s_head = n;
  s_lastActivity = millis();
}

void handle(m5::Button_Class& b, uint8_t idx, Key shortKey, Key longKey) {
  if (b.wasPressed()) {
    s_longFired[idx] = false;
    s_lastActivity = millis();
  }
  if (b.isPressed() && !s_longFired[idx] && b.pressedFor(timing::LONG_PRESS_MS)) {
    s_longFired[idx] = true;
    push(longKey);
  }
  if (b.wasReleased()) {
    if (!s_longFired[idx]) push(shortKey);
    s_longFired[idx] = false;
  }
}

}  // namespace

void begin() { s_lastActivity = s_lastUse = millis(); }

void poll() {
  handle(M5.BtnA, 0, Key::A, Key::ALong);
  handle(M5.BtnB, 1, Key::B, Key::BLong);
  handle(M5.BtnPWR, 2, Key::C, Key::CLong);
}

Key next() {
  if (s_head == s_tail) return Key::None;
  Key k = s_q[s_tail];
  s_tail = (s_tail + 1) % QSIZE;
  return k;
}

void inject(Key k) {
  if (k != Key::None) push(k);
}

bool anyHeld() {
  return M5.BtnA.isPressed() || M5.BtnB.isPressed() || M5.BtnPWR.isPressed();
}

uint32_t lastActivityMs() { return s_lastActivity; }
void noteUse() { s_lastUse = millis(); }
uint32_t lastUseMs() { return s_lastUse; }
void noteActivity() { s_lastActivity = millis(); }

const char* name(Key k) {
  switch (k) {
    case Key::A: return "A";
    case Key::B: return "B";
    case Key::C: return "C";
    case Key::ALong: return "A-long";
    case Key::BLong: return "B-long";
    case Key::CLong: return "C-long";
    default: return "-";
  }
}

Key parse(const char* s) {
  if (!s || !s[0] || s[1]) return Key::None;
  switch (s[0]) {
    case 'a': return Key::A;
    case 'b': return Key::B;
    case 'c': return Key::C;
    case 'A': return Key::ALong;
    case 'B': return Key::BLong;
    case 'C': return Key::CLong;
    default: return Key::None;
  }
}

}  // namespace input
