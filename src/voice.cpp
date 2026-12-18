#include "voice.h"
#include "hw/blehid.h"
#include "hw/mic.h"
#include "sys/diag.h"
#include "sys/input.h"

namespace voice {
namespace {

constexpr uint8_t MOD_WIN = 0x08, KEY_H = 0x0B;  // HID usage codes
constexpr uint32_t KEY_HOLD_MS = 40;
constexpr uint32_t OPEN_TIMEOUT_MS = 6000;   // measured: Windows opens the microphone after about 1.6 s
constexpr uint32_t CLOSE_TIMEOUT_MS = 2500;  // measured: closes within 0.2 s
constexpr uint32_t CLOSED_FOR_MS = 400;      // Windows may still open it just after a very quick stop
constexpr uint32_t CPU_VOICE_MHZ = 160, CPU_MHZ = 80;

State s_state = State::Idle;
uint32_t s_since = 0, s_closedSince = 0;
bool s_pressWanted = false, s_keyDown = false;
uint32_t s_keyAt = 0;
const char* s_notice = nullptr;

void enter(State s) {
  s_state = s;
  s_since = millis();
}

void finish(const char* notice) {
  blehid::setMicSource(nullptr);
  if (mic::dropped()) diag::logf("voice: %lu bytes dropped", (unsigned long)mic::dropped());
  mic::stop();
  setCpuFrequencyMhz(CPU_MHZ);
  s_notice = notice;
  enter(State::Idle);
  diag::logf("voice: end%s", notice ? " (with a notice)" : "");
}

// Press and release are separate reports; each is retried until it is taken,
// so the Windows key can never stay down.
void keyTick(uint32_t now) {
  if (!blehid::ready()) { s_pressWanted = s_keyDown = false; return; }
  if (s_pressWanted && !s_keyDown) {
    if (blehid::sendKey(MOD_WIN, KEY_H)) { s_pressWanted = false; s_keyDown = true; s_keyAt = now; }
  } else if (s_keyDown && now - s_keyAt >= KEY_HOLD_MS) {
    if (blehid::sendKey(0, 0)) s_keyDown = false;
  }
}

}  // namespace

void start() {
  if (busy()) return;
  if (!blehid::ready()) { s_notice = "PCにつながっていません"; return; }
  if (!blehid::micLink()) { s_notice = "マイクが未接続です"; return; }
  // Started before Windows asks for it, so the first word is not lost to the
  // microphone's own start-up.
  if (!mic::start()) { s_notice = "マイクを使えません"; return; }
  setCpuFrequencyMhz(CPU_VOICE_MHZ);  // 80 and 160 MHz share the PLL and the bus clock
  blehid::setMicSource(mic::read);
  s_pressWanted = true;
  enter(State::Opening);
  diag::logf("voice: start");
}

void stop() {
  if (s_state != State::Opening && s_state != State::Listening) return;
  mic::feed(false);
  s_pressWanted = true;
  s_closedSince = 0;
  enter(State::Closing);
  diag::logf("voice: stop");
}

void tick(uint32_t now) {
  keyTick(now);
  if (s_state == State::Idle) return;
  input::noteActivity();  // speaking counts as use: keep the screen on
  if (!blehid::ready() || !blehid::micLink()) { finish("接続が切れました"); return; }
  const bool open = blehid::audioOpen();
  const uint32_t in = millis() - s_since;
  switch (s_state) {
    case State::Opening:
      if (open) {
        mic::feed(true);
        diag::logf("voice: listening after %lu ms", (unsigned long)in);
        enter(State::Listening);
      } else if (in >= OPEN_TIMEOUT_MS) {
        finish("音声入力が始まりません");
      }
      break;
    case State::Listening:
      if (!open) finish(nullptr);  // ended on the PC (or by Windows after a silence)
      break;
    case State::Closing:
      if (open) s_closedSince = 0;
      else if (!s_closedSince) s_closedSince = now ? now : 1;
      if ((s_closedSince && now - s_closedSince >= CLOSED_FOR_MS && !s_pressWanted) || in >= CLOSE_TIMEOUT_MS) finish(nullptr);
      break;
    default: break;
  }
}

State state() { return s_state; }
bool busy() { return s_state != State::Idle; }

const char* takeNotice() {
  const char* n = s_notice;
  s_notice = nullptr;
  return n;
}

}  // namespace voice
