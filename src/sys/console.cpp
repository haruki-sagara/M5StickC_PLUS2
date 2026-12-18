#include "console.h"
#include <M5Unified.h>
#include <esp_task_wdt.h>
#include "../app.h"
#include "../config.h"
#include "../hw/blehid.h"
#include "../hw/extbus.h"
#include "../hw/joystick.h"
#include "../motion.h"
#include "../mouse.h"
#include "../ui/ui.h"
#include "../voice.h"
#include "../hw/mic.h"
#include "diag.h"
#include "input.h"
#include "power.h"
#include "settings.h"

namespace console {
namespace {

char s_line[96];
size_t s_len = 0;
bool s_overflow = false;

void cmdHelp() {
  Serial.println(
      "commands:\n"
      "  info                 firmware / memory / reset info\n"
      "  bat                  battery voltage and percent\n"
      "  imu                  latest IMU sample + gyro bias\n"
      "  orient [on|off|zero] attitude; on = stream \"Q w x y z\" lines (PC 3D viewer)\n"
      "  rtc                  read RTC\n"
      "  time YYYY-MM-DD HH:MM:SS   set RTC\n"
      "  i2c [int|hat|grove]  scan a bus (default: all)\n"
      "  hat [park]           detect joystick HAT and read once; park = leave its bus until reset (before flashing)\n"
      "  i2cr <addr> <reg> <n> [s]  read n bytes from the HAT bus (hex; s = stop between)\n"
      "  ble [on|off|forget]  Bluetooth status / switch / delete pairings\n"
      "  mouse [press a|b|ab|none]  engine status / test (button hold)\n"
      "  hid <btn> <dx> <dy> [wheel] [pan]   send one raw mouse report (test)\n"
      "  voice [start|stop]   dictation status / start / end\n"
      "  key a|b|c|A|B|C      inject a button (upper case = long press)\n"
      "  screen               current screen name\n"
      "  shot                 dump the frame buffer (see tools/screenshot.py)\n"
      "  cfg                  print settings\n"
      "  set <name> <value>   brightness|dim|off|apo|flip|beep|ble|speed|sspeed|gix|giy|six|siy|gup|sup|mtilt\n"
      "  save                 write settings to NVS\n"
      "  log                  recent log lines\n"
      "  stat                 reset loop timing statistics\n"
      "  reboot               software restart\n"
      "  test panic|hang      fault injection (checks crash streak / watchdog)\n"
      "  off                  power off (deep sleep when on USB)");
}

void cmdInfo() {
  Serial.printf("%s %s  built %s %s\n", FW_NAME, FW_VERSION, __DATE__, __TIME__);
  Serial.printf("chip rev %d  cpu %lu MHz  flash %lu KB  sdk %s\n", ESP.getChipRevision(),
                (unsigned long)getCpuFrequencyMhz(), (unsigned long)(ESP.getFlashChipSize() / 1024),
                ESP.getSdkVersion());
  Serial.printf("heap free %lu  min %lu  largest %lu  psram free %lu / %lu\n",
                (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
                (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)ESP.getFreePsram(),
                (unsigned long)ESP.getPsramSize());
  Serial.printf("uptime %lu s  reset %s  boot #%lu  crash streak %u  safe %d\n",
                (unsigned long)(millis() / 1000), diag::resetReasonText(),
                (unsigned long)diag::bootCount(), diag::crashStreak(), diag::safeMode());
  Serial.printf("loop avg %lu us  max %lu us  board %d  screen %d  idle %lu ms\n",
                (unsigned long)diag::loopAvgUs(), (unsigned long)diag::loopMaxUs(),
                (int)M5.getBoard(), (int)power::screen(),
                (unsigned long)(millis() - input::lastActivityMs()));
}

void cmdBat() {
  Serial.printf("battery %d mV  %d%%  low=%d  ext(guess)=%d  raw=%d mV\n", power::batteryMv(),
                power::batteryPercent(), power::lowBattery(), power::externalPowerGuess(),
                (int)M5.Power.getBatteryVoltage());
}

void cmdImu() {
  if (!M5.Imu.isEnabled()) { Serial.println("imu: not found"); return; }
  // Values come from the motion service (the only IMU reader); gyro is bias-corrected.
  float ax, ay, az, gx, gy, gz, bx, by, bz, t = 0;
  motion::accel(ax, ay, az);
  motion::gyro(gx, gy, gz);
  motion::bias(bx, by, bz);
  M5.Imu.getTemp(&t);
  Serial.printf("accel %+.3f %+.3f %+.3f g  gyro %+.1f %+.1f %+.1f dps  temp %.1f C\n", ax, ay,
                az, gx, gy, gz, t);
  Serial.printf("gyro bias %+.2f %+.2f %+.2f dps  learned %d  updates %lu\n", bx, by, bz,
                motion::biasLearned(), (unsigned long)motion::biasUpdates());
}

void cmdOrient(const char* arg) {
  if (!motion::available()) { Serial.println("orient: imu not found"); return; }
  if (arg && !strcmp(arg, "on")) motion::setStream(true);
  else if (arg && !strcmp(arg, "off")) motion::setStream(false);
  else if (arg && !strcmp(arg, "zero")) motion::zero();
  else if (arg && arg[0]) { Serial.println("usage: orient [on|off|zero]"); return; }
  float yaw, pitch, roll;
  motion::euler(yaw, pitch, roll);
  motion::Quat q = motion::pose();
  Serial.printf("orient fusing %d  stream %d  ble %d (sent %lu)  q %+.4f %+.4f %+.4f %+.4f  yaw %+.1f pitch %+.1f roll %+.1f deg\n",
                motion::fusing(), motion::streaming(), motion::sendingBle(),
                (unsigned long)blehid::orientSent(), q.w, q.x, q.y, q.z, yaw, pitch, roll);
}

void cmdRtc() {
  m5::rtc_datetime_t dt;
  if (!M5.Rtc.isEnabled() || !M5.Rtc.getDateTime(&dt)) { Serial.println("rtc: read failed"); return; }
  Serial.printf("rtc %04d-%02d-%02d %02d:%02d:%02d wd=%d\n", dt.date.year, dt.date.month,
                dt.date.date, dt.time.hours, dt.time.minutes, dt.time.seconds, dt.date.weekDay);
}

void cmdTime(const char* arg) {
  int Y, M, D, h, m, s;
  if (!arg || sscanf(arg, "%d-%d-%d %d:%d:%d", &Y, &M, &D, &h, &m, &s) != 6 || Y < 2000 ||
      Y > 2099 || M < 1 || M > 12 || D < 1 || D > 31 || h > 23 || m > 59 || s > 59 || h < 0 ||
      m < 0 || s < 0) {
    Serial.println("usage: time YYYY-MM-DD HH:MM:SS");
    return;
  }
  m5::rtc_datetime_t dt;
  dt.date.year = Y; dt.date.month = M; dt.date.date = D; dt.date.weekDay = -1;
  dt.time.hours = h; dt.time.minutes = m; dt.time.seconds = s;
  M5.Rtc.setDateTime(dt);
  diag::logf("rtc set by console");
  cmdRtc();
  app::invalidate();
}

void scanOne(Bus b) {
  uint8_t found[16];
  int n = extbus::scan(b, found, 16);
  Serial.printf("%-18s:", extbus::name(b));
  if (n < 0) Serial.print(" bus error");
  else if (n == 0) Serial.print(" none");
  for (int i = 0; i < n; ++i) Serial.printf(" 0x%02X", found[i]);
  Serial.println();
}

void cmdI2c(const char* arg) {
  if (!arg || !*arg) { scanOne(Bus::Internal); scanOne(Bus::Hat); scanOne(Bus::Grove); return; }
  if (!strcmp(arg, "int")) scanOne(Bus::Internal);
  else if (!strcmp(arg, "hat")) scanOne(Bus::Hat);
  else if (!strcmp(arg, "grove")) scanOne(Bus::Grove);
  else Serial.println("usage: i2c [int|hat|grove]");
}

void cmdI2cRead(const char* arg) {
  unsigned a = 0, r = 0, n = 0; char mode[4] = "";
  if (!arg || sscanf(arg, "%x %x %u %3s", &a, &r, &n, mode) < 3 || n == 0 || n > 16) {
    Serial.println("usage: i2cr <addr> <reg> <n 1..16> [s]");
    return;
  }
  uint8_t buf[16] = {0};
  if (!extbus::select(Bus::Hat)) { Serial.println("bus error"); return; }
  bool ok = mode[0] == 's' ? extbus::readRegStop(a, r, buf, n) : extbus::readReg(a, r, buf, n);
  Serial.printf("%s:", ok ? "ok" : "fail");
  for (unsigned i = 0; i < n; ++i) Serial.printf(" %02X", buf[i]);
  Serial.println();
}

void cmdHat(const char* arg) {
  if (arg && !strcmp(arg, "park")) {
    // Runs between loop stages, so no HAT transfer is in progress here.
    extbus::parkHat();
    Serial.println("hat: parked until reset");
    return;
  }
  joystick::Type t = joystick::detect();
  Serial.printf("hat: %s\n", joystick::typeName(t));
  joystick::State s;
  if (joystick::read(s)) {
    Serial.printf("x %+.2f y %+.2f raw %d %d pressed %d\n", s.x, s.y, s.rawX, s.rawY, s.pressed);
  }
}

void cmdBle(const char* arg) {
  if (arg && *arg) {
    if (diag::safeMode()) { Serial.println("ble: disabled in safe mode"); return; }
    if (!strcmp(arg, "on") || !strcmp(arg, "off")) {
      bool on = !strcmp(arg, "on");
      settings::get().ble = on;
      settings::markDirty();
      if (on) blehid::begin(BT_NAME);
      else blehid::setEnabled(false);
    } else if (!strcmp(arg, "forget")) {
      blehid::forgetAll();
    } else {
      Serial.println("usage: ble [on|off|forget]");
      return;
    }
    app::invalidate();
  }
  Serial.printf("ble %s  peer %s  mic link %d  bonds %d  sent %lu  failed %lu\n",
                blehid::stateName(blehid::state()), blehid::peerAddress()[0] ? blehid::peerAddress() : "-",
                blehid::micLink(), blehid::bondCount(),
                (unsigned long)blehid::sentReports(), (unsigned long)blehid::failedReports());
}

void cmdVoice(const char* arg) {
  if (arg && !strcmp(arg, "start")) voice::start();
  else if (arg && !strcmp(arg, "stop")) voice::stop();
  static const char* kState[] = {"idle", "opening", "listening", "closing"};
  const char* n = voice::takeNotice();
  Serial.printf("voice %s  audio %d  mic %d  level %u  dropped %lu  notice %s\n", kState[(int)voice::state()],
                blehid::audioOpen(), mic::running(), mic::level(), (unsigned long)mic::dropped(), n ? n : "-");
}

void cmdMouse(const char* arg) {
  if (arg && !strncmp(arg, "press", 5)) {
    const char* w = arg + 5;
    while (*w == ' ') ++w;
    mouse::testHold(strchr(w, 'a') != nullptr, strchr(w, 'b') != nullptr);
    Serial.printf("mouse: test hold a=%d b=%d\n", strchr(w, 'a') != nullptr, strchr(w, 'b') != nullptr);
  }
  Serial.printf("mouse active %d  source %s  v %+.2f %+.2f  buttons %u  scroll %d  speed %u px/s  chords %lu  hanging %d\n",
                mouse::active(), mouse::active() ? (mouse::source() == mouse::Source::Joystick ? "hat" : mouse::source() == mouse::Source::Tilt ? "tilt" : mouse::source() == mouse::Source::Both ? "both" : "none") : "-",
                mouse::vx(), mouse::vy(), mouse::buttons(), mouse::scrolling(),
                settings::mouseSpeedPxPerS(mouse::mode() == mouse::Mode::Stick),
                (unsigned long)mouse::chordCount(), mouse::hanging());
}

// Test hook: one raw report. Callers must send a release ("hid 0 0 0") after
// any press. Values are range checked to the report's int8 fields.
void cmdHid(char* arg) {
  int v[5] = {0, 0, 0, 0, 0};
  int n = 0;
  for (char* t = arg ? strtok(arg, " ") : nullptr; t && n < 5; t = strtok(nullptr, " ")) v[n++] = atoi(t);
  bool ok = n >= 3 && v[0] >= 0 && v[0] <= 0x1F;
  for (int i = 1; i < 5; ++i) ok = ok && v[i] >= -127 && v[i] <= 127;
  if (!ok) { Serial.println("usage: hid <buttons 0-31> <dx> <dy> [wheel] [pan]  (-127..127)"); return; }
  bool sent = blehid::sendMouse((uint8_t)v[0], v[1], v[2], v[3], v[4]);
  Serial.printf("hid %s\n", sent ? "sent" : "not sent (not ready)");
}

void cmdShot() {
  auto& c = ui::c();
  const uint8_t* buf = static_cast<const uint8_t*>(c.getBuffer());
  if (!buf) { Serial.println("shot: no buffer"); return; }
  const size_t total = (size_t)c.width() * c.height() * 2;
  Serial.printf("\n#SHOT %d %d RGB565BE %u\n", c.width(), c.height(), (unsigned)total);
  for (size_t off = 0; off < total; off += 1024) {
    size_t n = total - off < 1024 ? total - off : 1024;
    Serial.write(buf + off, n);
    esp_task_wdt_reset();
  }
  Serial.print("\n#END\n");
}

void execute(char* line) {
  char* cmd = strtok(line, " ");
  if (!cmd) return;
  char* rest = strtok(nullptr, "");
  while (rest && *rest == ' ') ++rest;

  if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) cmdHelp();
  else if (!strcmp(cmd, "info")) cmdInfo();
  else if (!strcmp(cmd, "bat")) cmdBat();
  else if (!strcmp(cmd, "imu")) cmdImu();
  else if (!strcmp(cmd, "orient")) cmdOrient(rest);
  else if (!strcmp(cmd, "rtc")) cmdRtc();
  else if (!strcmp(cmd, "time")) cmdTime(rest);
  else if (!strcmp(cmd, "i2c")) cmdI2c(rest);
  else if (!strcmp(cmd, "i2cr")) cmdI2cRead(rest);
  else if (!strcmp(cmd, "hat")) cmdHat(rest);
  else if (!strcmp(cmd, "ble")) cmdBle(rest);
  else if (!strcmp(cmd, "mouse")) cmdMouse(rest);
  else if (!strcmp(cmd, "hid")) cmdHid(rest);
  else if (!strcmp(cmd, "voice")) cmdVoice(rest);
  else if (!strcmp(cmd, "key")) {
    Key k = input::parse(rest);
    if (k == Key::None) Serial.println("usage: key a|b|c|A|B|C");
    else { input::inject(k); Serial.printf("key %s\n", input::name(k)); }
  }
  else if (!strcmp(cmd, "screen")) Serial.printf("screen %s\n", app::currentName());
  else if (!strcmp(cmd, "shot")) cmdShot();
  else if (!strcmp(cmd, "cfg")) settings::print(Serial);
  else if (!strcmp(cmd, "set")) {
    char* name = rest ? strtok(rest, " ") : nullptr;
    char* val = name ? strtok(nullptr, " ") : nullptr;
    if (!name || !val || !settings::setByName(name, atoi(val))) {
      Serial.println("usage: set <brightness|dim|off|apo|flip|beep|ble|speed|sspeed|gix|giy|six|siy|gup|sup|mtilt> <index>  (range checked)");
    } else {
      ui::applyRotation(settings::get().flip);
      power::applyBrightness();
      app::invalidate();
      settings::print(Serial);
    }
  }
  else if (!strcmp(cmd, "save")) Serial.println(settings::saveIfDirty() ? "saved" : "nothing to save");
  else if (!strcmp(cmd, "log")) diag::dumpLog(Serial);
  else if (!strcmp(cmd, "stat")) { diag::resetLoopStats(); Serial.println("loop stats reset"); }
  else if (!strcmp(cmd, "reboot")) { settings::saveIfDirty(); Serial.flush(); ESP.restart(); }
  else if (!strcmp(cmd, "off")) power::shutdown("console");
  else if (!strcmp(cmd, "test") && rest && !strcmp(rest, "panic")) {
    Serial.println("test: abort()");
    Serial.flush();
    abort();
  }
  else if (!strcmp(cmd, "test") && rest && !strcmp(rest, "hang")) {
    Serial.println("test: hanging the loop task; watchdog should reset");
    Serial.flush();
    for (;;) {}
  }
  else Serial.printf("unknown command: %s (try help)\n", cmd);
}

}  // namespace

void begin() { s_len = 0; }

void poll() {
  // Bounded work per tick so a flood of input cannot starve the loop.
  for (int budget = 128; budget > 0 && Serial.available(); --budget) {
    int ch = Serial.read();
    if (ch < 0) break;
    if (ch == '\r' || ch == '\n') {
      if (s_overflow) {
        Serial.println("line too long, ignored");
      } else if (s_len) {
        s_line[s_len] = 0;
        execute(s_line);
      }
      s_len = 0;
      s_overflow = false;
    } else if (s_len < sizeof(s_line) - 1) {
      s_line[s_len++] = (char)ch;
    } else {
      s_overflow = true;
    }
  }
}

}  // namespace console
