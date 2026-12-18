// StickBase: a minimal, stability-first base firmware for M5StickC PLUS2.
#include <M5Unified.h>
#include <esp_task_wdt.h>
#include "app.h"
#include "config.h"
#include "hw/blehid.h"
#include "hw/joystick.h"
#include "motion.h"
#include "mouse.h"
#include "sys/console.h"
#include "sys/diag.h"
#include "sys/input.h"
#include "sys/power.h"
#include "sys/settings.h"
#include "ui/ui.h"
#include "voice.h"

static void startWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = timing::WDT_TIMEOUT_S * 1000;
  cfg.trigger_panic = true;
  esp_task_wdt_reconfigure(&cfg);
#else
  esp_task_wdt_init(timing::WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(nullptr);  // the loop task
}

void setup() {
  // 1) Latch power before anything else: if HOLD is not driven HIGH quickly,
  //    the board turns itself off again when the power button is released.
  pinMode(pins::HOLD, OUTPUT);
  digitalWrite(pins::HOLD, HIGH);

  Serial.begin(115200);
  diag::begin();

  auto cfg = M5.config();
  cfg.serial_baudrate = 0;     // already started above
  cfg.internal_mic = false;    // G0 is the HAT bus; hw/mic borrows it for dictation
  cfg.internal_spk = true;     // passive buzzer on G2
  cfg.internal_imu = true;
  cfg.internal_rtc = true;
  cfg.led_brightness = 0;
  M5.begin(cfg);

  if (M5.getBoard() != m5::board_t::board_M5StickCPlus2) {
    diag::logf("warning: board detected as %d, expected StickCPlus2", (int)M5.getBoard());
  }

  // Lower clock: less heat and current; ample for UI + I2C (APB stays 80 MHz).
  setCpuFrequencyMhz(80);

  settings::begin(diag::safeMode());
  if (!ui::begin()) diag::logf("ui: canvas allocation failed");
  ui::applyRotation(settings::get().flip);
  M5.Display.setBrightness(settings::brightnessValue());
  M5.Speaker.setVolume(96);

  input::begin();
  motion::begin();
  power::begin();
  joystick::detect();
  console::begin();
  app::begin();
  if (diag::safeMode()) app::toast("セーフモードで起動しました", 4000);
  // Bluetooth stays off in safe mode: a radio-stack fault must not keep the
  // device in a crash loop.
  else if (settings::get().ble) blehid::begin(BT_NAME);

  startWatchdog();
  diag::logf("ready: imu=%d rtc=%d heap=%lu", M5.Imu.isEnabled(), M5.Rtc.isEnabled(),
             (unsigned long)ESP.getFreeHeap());
}

void loop() {
  const uint32_t t0 = micros();
  const uint32_t now = millis();

  // Each stage is timed; one that blocks for long is logged by name, so a
  // stall can be traced before it ever reaches the watchdog.
  uint32_t ts = micros();
  auto stage = [&ts](const char* name) {
    uint32_t t = micros();
    diag::noteStage(name, t - ts);
    ts = t;
  };
  M5.update();         stage("m5.update");
  input::poll();
  console::poll();     stage("console");
  power::tick(now);    stage("power");
  diag::tick(now);
  blehid::setLowLatency(mouse::active() || motion::fusing());
  blehid::tick(now);   stage("bt");
  voice::tick(now);    stage("voice");
  motion::tick(now);   stage("motion");
  mouse::tick(now);    stage("mouse");
  app::tick(now);      stage("app");

  esp_task_wdt_reset();
  const uint32_t spent = micros() - t0;
  diag::noteLoopTime(spent);
  const uint32_t spentMs = spent / 1000;
  // Fixed-rate tick; always yield at least 1 ms to the idle task.
  delay(spentMs < timing::LOOP_PERIOD_MS ? timing::LOOP_PERIOD_MS - spentMs : 1);
}
