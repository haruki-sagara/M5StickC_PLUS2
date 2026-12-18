#include "mic.h"
#include <M5Unified.h>
#include <driver/i2s.h>
#include <freertos/stream_buffer.h>
#include "../config.h"
#include "../sys/diag.h"
#include "extbus.h"

namespace mic {
namespace {

constexpr int RATE = 16000;
constexpr int CHUNK = 120;                  // samples per read: 7.5 ms, one Bluetooth packet
constexpr size_t BUFFER = CHUNK * 2 * 16;   // 120 ms; more would only add delay
constexpr int SETTLE_CHUNKS = 40;           // 300 ms: the microphone's start-up step
constexpr float GAIN = 8.0f;                // raw ambient noise is about +/-60
constexpr float DC_FOLLOW = 0.002f;

StreamBufferHandle_t s_buf = nullptr;
TaskHandle_t s_task = nullptr;
volatile bool s_run = false, s_alive = false, s_feed = false, s_failed = false;
volatile uint16_t s_level = 0;
volatile uint32_t s_dropped = 0;

bool openI2s() {
  i2s_config_t c = {};
  c.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
  c.sample_rate = RATE;
  c.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  c.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;  // measured: the right slot is empty
  c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  c.dma_buf_count = 6;
  c.dma_buf_len = CHUNK;
  if (i2s_driver_install(I2S_NUM_0, &c, 0, nullptr) != ESP_OK) return false;
  i2s_pin_config_t p = {};
  p.mck_io_num = p.bck_io_num = p.data_out_num = I2S_PIN_NO_CHANGE;
  p.ws_io_num = pins::HAT_SDA;  // PDM clock
  p.data_in_num = pins::MIC_DATA;
  if (i2s_set_pin(I2S_NUM_0, &p) == ESP_OK) return true;
  i2s_driver_uninstall(I2S_NUM_0);
  return false;
}

void task(void*) {
  static int16_t b[CHUNK];
  float dc = 0, sum = 0;
  int settle = SETTLE_CHUNKS, n = 0;
  const bool open = openI2s();
  s_failed = !open;
  while (open && s_run) {
    size_t got = 0;
    i2s_read(I2S_NUM_0, b, sizeof(b), &got, pdMS_TO_TICKS(50));
    const int cnt = got / 2;
    if (!cnt) continue;
    if (settle) { settle--; dc = b[cnt - 1]; continue; }
    for (int i = 0; i < cnt; ++i) {
      dc += (b[i] - dc) * DC_FOLLOW;
      const float v = constrain((b[i] - dc) * GAIN, -32768.0f, 32767.0f);
      b[i] = (int16_t)v;
      sum += v * v;
      if (++n == RATE / 20) { s_level = (uint16_t)sqrtf(sum / n); sum = 0; n = 0; }
    }
    if (s_feed && xStreamBufferSend(s_buf, b, got, 0) < got) s_dropped += got;
  }
  if (open) i2s_driver_uninstall(I2S_NUM_0);
  s_alive = false;
  vTaskDelete(nullptr);
}

}  // namespace

bool start() {
  if (s_alive) return true;
  if (!s_buf) s_buf = xStreamBufferCreate(BUFFER, 1);
  if (!s_buf) return false;
  M5.Speaker.end();  // starts again by itself with the next tone
  extbus::lockHat(true);
  xStreamBufferReset(s_buf);
  s_level = 0;
  s_dropped = 0;
  s_feed = false;
  s_failed = false;
  s_run = s_alive = true;
  if (xTaskCreatePinnedToCore(task, "mic", 4096, nullptr, 10, &s_task, 1) != pdPASS) {
    s_run = s_alive = false;
    extbus::lockHat(false);
    return false;
  }
  return true;
}

void stop() {
  if (!s_run && !s_alive) return;
  s_feed = false;
  s_run = false;
  for (int i = 0; i < 100 && s_alive; ++i) delay(2);
  if (s_failed) diag::logf("mic: could not open");
  if (s_alive) { diag::logf("mic: still busy, HAT stays locked"); return; }
  extbus::lockHat(false);
}

bool running() { return s_alive; }
void feed(bool on) { s_feed = on; }

uint32_t read(uint8_t* buf, uint32_t sz) {
  if (!s_buf || xStreamBufferBytesAvailable(s_buf) < sz) return 0;
  return xStreamBufferReceive(s_buf, buf, sz, 0) == sz ? sz : 0;
}

uint16_t level() { return s_level; }
uint32_t dropped() { return s_dropped; }

}  // namespace mic
