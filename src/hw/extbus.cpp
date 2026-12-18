#include "extbus.h"
#include <M5Unified.h>
#include "../config.h"
#include "../sys/diag.h"

namespace extbus {
namespace {
// Ex_I2C pin state we last configured (Internal = not configured yet)
Bus s_ex = Bus::Internal;
bool s_exReady = false;
bool s_hatLocked = false;
bool s_hatParked = false;  // parkHat(): locked until the next reset

m5::I2C_Class& busFor(Bus b) { return b == Bus::Internal ? M5.In_I2C : M5.Ex_I2C; }

// I2C bus recovery: a slave cut off mid-byte (reset of this side, a read
// abandoned on a timeout) keeps SDA low forever and every later transfer
// fails. Clocking SCL until it lets go, then a STOP, frees it.
void recoverBus(int sda, int scl) {
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  pinMode(scl, INPUT_PULLUP);
  delayMicroseconds(20);
  if (digitalRead(scl) == LOW) {
    // A slave holding SCL cannot be freed from this side (measured with the
    // Mini JoyC: only cutting its power helped).
    diag::logf("extbus: SCL(G%d) held low by a device; it needs a power cycle", scl);
    return;
  }
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl, HIGH);
  delayMicroseconds(10);
  int pulses = 0;
  while (digitalRead(sda) == LOW && pulses < 9) {
    digitalWrite(scl, LOW);  delayMicroseconds(10);
    digitalWrite(scl, HIGH); delayMicroseconds(10);
    pulses++;
  }
  bool freed = digitalRead(sda) == HIGH;
  // STOP: SDA low -> high while SCL is high
  pinMode(sda, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda, LOW);  delayMicroseconds(10);
  digitalWrite(scl, HIGH); delayMicroseconds(10);
  digitalWrite(sda, HIGH); delayMicroseconds(10);
  if (pulses) diag::logf("extbus: SDA was held low, %d clocks -> %s", pulses, freed ? "freed" : "still low");
}
}  // namespace

bool select(Bus b) {
  if (b == Bus::Internal) return true;
  if (b == Bus::Hat && s_hatLocked) return false;
  if (s_exReady && s_ex == b) return true;
  if (s_exReady) M5.Ex_I2C.release();
  int sda = b == Bus::Hat ? pins::HAT_SDA : pins::GROVE_SDA;
  int scl = b == Bus::Hat ? pins::HAT_SCL : pins::GROVE_SCL;
  recoverBus(sda, scl);
  s_exReady = M5.Ex_I2C.begin(I2C_NUM_0, sda, scl);
  s_ex = b;
  return s_exReady;
}

Bus current() { return s_ex; }

void lockHat(bool on) {
  if (!on && s_hatParked) return;
  if (on == s_hatLocked) return;
  if (on && s_exReady && s_ex == Bus::Hat) {
    M5.Ex_I2C.release();
    s_exReady = false;
  }
  s_hatLocked = on;
}

bool hatLocked() { return s_hatLocked; }

void parkHat() {
  lockHat(true);
  s_hatParked = true;
}

int scan(Bus b, uint8_t* found, int maxFound) {
  if (!select(b)) return -1;
  bool map[128] = {false};
  busFor(b).scanID(map, 100000);
  int n = 0;
  for (int a = 0x08; a < 0x78 && n < maxFound; ++a) {
    if (map[a]) found[n++] = (uint8_t)a;
  }
  return n;
}

bool probe(Bus b, uint8_t addr) {
  if (!select(b)) return false;
  return busFor(b).scanID(addr, 100000);
}

bool readReg(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, uint32_t freq) {
  if (!s_exReady) return false;
  return M5.Ex_I2C.readRegister(addr, reg, buf, len, freq);
}

bool writeReg(uint8_t addr, uint8_t reg, const uint8_t* buf, size_t len, uint32_t freq) {
  if (!s_exReady) return false;
  return M5.Ex_I2C.writeRegister(addr, reg, buf, len, freq);
}

bool readRegStop(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, uint32_t freq) {
  if (!s_exReady) return false;
  auto& b = M5.Ex_I2C;
  if (!b.start(addr, false, freq)) { b.stop(); return false; }
  bool ok = b.write(reg);
  b.stop();
  if (!ok) return false;
  if (!b.start(addr, true, freq)) { b.stop(); return false; }
  ok = b.read(buf, len, true);
  b.stop();
  return ok;
}

const char* name(Bus b) {
  switch (b) {
    case Bus::Internal: return "internal(G21/G22)";
    case Bus::Hat: return "hat(G0/G26)";
    case Bus::Grove: return "grove(G32/G33)";
  }
  return "?";
}

}  // namespace extbus
