#pragma once
#include <Arduino.h>

// External I2C buses. HAT (G0/G26) and Grove (G32/G33) share one hardware
// port (M5.Ex_I2C, I2C_NUM_0), switched on demand. The internal bus
// (IMU 0x68 / RTC 0x51, G21/G22) is M5.In_I2C and is only scanned.
enum class Bus : uint8_t { Internal, Hat, Grove };

namespace extbus {

bool select(Bus b);   // Internal is always available; Hat/Grove re-pin Ex_I2C
Bus current();
// While locked, the HAT pins belong to the microphone (its clock is G0): the
// HAT bus cannot be selected, and is set up from scratch afterwards.
void lockHat(bool on);
bool hatLocked();
// Before a reset from outside (flashing): let go of the HAT bus for good, so a
// reset can never cut the Mini JoyC off mid-byte. A HAT cut off mid-byte holds
// SDA = G0 low, and the chip then starts in its download mode instead of the
// firmware. Only a reset undoes this.
void parkHat();
// Fills found[] with up to maxFound addresses, returns the count.
int scan(Bus b, uint8_t* found, int maxFound);
bool probe(Bus b, uint8_t addr);
bool readReg(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, uint32_t freq = 100000);
bool writeReg(uint8_t addr, uint8_t reg, const uint8_t* buf, size_t len, uint32_t freq = 100000);
// Register read as write(reg)+STOP, then a separate read (some HAT MCUs
// do not answer a repeated start).
bool readRegStop(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, uint32_t freq = 100000);
const char* name(Bus b);

}  // namespace extbus
