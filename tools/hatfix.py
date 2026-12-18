"""Keeps a Mini JoyC HAT from stranding the board in its download mode.

The HAT's SDA is G0, a boot strapping pin. When the board is reset while the
HAT is sending a 0 bit (flashing resets it at any moment), the HAT keeps SDA
low, and the chip starts in "waiting for download" instead of the firmware.
Pulling the HAT off and on fixes it; this does it from the PC instead:

  park(port)     before a reset: the firmware lets go of the HAT bus
  ensure(port)   restart the board; if it is stuck in download mode, clock
                 SCL (G26) from the ROM loader until the HAT lets go of SDA,
                 then restart again. Nothing is written to flash.

Run by hand:  python tools/hatfix.py [COM20]
"""
import glob
import os
import sys
import time

import serial

BAUD = 115200
# ESP32 registers (TRM): GPIO in / out / enable, and the RTC pad of GPIO26.
GPIO_IN = 0x3FF4403C
GPIO_OUT_SET, GPIO_OUT_CLR = 0x3FF44008, 0x3FF4400C
GPIO_EN_SET, GPIO_EN_CLR = 0x3FF44024, 0x3FF44028
RTC_PAD_DAC2 = 0x3FF48488  # GPIO26: bit 27 = pull-up, bit 28 = pull-down
SDA, SCL = 0, 26


def _open(port):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, BAUD, 0.1
    s.dtr = s.rts = False  # opening must not reset the board
    s.open()
    return s


def park(port, log=print):
    """Ask the running firmware to leave the HAT bus. Harmless when it cannot."""
    try:
        s = _open(port)
    except serial.SerialException as e:
        log("hatfix: %s not open (%s); not parked" % (port, e))
        return False
    try:
        s.reset_input_buffer()
        s.write(b"hat park\n")
        end, buf = time.time() + 0.6, b""
        while time.time() < end and b"parked" not in buf:
            buf += s.read(256)
        ok = b"parked" in buf
        log("hatfix: HAT bus parked" if ok else "hatfix: no answer to 'hat park' (old firmware or not running)")
        return ok
    finally:
        s.close()


def _restart(port, seconds=2.5):
    """Pulse EN (RTS) and return what the board printed while starting."""
    s = _open(port)
    try:
        s.rts = True
        time.sleep(0.1)
        s.rts = False
        end, buf = time.time() + seconds, b""
        while time.time() < end:
            buf += s.read(4096)
            if b"waiting for download" in buf or b"] boot #" in buf:
                break
        return buf.decode("utf-8", "replace")
    finally:
        s.close()


def _esptool():
    here = glob.glob(os.path.expanduser("~/.platformio/packages/tool-esptoolpy"))
    if here and here[0] not in sys.path:
        sys.path.insert(0, here[0])
    import esptool  # noqa: F401
    from esptool.targets.esp32 import ESP32ROM
    return ESP32ROM


def _unstick(port, log):
    ESP32ROM = _esptool()
    rom = ESP32ROM(port, 115200)
    rom.connect("no_reset")  # it already waits in the ROM loader
    try:
        lv = lambda: ((rom.read_reg(GPIO_IN) >> SDA) & 1, (rom.read_reg(GPIO_IN) >> SCL) & 1)
        pad = rom.read_reg(RTC_PAD_DAC2)
        rom.write_reg(RTC_PAD_DAC2, (pad | (1 << 27)) & ~(1 << 28))  # SCL pull-up on
        time.sleep(0.01)
        log("hatfix: before: SDA(G0)=%d SCL(G26)=%d" % lv())
        bit = 1 << SCL
        rom.write_reg(GPIO_EN_SET, bit)
        n = 0
        while n < 16 and not lv()[0]:  # 9 clocks free any byte; a few more for a stretched one
            rom.write_reg(GPIO_OUT_CLR, bit)
            time.sleep(0.001)
            rom.write_reg(GPIO_OUT_SET, bit)
            time.sleep(0.001)
            n += 1
        rom.write_reg(GPIO_EN_CLR, bit)
        time.sleep(0.005)
        sda, scl = lv()
        log("hatfix: %d clock(s): SDA(G0)=%d SCL(G26)=%d" % (n, sda, scl))
        return sda == 1
    finally:
        rom._port.close()


def ensure(port, log=print, tries=2):
    """Make sure the firmware is running. Returns True when it is."""
    for attempt in range(tries + 1):
        out = _restart(port)
        if "waiting for download" not in out:
            if "boot #" in out:
                log("hatfix: firmware started")
            else:
                log("hatfix: no boot line seen (it may have printed too early); not in download mode")
            return True
        if attempt == tries:
            break
        log("hatfix: board waits in download mode: the HAT holds G0 low. Freeing it")
        if not _unstick(port, log):
            log("hatfix: SDA is still low")
    log("hatfix: could not free G0. Pull the HAT off, then press the power button")
    return False


if __name__ == "__main__":
    p = sys.argv[1] if len(sys.argv) > 1 else "COM20"
    sys.exit(0 if ensure(p) else 1)
