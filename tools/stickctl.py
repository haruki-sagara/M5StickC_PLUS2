"""StickBase host helper.

usage:
  python tools/stickctl.py [--port COM20] cmd "info" ["bat" ...]   run console commands, print replies
  python tools/stickctl.py [--port COM20] shot out.png              save a screenshot of the frame buffer
  python tools/stickctl.py [--port COM20] synctime                  set the RTC to this PC's local time
  python tools/stickctl.py [--port COM20] watch [seconds]           print serial output

Opening the port does not reset the board (DTR/RTS are held low).
"""
import argparse
import datetime
import sys
import time
import zlib
import struct

import serial


def open_port(port):
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = 0.2
    s.dtr = False  # keep EN / GPIO0 untouched
    s.rts = False
    s.open()
    time.sleep(0.05)
    s.reset_input_buffer()
    return s


def run_cmd(s, cmd, wait=0.6):
    s.write((cmd + "\n").encode())
    s.flush()
    end = time.time() + wait
    out = b""
    while time.time() < end:
        chunk = s.read(4096)
        if chunk:
            out += chunk
            end = max(end, time.time() + 0.15)
    return out.decode("utf-8", "replace")


def write_png(path, w, h, rgb):
    raw = b"".join(b"\x00" + rgb[y * w * 3:(y + 1) * w * 3] for y in range(h))

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def shot(s, path):
    s.reset_input_buffer()
    s.write(b"shot\n")
    s.flush()
    buf = b""
    deadline = time.time() + 5
    while b"#SHOT" not in buf:
        if time.time() > deadline:
            raise SystemExit("no #SHOT header received")
        buf += s.read(256)
    buf = buf[buf.index(b"#SHOT"):]
    while b"\n" not in buf:
        buf += s.read(64)
    header, buf = buf.split(b"\n", 1)
    _, w, h, fmt, total = header.decode().split()
    w, h, total = int(w), int(h), int(total)
    deadline = time.time() + 30
    while len(buf) < total:
        if time.time() > deadline:
            raise SystemExit(f"timeout: got {len(buf)}/{total} bytes")
        buf += s.read(total - len(buf))
    data = buf[:total]
    rgb = bytearray(w * h * 3)
    for i in range(w * h):
        v = (data[2 * i] << 8) | data[2 * i + 1]  # big-endian RGB565
        r, g, b = (v >> 11) & 0x1F, (v >> 5) & 0x3F, v & 0x1F
        rgb[3 * i] = (r * 527 + 23) >> 6
        rgb[3 * i + 1] = (g * 259 + 33) >> 6
        rgb[3 * i + 2] = (b * 527 + 23) >> 6
    write_png(path, w, h, bytes(rgb))
    print(f"saved {path} ({w}x{h})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM20")
    sub = ap.add_subparsers(dest="mode", required=True)
    c = sub.add_parser("cmd")
    c.add_argument("commands", nargs="+")
    c.add_argument("--wait", type=float, default=0.6)
    p = sub.add_parser("shot")
    p.add_argument("path")
    sub.add_parser("synctime")
    w = sub.add_parser("watch")
    w.add_argument("seconds", nargs="?", type=float, default=10)
    a = ap.parse_args()

    s = open_port(a.port)
    try:
        if a.mode == "cmd":
            for cmd in a.commands:
                print(f"> {cmd}")
                print(run_cmd(s, cmd, a.wait), end="")
        elif a.mode == "shot":
            shot(s, a.path)
        elif a.mode == "synctime":
            now = datetime.datetime.now()
            print(run_cmd(s, now.strftime("time %Y-%m-%d %H:%M:%S")), end="")
        elif a.mode == "watch":
            end = time.time() + a.seconds
            while time.time() < end:
                d = s.read(4096)
                if d:
                    sys.stdout.write(d.decode("utf-8", "replace"))
                    sys.stdout.flush()
    finally:
        s.close()


if __name__ == "__main__":
    main()
