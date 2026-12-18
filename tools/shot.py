"""Capture one frame from line-aquarium over the USB serial port and save it as a PNG.

usage: python shot.py COM3 out.png
"""
import struct
import sys
import time
import zlib

import serial

W, H = 320, 240
N = W * H * 2
MARK = b"SHOTBEGIN"


def write_png(path, rgb):
    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    rows = b"".join(b"\x00" + rgb[y * W * 3:(y + 1) * W * 3] for y in range(H))
    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", W, H, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(rows, 6))
    png += chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def main():
    port, out = sys.argv[1], sys.argv[2]
    s = serial.Serial(port, 115200, timeout=2)
    # finish any frame dump a previous run left half-read, or the device stays blocked
    t_end = time.time() + 3
    while time.time() < t_end:
        s.read(4096)
    s.reset_input_buffer()
    s.write(b"SHOT\n")
    buf = b""
    t0 = time.time()
    while MARK not in buf and time.time() - t0 < 8:
        buf += s.read(512)
    if MARK not in buf:
        sys.exit("no SHOTBEGIN from device; got %r" % buf[:200])
    print(buf[:buf.index(MARK)].decode("ascii", "replace").strip())
    start = buf.index(b"\n", buf.index(MARK)) + 1
    data = buf[start:]
    while len(data) < N:
        part = s.read(N - len(data))
        if not part:
            break
        data += part
    s.close()
    if len(data) < N:
        sys.exit("short frame: %d of %d bytes" % (len(data), N))
    if len(sys.argv) > 3:
        with open(sys.argv[3], "wb") as f:
            f.write(data[:N])

    rgb = bytearray(W * H * 3)
    for i in range(W * H):
        v = data[2 * i] | (data[2 * i + 1] << 8)
        rgb[3 * i] = (v >> 11 & 31) << 3
        rgb[3 * i + 1] = (v >> 5 & 63) << 2
        rgb[3 * i + 2] = (v & 31) << 3
    write_png(out, rgb)
    print("saved", out)


if __name__ == "__main__":
    main()
