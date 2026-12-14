#!/usr/bin/env python3
"""Turn saved maps (.pgm) into .png pictures that VS Code can show. Only the Python standard library.

  python3 scripts/pgm_to_png.py maps/robot/learned_map*.pgm
  -> learned_map.png, learned_map_furniture.png, learned_map_combined.png (4x bigger, next to the .pgm)
"""
import struct
import sys
import zlib

SCALE = 4


def read_pgm(path):
    data = open(path, "rb").read()
    fields, pos = [], 0
    while len(fields) < 4:                       # magic, width, height, maxval (comments allowed)
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            pos = data.index(b"\n", pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[pos:end])
        pos = end
    if fields[0] != b"P5":
        sys.exit(f"{path}: not a binary PGM (P5)")
    w, h = int(fields[1]), int(fields[2])
    return w, h, data[pos + 1:pos + 1 + w * h]


def write_png(path, w, h, pix):
    rows = b"".join(b"\x00" + bytes(b for b in pix[y * w:(y + 1) * w] for _ in range(SCALE)) * 1
                    for y in range(h) for _ in range(SCALE))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w * SCALE, h * SCALE, 8, 0, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b""))
    open(path, "wb").write(png)


for p in sys.argv[1:]:
    w, h, pix = read_pgm(p)
    out = p[:-4] + ".png"
    write_png(out, w, h, pix)
    print(f"{out}  ({w}x{h} cells = {w * 0.05:.1f} x {h * 0.05:.1f} m at 5 cm)")
