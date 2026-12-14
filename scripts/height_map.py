#!/usr/bin/env python3
"""Colour the furniture map by HEIGHT: what the camera saw in each 5 cm cell, and how high it is.

  python3 scripts/height_map.py maps/robot/learned_map_furniture_voxels.npz   -> ..._height.png
(furniture_mapper.py also writes <save_path>_height.png on every full save.)

Colours (one blue scale, light = low, dark = high; the top of the highest thing in the cell):
  light blue  3-15 cm    below the laser: only the camera sees these (boxes, feet, bags)
  mid blue   15-40 cm    the robot's own height: it would hit these
  dark blue  40-75 cm    chair seats, low tables
  navy       75-100 cm   desks and table tops
  white = seen free, grey = never seen.
Needs only numpy; uses Pillow for the legend text if it is installed.
"""
import struct
import sys
import zlib

import numpy as np

OCC_T = 1.2                                  # same as furniture_mapper.py
BANDS = [(0.15, (158, 202, 225), "3-15 cm: below the laser"),
         (0.40, (66, 146, 198), "15-40 cm: robot height"),
         (0.75, (33, 102, 172), "40-75 cm: seats, low tables"),
         (9.99, (8, 29, 88), "75-100 cm: desks, table tops")]
FREE, UNSEEN = (255, 255, 255), (217, 217, 217)
SCALE = 4


def height_image(lo, seen, res, min_h, occ2d=None, margin=10):
    """RGB image [rows, cols, 3] (row 0 = top) of the area that was seen, plus its crop box."""
    hit = lo > OCC_T                                           # [iy, ix, iz]
    occ = hit.any(axis=2) if occ2d is None else occ2d
    nz = lo.shape[2]
    top = nz - 1 - np.argmax(hit[:, :, ::-1], axis=2)          # index of the highest occupied voxel
    top_h = min_h + (top + 1) * res                            # its upper edge in metres
    img = np.empty(occ.shape + (3,), np.uint8)
    img[:] = UNSEEN
    img[seen & ~occ] = FREE
    lower = 0.0
    for upper, rgb, _ in BANDS:
        img[occ & (top_h > lower) & (top_h <= upper)] = rgb
        lower = upper
    ys, xs = np.nonzero(occ | seen)
    if len(xs) == 0:
        return None, None
    n0, n1 = occ.shape
    y0, y1 = max(ys.min() - margin, 0), min(ys.max() + margin + 1, n0)
    x0, x1 = max(xs.min() - margin, 0), min(xs.max() + margin + 1, n1)
    return img[y0:y1, x0:x1][::-1], (y0, y1, x0, x1)          # y up -> image rows down


def write_png(path, img):
    big = img.repeat(SCALE, 0).repeat(SCALE, 1)
    try:  # Pillow: add a legend underneath
        from PIL import Image, ImageDraw
        h, w = big.shape[:2]
        canvas = Image.new("RGB", (max(w, 330), h + 26 * len(BANDS) + 10), (255, 255, 255))
        canvas.paste(Image.fromarray(big), (0, 0))
        d = ImageDraw.Draw(canvas)
        for i, (_, rgb, text) in enumerate(BANDS):
            y = h + 8 + 26 * i
            d.rectangle([8, y, 28, y + 18], fill=rgb, outline=(80, 80, 80))
            d.text((36, y + 3), text, fill=(40, 40, 40))
        canvas.save(path)
        return
    except ImportError:
        pass
    h, w = big.shape[:2]
    raw = b"".join(b"\x00" + big[r].tobytes() for r in range(h))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    open(path, "wb").write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                           + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def main():
    for p in sys.argv[1:]:
        z = np.load(p)
        img, _ = height_image(z["lo"], z["seen"], float(z["res"]), float(z["origin"][2]))
        if img is None:
            print(f"{p}: nothing mapped")
            continue
        out = p.replace("_voxels.npz", "") + "_height.png"
        write_png(out, img)
        print(out)


if __name__ == "__main__":
    main()
