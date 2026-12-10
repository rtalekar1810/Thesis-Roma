#!/usr/bin/env python3
"""Record a demo video of the simulation: Gazebo (left) and RViz (right) side by side, with a caption.

  record_video.py record --frames DIR --caption-file F --stop-file S [--interval 1.0]
      grabs both windows every --interval s (wall clock) while S exists; the caption is the text in F
      (change it between the phases of the demo)
  record_video.py build --frames DIR --out video.mp4 [--fps 15]
      frames -> H.264 MP4 (at 1 frame/s and 15 fps the video runs 15x faster than real time)

Gazebo's view is set from outside (ign service /gui/move_to/pose); both windows are cropped to the
part that shows the room / the map (fractions measured on this laptop's window layout).
"""
import argparse
import glob
import os
import time

import cv2
import numpy as np

from screenshot import grab

CROP = {"Gazebo": (0.225, 0.095, 0.545, 0.875),   # (left, top, right, bottom) as window fractions
        "RViz": (0.430, 0.073, 0.800, 0.885)}   # with config/video.rviz (RVIZ_CFG): the whole office
H = 820          # height of each panel
BAR = 96         # caption bar (two lines: "first line | second line" in the caption file)


def panel(path, name):
    img = cv2.imread(path)
    if img is None:
        return None
    h, w = img.shape[:2]
    l, t, r, b = CROP[name]
    img = img[int(t * h):int(b * h), int(l * w):int(r * w)]
    return cv2.resize(img, (int(img.shape[1] * H / img.shape[0]), H), interpolation=cv2.INTER_AREA)


def record(a):
    os.makedirs(a.frames, exist_ok=True)
    tmp = os.path.join(a.frames, "_tmp_{}.png")
    t0, i = a.t0 or time.time(), 0
    while os.path.exists(a.stop_file):
        start = time.time()
        p = [panel(tmp.format(n), n) if grab(n, tmp.format(n)) else None for n in ("Gazebo", "RViz")]
        if all(x is not None for x in p):
            body = np.hstack(p)
            frame = np.full((H + BAR, body.shape[1], 3), 255, np.uint8)
            frame[BAR:] = body
            cap = open(a.caption_file).read().strip() if os.path.exists(a.caption_file) else ""
            for k, line in enumerate(cap.split("|")[:2]):
                cv2.putText(frame, line.strip(), (16, 38 + 40 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.85 if k == 0 else 0.7,
                            (30, 30, 30) if k == 0 else (90, 90, 90), 2 if k == 0 else 1, cv2.LINE_AA)
            mins = (time.time() - t0) / 60
            tag = f"{mins:4.1f} min"
            (tw, _), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 2)
            cv2.putText(frame, tag, (frame.shape[1] - tw - 16, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (120, 120, 120), 2, cv2.LINE_AA)
            cv2.imwrite(os.path.join(a.frames, f"f{int(time.time() * 1000)}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
            i += 1
        time.sleep(max(0.0, a.interval - (time.time() - start)))
    print(f"{i} frames in {a.frames}")


def build(a):
    files = sorted(glob.glob(os.path.join(a.frames, "f*.jpg")))
    first = cv2.imread(files[0])
    h, w = first.shape[:2]
    w2, h2 = w - w % 2, h - h % 2
    out = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"avc1"), a.fps, (w2, h2))
    for f in files:
        img = cv2.imread(f)
        if img is not None and img.shape[:2] == (h, w):
            out.write(img[:h2, :w2])
    out.release()
    print(f"{a.out}: {len(files)} frames, {len(files) / a.fps:.0f} s at {a.fps} fps, {w2}x{h2}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record")
    r.add_argument("--frames", required=True)
    r.add_argument("--caption-file", required=True)
    r.add_argument("--stop-file", required=True)
    r.add_argument("--interval", type=float, default=1.0)
    r.add_argument("--t0", type=float, default=None, help="clock start (epoch s), to continue the time across sessions")
    b = sub.add_parser("build")
    b.add_argument("--frames", required=True)
    b.add_argument("--out", required=True)
    b.add_argument("--fps", type=float, default=15)
    a = ap.parse_args()
    record(a) if a.cmd == "record" else build(a)
