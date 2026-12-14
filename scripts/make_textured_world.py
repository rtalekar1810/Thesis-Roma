#!/usr/bin/env python3
"""Add unique textured "posters" to the walls of a generated world, for camera features (ORB).

The plain one-colour walls of worlds/office.sdf give ORB almost no corners to detect. This script copies the
world and hangs a different, procedurally drawn poster every ~1.6 m on each inner wall face:
  - visual only (no collision), 4 mm in front of the wall, from 0.25 m to 0.95 m above the floor (the
    camera is tilted 12 deg down), above the laser plane (0.16 m); being on the wall surface they cannot
    change the lidar map or the furniture map;
  - every poster is different (seeded random shapes, stripes, checkers and letters), so a view of a poster
    also says WHERE the robot is (place recognition).
  - the floor gets ONE large non-repeating texture (random tiles, blobs and lines over the whole floor),
    because the tilted camera sees mostly floor; a unique pattern also tells WHERE the robot is.
Geometry is copied unchanged from the source world; only posters and the floor material are added/changed.

  make_textured_world.py [worlds/office.sdf] [--out worlds/office_textured.sdf] [--seed 7]
Writes the images to worlds/textures/<world>_poster_NN.png.
"""
import argparse
import math
import os
import re

import cv2
import numpy as np

WORDS = ["MEETING", "PRINT", "EXIT", "LAB", "KITCHEN", "ROOM", "SAFETY", "NOTES", "PLAN", "TEAM", "DATA",
         "ROBOT", "MAP", "OFFICE", "STAIRS", "INFO", "CAUTION", "LIBRARY", "SERVER", "WORKSHOP"]
FONTS = [cv2.FONT_HERSHEY_SIMPLEX, cv2.FONT_HERSHEY_DUPLEX, cv2.FONT_HERSHEY_COMPLEX, cv2.FONT_HERSHEY_TRIPLEX]


def poster(rng, w=512, h=400):
    img = np.full((h, w, 3), rng.integers(170, 250, 3), np.uint8)
    for _ in range(rng.integers(6, 12)):           # filled shapes
        c = tuple(int(v) for v in rng.integers(0, 255, 3))
        k = rng.integers(0, 4)
        if k == 0:
            x, y = rng.integers(0, w), rng.integers(0, h)
            cv2.rectangle(img, (x, y), (x + rng.integers(20, 160), y + rng.integers(20, 120)), c, -1)
        elif k == 1:
            cv2.circle(img, (rng.integers(0, w), rng.integers(0, h)), int(rng.integers(10, 70)), c, -1)
        elif k == 2:
            pts = rng.integers(0, [w, h], (int(rng.integers(3, 6)), 2)).astype(np.int32)
            cv2.fillPoly(img, [pts], c)
        else:                                           # checker patch
            x, y, s = rng.integers(0, w - 100), rng.integers(0, h - 100), int(rng.integers(8, 20))
            for i in range(0, 100, s):
                for j in range(0, 100, s):
                    if (i // s + j // s) % 2 == 0:
                        cv2.rectangle(img, (x + i, y + j), (x + i + s - 1, y + j + s - 1), c, -1)
    for _ in range(rng.integers(2, 5)):             # lines
        c = tuple(int(v) for v in rng.integers(0, 120, 3))
        cv2.line(img, tuple(int(v) for v in rng.integers(0, [w, h])), tuple(int(v) for v in rng.integers(0, [w, h])),
                 c, int(rng.integers(2, 8)))
    for _ in range(rng.integers(1, 3)):             # words
        word = WORDS[rng.integers(0, len(WORDS))] + str(rng.integers(1, 99))
        cv2.putText(img, word, (int(rng.integers(5, w // 3)), int(rng.integers(40, h - 10))),
                    FONTS[rng.integers(0, len(FONTS))], float(rng.uniform(1.0, 2.0)), (20, 20, 20),
                    int(rng.integers(2, 5)), cv2.LINE_AA)
    cv2.rectangle(img, (0, 0), (w - 1, h - 1), (30, 30, 30), 6)   # frame
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("world", nargs="?", default=os.path.join(here, "..", "worlds", "office.sdf"))
    ap.add_argument("--out", default=None)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--spacing", type=float, default=1.6)
    a = ap.parse_args()
    src = os.path.abspath(a.world)
    stem = os.path.splitext(os.path.basename(src))[0]
    out = os.path.abspath(a.out or os.path.join(os.path.dirname(src), f"{stem}_textured.sdf"))
    tex_dir = os.path.join(os.path.dirname(out), "textures")
    os.makedirs(tex_dir, exist_ok=True)
    sdf = open(src).read()

    walls = re.findall(r"<model name='(wall_\d+)'><static>true</static><pose>([-\d.e ]+)</pose>.*?"
                       r"<box><size>([-\d.e ]+)</size></box>", sdf)
    xs, ys = [], []
    for _, pose, _ in walls:
        p = [float(v) for v in pose.split()]
        xs.append(p[0]); ys.append(p[1])
    xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)    # outer walls -> building outline

    rng = np.random.default_rng(a.seed)
    models, n = [], 0
    for name, pose, size in walls:
        x, y, _, _, _, yaw = [float(v) for v in pose.split()]
        L, T, _ = [float(v) for v in size.split()]
        ux, uy = math.cos(yaw), math.sin(yaw)            # along the wall
        nx, ny = -uy, ux                                 # wall normal
        k = max(1, int((L - 0.6) // a.spacing))
        for side in (1, -1):
            for i in range(k):
                s = (i - (k - 1) / 2) * a.spacing
                px = x + ux * s + side * nx * (T / 2 + 0.004)
                py = y + uy * s + side * ny * (T / 2 + 0.004)
                if not (xmin + 0.01 < px < xmax - 0.01 and ymin + 0.01 < py < ymax - 0.01):
                    continue                             # outside face of an outer wall
                n += 1
                img_path = os.path.join(tex_dir, f"{stem}_poster_{n:02d}.png")
                cv2.imwrite(img_path, poster(rng))
                mat = (f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>"
                       f"<pbr><metal><albedo_map>{img_path}</albedo_map><roughness>0.9</roughness>"
                       f"<metalness>0.0</metalness></metal></pbr></material>")
                pyaw = yaw + (0 if side == 1 else math.pi)
                models.append(f"<model name='poster_{n:02d}'><static>true</static>"
                              f"<pose>{px:.3f} {py:.3f} 0.60 0 0 {pyaw:.4f}</pose><link name='link'>"
                              f"<visual name='v'><geometry><box><size>0.9 0.004 0.7</size></box></geometry>{mat}</visual>"
                              f"</link></model>")
    # floor: one big unique texture over the whole floor plane
    fm = re.search(r'<model name="floor">.*?<size>([-\d.]+) ([-\d.]+)</size>', sdf, re.S)
    if fm:
        fx, fy = float(fm.group(1)), float(fm.group(2))
        W, H = int(fx * 256), int(fy * 256)             # 256 px per metre (4 mm)
        frng = np.random.default_rng(a.seed + 1000)
        img = np.full((H, W, 3), (150, 152, 155), np.uint8)
        t = 128                                          # 0.5 m tiles of slightly different shade
        for i in range(0, H, t):
            for j in range(0, W, t):
                img[i:i + t, j:j + t] = np.clip(img[i:i + t, j:j + t].astype(int) + frng.integers(-25, 25), 0, 255)
        for _ in range(int(fx * fy * 12)):              # blobs and strokes, ~12 per square metre
            c = tuple(int(v) for v in frng.integers(30, 230, 3))
            x, y = int(frng.integers(0, W)), int(frng.integers(0, H))
            if frng.random() < 0.6:
                cv2.circle(img, (x, y), int(frng.integers(6, 40)), c, -1)
            else:
                cv2.line(img, (x, y), (x + int(frng.integers(-90, 90)), y + int(frng.integers(-90, 90))), c,
                         int(frng.integers(3, 10)))
        floor_png = os.path.join(tex_dir, f"{stem}_floor.png")
        cv2.imwrite(floor_png, img)
        new_mat = (f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>"
                   f"<pbr><metal><albedo_map>{floor_png}</albedo_map><roughness>0.9</roughness><metalness>0.0</metalness>"
                   f"</metal></pbr></material>")
        start = sdf.index('<model name="floor">')
        vis = sdf.index("<visual", start)
        m0 = sdf.index("<material>", vis)
        m1 = sdf.index("</material>", m0) + len("</material>")
        sdf = sdf[:m0] + new_mat + sdf[m1:]
    sdf = sdf.replace("  </world>", "\n".join("    " + m for m in models) + "\n  </world>", 1)
    open(out, "w").write(sdf)
    print(f"{len(walls)} walls -> {n} posters; wrote {out} and {tex_dir}/{stem}_poster_*.png")


if __name__ == "__main__":
    main()
