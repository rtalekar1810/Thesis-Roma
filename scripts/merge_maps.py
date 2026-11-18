#!/usr/bin/env python3
"""Merge the lidar SLAM map with the RealSense furniture map -> one map for Nav2.

  merge_maps.py LIDAR.yaml FURNITURE.yaml OUT_BASE

The output has the lidar map's size/origin. A cell is occupied if either map says so;
free if the lidar map says free and the furniture map does not mark it occupied.
Both maps share the SLAM 'map' frame, so no alignment is needed.
"""
import os
import sys

import numpy as np
import yaml
from scipy import ndimage


def load(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    with open(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), meta["image"]), "rb") as f:
        assert f.readline().strip() == b"P5"
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(w * h), np.uint8).reshape(h, w)
    return img, meta


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    lidar, lm = load(sys.argv[1])
    furn, fm = load(sys.argv[2])
    res, (lox, loy) = lm["resolution"], lm["origin"][:2]
    fres, (fox, foy) = fm["resolution"], fm["origin"][:2]
    h, w = lidar.shape
    fh, fw = furn.shape

    # furniture cell for every lidar cell centre (row 0 = top in both images)
    cols, rows = np.meshgrid(np.arange(w), np.arange(h))
    x = lox + (cols + 0.5) * res
    y = loy + (h - 1 - rows + 0.5) * res
    fc = np.floor((x - fox) / fres).astype(int)
    fr = fh - 1 - np.floor((y - foy) / fres).astype(int)
    inside = (fc >= 0) & (fr >= 0) & (fc < fw) & (fr < fh)
    f_occ = np.zeros((h, w), bool)
    f_occ[inside] = furn[fr[inside], fc[inside]] < 50
    # drop isolated single-cell specks (depth noise); real furniture covers >= 2 cells
    lab, n = ndimage.label(f_occ, structure=np.ones((3, 3)))
    sizes = ndimage.sum(f_occ, lab, range(1, n + 1))
    f_occ &= np.isin(lab, np.nonzero(sizes >= 2)[0] + 1)

    out = lidar.copy()
    added = f_occ & (lidar >= 50)
    out[f_occ] = 0
    base = sys.argv[3]
    with open(base + ".pgm", "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode() + out.tobytes())
    meta = dict(lm, image=os.path.basename(base) + ".pgm")
    with open(base + ".yaml", "w") as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
    print(f"merged map -> {base}.yaml : lidar obstacles {int((lidar < 50).sum())} cells, "
          f"camera added {int(added.sum())} cells ({added.sum() * res * res:.2f} m^2)")


if __name__ == "__main__":
    main()
