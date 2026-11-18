#!/usr/bin/env python3
"""Compare a learned SLAM map with the true Gazebo world geometry.

Slices every collision box/cylinder in the world SDF at the lidar height, rasterises
that into a ground-truth grid, and reports:
  - wall accuracy : how far mapped obstacle cells are from real obstacles
  - completeness  : how much of the real obstacle outline was mapped
  - coverage      : how much of the real free floor was mapped
  - furniture      : per furniture type, how much of its real footprint is in the map
It also writes an overlay image (results/<map>_vs_truth.ppm).

Usage: eval_map.py WORLD.sdf MAP.yaml SPAWN_X SPAWN_Y [--lidar-z 0.13] [--band 0.03 1.0]
  --lidar-z Z       truth = what a 2D lidar at height Z can see (one slice)
  --band ZMIN ZMAX  truth = full footprint of everything between ZMIN and ZMAX
                    (what the robot really has to avoid / what a 3D camera can map)
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy import ndimage


def pose_of(el):
    p = el.find("pose")
    v = [float(x) for x in p.text.split()] if p is not None else [0.0] * 6
    return v + [0.0] * (6 - len(v))


def compose(a, b):  # 2D+z compose (x,y,z,yaw) -- worlds here only use yaw
    ax, ay, az, ayaw = a
    bx, by, bz, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return ax + c * bx - s * by, ay + s * bx + c * by, az + bz, ayaw + byaw


def shapes_at_height(sdf_path, z, z2=None):
    """2D footprints [('box', cx, cy, yaw, sx, sy, model) | ('cyl', cx, cy, r, model)] of every
    collision cut at height z (or overlapping the band z..z2)."""
    z2 = z if z2 is None else z2
    out = []
    world = ET.parse(sdf_path).getroot().find("world")
    for model in world.findall("model"):
        mp = pose_of(model)
        for link in model.findall("link"):
            lp = pose_of(link)
            base = compose((mp[0], mp[1], mp[2], mp[5]), (lp[0], lp[1], lp[2], lp[5]))
            for col in link.findall("collision"):
                cp = pose_of(col)
                x, y, cz, yaw = compose(base, (cp[0], cp[1], cp[2], cp[5]))
                g = col.find("geometry")
                if g.find("box") is not None:
                    sx, sy, sz = (float(v) for v in g.find("box/size").text.split())
                    if cz - sz / 2 <= z2 and cz + sz / 2 >= z:
                        out.append(("box", x, y, yaw, sx, sy, model.get("name")))
                elif g.find("cylinder") is not None:
                    r = float(g.find("cylinder/radius").text)
                    h = float(g.find("cylinder/length").text)
                    if cz - h / 2 <= z2 and cz + h / 2 >= z:
                        out.append(("cyl", x, y, r, model.get("name")))
    return out


def load_map(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    pgm = os.path.join(os.path.dirname(yaml_path), meta["image"])
    with open(pgm, "rb") as f:
        f.readline()
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)
    return img, meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("world")
    ap.add_argument("map")
    ap.add_argument("spawn_x", type=float)
    ap.add_argument("spawn_y", type=float)
    ap.add_argument("--lidar-z", type=float, default=0.13)
    ap.add_argument("--band", type=float, nargs=2, metavar=("ZMIN", "ZMAX"))
    ap.add_argument("--quiet-image", action="store_true")
    a = ap.parse_args()
    z0, z1 = a.band if a.band else (a.lidar_z, a.lidar_z)
    print(f"Map {os.path.basename(a.map)} vs truth " +
          (f"band {z0:.2f}-{z1:.2f} m (full furniture footprint)" if a.band else f"slice at z={z0:.2f} m (lidar view)"))

    img, meta = load_map(a.map)
    res = meta["resolution"]
    ox, oy = meta["origin"][:2]
    h, w = img.shape
    # world coordinates of every learned-map cell centre (map frame = world - spawn)
    cols, rows = np.meshgrid(np.arange(w), np.arange(h))
    wx = ox + (cols + 0.5) * res + a.spawn_x
    wy = oy + (h - 1 - rows + 0.5) * res + a.spawn_y

    truth = np.zeros((h, w), dtype=bool)
    per_model = {}  # model name -> footprint mask
    for s in shapes_at_height(a.world, z0, z1):
        if s[0] == "box":
            _, cx, cy, yaw, sx, sy, name = s
            c, sn = math.cos(-yaw), math.sin(-yaw)
            lx = c * (wx - cx) - sn * (wy - cy)
            ly = sn * (wx - cx) + c * (wy - cy)
            m = (np.abs(lx) <= sx / 2 + res / 2) & (np.abs(ly) <= sy / 2 + res / 2)
        else:
            _, cx, cy, r, name = s
            m = np.hypot(wx - cx, wy - cy) <= r + res / 2
        truth |= m
        per_model[name] = per_model.get(name, False) | m

    occ = img < 50
    free = img > 250
    # true outline = obstacle cells next to free space (what a lidar can actually see)
    outline = truth & ndimage.binary_dilation(~truth)
    d_to_truth = ndimage.distance_transform_edt(~truth) * res
    d_to_mapped = ndimage.distance_transform_edt(~occ) * res

    err = d_to_truth[occ]
    print(f"Mapped obstacle cells        : {occ.sum()}")
    print(f"Wall accuracy  (mapped->real): median {np.median(err)*100:.1f} cm, "
          f"{(err <= 0.05).mean()*100:.1f}% within 5 cm, {(err <= 0.10).mean()*100:.1f}% within 10 cm")

    # outline cells reachable by the robot (inside the building, not hidden inside furniture)
    inside = ~truth
    lab, _ = ndimage.label(inside)
    spawn_c = int((-ox) / res), h - 1 - int((-oy) / res)
    floor = lab == lab[spawn_c[1], spawn_c[0]]
    visible_outline = outline & ndimage.binary_dilation(floor)
    comp = d_to_mapped[visible_outline]
    print(f"Completeness   (real->mapped): {(comp <= 0.10).mean()*100:.1f}% of real outline mapped within 10 cm")
    print(f"Floor coverage               : {(free & floor).sum() / floor.sum()*100:.1f}% of real free floor mapped as free")

    # furniture: share of each object's footprint OUTLINE that has a mapped obstacle within 5 cm
    kinds = {}
    for name, m in per_model.items():
        kind = name.rsplit("_", 1)[0]
        if kind in ("wall", "floor") or not m.any():
            continue
        edge = m & ~ndimage.binary_erosion(m)  # the inside of a solid object is never visible
        kinds.setdefault(kind, []).append(float((d_to_mapped[edge] <= 0.05).mean()))
    if kinds:
        print("Furniture footprint mapped   : (share of each object's outline in the map, within 5 cm)")
        allv = [v for vs in kinds.values() for v in vs]
        for kind, vs in sorted(kinds.items()):
            print(f"    {kind:18s} x{len(vs):<2d} {np.mean(vs)*100:5.1f}%")
        print(f"    {'ALL FURNITURE':18s} x{len(allv):<2d} {np.mean(allv)*100:5.1f}%")

    # image: truth (blue), mapped obstacles (red), overlap (magenta), mapped free (light)
    rgb = np.full((h, w, 3), 255, np.uint8)
    rgb[free] = (225, 235, 225)
    rgb[truth] = (120, 150, 255)
    rgb[occ] = (230, 40, 40)
    rgb[occ & (d_to_truth <= 0.1)] = (150, 0, 150)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results",
                       os.path.splitext(os.path.basename(a.map))[0] + "_vs_truth.ppm")
    with open(out, "wb") as f:
        f.write(f"P6 {w} {h} 255\n".encode() + rgb.tobytes())
    print(f"Overlay image                : {os.path.abspath(out)}  (blue=real, purple=mapped correctly, red=mapped wrong)")


if __name__ == "__main__":
    main()
