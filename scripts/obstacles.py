#!/usr/bin/env python3
"""Spawn / move / remove test obstacles in the Gazebo world (Phase 2).

Coordinates are in the LEARNED MAP frame (the SLAM map from Phase 1, whose origin
is where the robot spawned). They are converted to Gazebo world coordinates here.

  obstacles.py add                     spawn the preset scene (chairs, cabinet, bin)
  obstacles.py add-random --seed 3 [--n 6] [--map maps/xl/office_map_combined.yaml]
                                       spawn the preset's object kinds at random free places on the map
                                       (>= 0.45 m from mapped obstacles, >= 1 m from the start, the tour goals
                                       and each other); same seed = same scene. Writes results/random_scene.json
  obstacles.py add-at chair 3 -1.5 [yaw_deg]   spawn one object (chair|box|bin|person|table|lowbox)
                                       table: 1.2x0.7 m top on 4 thin legs; lowbox: 10 cm tall
                                       (both nearly invisible to the 13 cm lidar -> RealSense test)
  obstacles.py move [--x 6 --y1 0 --y2 -6 --speed 0.4]
                                       spawn a 'person' walking back and forth (Ctrl+C stops)
  obstacles.py kidnap 0 0 [yaw_deg]    carry the robot to a map pose (the localizer is NOT told)
  obstacles.py clear                   remove every test object
  obstacles.py list                    list spawned test objects
"""
import argparse
import math
import os
import subprocess
import sys
import time

# Set by rosbot.sh from WORLD=husarion|office
WORLD = os.environ.get("ROSBOT_WORLD_NAME", "husarion_world")
SPAWN_X = float(os.environ.get("ROSBOT_SPAWN_X", -1.0))  # robot spawn in world frame == learned map origin
SPAWN_Y = float(os.environ.get("ROSBOT_SPAWN_Y", -2.0))
PREFIX = "test_"

# Preset scenes (map frame) and the moving person's path, per world
PRESETS = {
    # route start (0,0) -> B (9, -5)
    "husarion_world": dict(objects=[("chair", 3.0, -1.7, 20), ("box", 5.2, -2.9, 0),
                                    ("bin", 7.0, -3.9, 0), ("chair", 2.0, -4.0, 70),
                                    ("lowbox", 4.0, -1.0, 0), ("table", 1.5, -2.5, 0)],
                           move=dict(x=6.0, y1=0.0, y2=-6.0)),
    # route open-plan start (0,0) -> meeting room (5.8, 3.0) or manager office (6.5, -3.25)
    "office": dict(objects=[("chair", 1.8, 0.0, 30),     # chair left in the aisle
                            ("box", 4.0, -0.8, 15),      # boxes near the print-room door
                            ("bin", 4.0, 1.1, 0),
                            ("chair", 4.3, 2.0, -40),    # chair outside the meeting room
                            ("lowbox", 2.4, 1.0, 10),    # 10 cm parcel: below the lidar
                            ("table", 2.0, -3.6, 0)],    # side table: only 4 thin legs at lidar height
                   move=dict(x=3.0, y1=-4.0, y2=4.0)),  # person walking along the open plan
    # lab (scripts/make_lab_world.py), map = world - (2.0, 2.6). Tour: storage (0.5, 4.8),
    # desk corner (7.0, 4.4), aisle by the robot cell (6.1, -0.6), start (0, 0)
    "lab": dict(objects=[("chair", 2.0, 2.3, 30),       # chair left north of the island
                         ("lowbox", 6.0, 0.4, 20),      # 10 cm parcel in the aisle next to the robot cell
                         ("box", 6.0, 2.8, 10),         # boxes in front of the desk-corner door
                         ("bin", -1.0, 2.6, 0),
                         ("table", 8.5, 2.0, 0)],       # side table between the fence and the tool cabinet
                move=dict(x=1.2, y1=-0.9, y2=3.0)),     # person walking across the room near the start
}
PRESET = PRESETS.get(WORLD, PRESETS["husarion_world"])


def _model(name, links, x, y, yaw):
    return (f"<?xml version='1.0'?><sdf version='1.8'><model name='{name}'><static>true</static>"
            f"<pose>{x} {y} 0 0 0 {yaw}</pose><link name='link'>{links}</link></model></sdf>")


def _geom(kind, pose, size, color):
    shape = (f"<box><size>{size}</size></box>" if kind == "box"
             else "<cylinder><radius>{}</radius><length>{}</length></cylinder>".format(*size.split()))
    mat = f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>"
    tag = f"{pose.replace(' ', '_').replace('.', 'p').replace('-', 'm')}"
    return (f"<collision name='c{tag}'><pose>{pose}</pose><geometry>{shape}</geometry></collision>"
            f"<visual name='v{tag}'><pose>{pose}</pose><geometry>{shape}</geometry>{mat}</visual>")


def sdf_for(kind, name, x, y, yaw):
    if kind == "chair":  # 4 thin legs, seat, backrest
        brown = "0.45 0.3 0.15 1"
        parts = "".join(_geom("cyl", f"{sx * 0.2} {sy * 0.2} 0.225 0 0 0", "0.025 0.45", brown)
                        for sx in (-1, 1) for sy in (-1, 1))
        parts += _geom("box", "0 0 0.47 0 0 0", "0.46 0.46 0.05", brown)
        parts += _geom("box", "-0.21 0 0.75 0 0 0", "0.04 0.46 0.5", brown)
    elif kind == "box":  # cabinet
        parts = _geom("box", "0 0 0.4 0 0 0", "0.6 0.4 0.8", "0.6 0.6 0.65 1")
    elif kind == "bin":
        parts = _geom("cyl", "0 0 0.3 0 0 0", "0.2 0.6", "0.1 0.4 0.15 1")
    elif kind == "table":  # top 1.2 x 0.7 m at 0.72 m on 4 thin legs
        grey = "0.55 0.45 0.35 1"
        parts = "".join(_geom("cyl", f"{sx * 0.55} {sy * 0.3} 0.35 0 0 0", "0.02 0.7", grey)
                        for sx in (-1, 1) for sy in (-1, 1))
        parts += _geom("box", "0 0 0.72 0 0 0", "1.2 0.7 0.04", grey)
    elif kind == "lowbox":  # flat parcel, top at 10 cm (the lidar beam passes over it)
        parts = _geom("box", "0 0 0.05 0 0 0", "0.45 0.35 0.10", "0.75 0.55 0.3 1")
    elif kind == "person":
        parts = _geom("cyl", "0 0 0.85 0 0 0", "0.25 1.7", "0.8 0.2 0.2 1")
    else:
        sys.exit(f"unknown object type: {kind}")
    return _model(name, parts, x, y, yaw)


def ign_service(service, reqtype, req, timeout=3000):
    cmd = ["ign", "service", "-s", f"/world/{WORLD}/{service}", "--reqtype", reqtype,
           "--reptype", "ignition.msgs.Boolean", "--timeout", str(timeout), "--req", req]
    r = subprocess.run(cmd, capture_output=True, text=True)
    return "data: true" in r.stdout


def to_world(mx, my):
    return mx + SPAWN_X, my + SPAWN_Y


def spawn(kind, mx, my, yaw_deg=0.0, name=None):
    name = name or f"{PREFIX}{kind}_{int(time.time() * 1000) % 100000}"
    wx, wy = to_world(mx, my)
    sdf = sdf_for(kind, name, wx, wy, math.radians(yaw_deg))
    ok = ign_service("create", "ignition.msgs.EntityFactory", f'sdf: "{sdf}" name: "{name}"')
    print(f"{'spawned' if ok else 'FAILED '} {kind:6s} {name:22s} map=({mx:.2f}, {my:.2f})")
    return name if ok else None


def list_models():
    r = subprocess.run(["ign", "model", "--list"], capture_output=True, text=True)
    return [l.strip(" -") for l in r.stdout.splitlines() if l.strip(" -").startswith(PREFIX)]


def remove(name):
    return ign_service("remove", "ignition.msgs.Entity", f'name: "{name}" type: MODEL')


def set_pose(name, mx, my, z=0.0):
    wx, wy = to_world(mx, my)
    return ign_service("set_pose", "ignition.msgs.Pose",
                       f'name: "{name}" position: {{x: {wx} y: {wy} z: {z}}}', timeout=500)


def cmd_move(a):
    name = f"{PREFIX}person_mover"
    if name not in list_models():
        spawn("person", a.x, a.y1, name=name)
    print(f"Person walking between map ({a.x}, {a.y1}) and ({a.x}, {a.y2}) at {a.speed} m/s. Ctrl+C to stop.")
    y, direction, dt = a.y1, -1 if a.y2 < a.y1 else 1, 0.2
    lo, hi = min(a.y1, a.y2), max(a.y1, a.y2)
    try:
        while True:
            t = time.monotonic()
            y += direction * a.speed * dt
            if y <= lo or y >= hi:
                y = max(lo, min(hi, y))
                direction *= -1
                time.sleep(a.pause)  # pause at each end
            set_pose(name, a.x, y)
            time.sleep(max(0.0, dt - (time.monotonic() - t)))
    except KeyboardInterrupt:
        print("\nstopped (person stays where it is; 'clear' removes it)")


TOUR_POINTS = {"office": [(0.0, 0.0), (5.8, 3.0), (6.5, -3.25)],
               "lab": [(0.0, 0.0), (0.5, 4.8), (7.0, 4.4), (6.1, -0.6)],
               "husarion_world": [(0.0, 0.0), (9.0, -5.0)]}


def cmd_random(a):
    import json
    import random

    import numpy as np
    import yaml
    from PIL import Image
    from scipy.ndimage import distance_transform_edt
    here = os.path.dirname(os.path.abspath(__file__))
    mp = a.map or os.path.join(here, "..", "maps", "xl", f"{WORLD.replace('_world', '')}_map_combined.yaml")
    meta = yaml.safe_load(open(mp))
    img = np.array(Image.open(os.path.join(os.path.dirname(mp), meta["image"])).convert("L"), dtype=float) / 255.0
    occ_p = (1.0 - img) if not meta.get("negate", 0) else img
    occ = occ_p > meta.get("occupied_thresh", 0.65)
    free = occ_p < meta.get("free_thresh", 0.25)
    res = meta["resolution"]
    ox, oy = meta["origin"][0], meta["origin"][1]
    clear = distance_transform_edt(~occ) * res
    h = img.shape[0]
    rng = random.Random(a.seed)
    kinds = [k for k, *_ in PRESET["objects"]]
    keep = TOUR_POINTS.get(WORLD, [(0.0, 0.0)])
    placed, tries = [], 0
    rows, cols = np.nonzero(free & (clear >= 0.45))
    while len(placed) < a.n and tries < 20000:
        tries += 1
        k = rng.randrange(len(rows))
        x = ox + (cols[k] + 0.5) * res
        y = oy + (h - 1 - rows[k] + 0.5) * res
        if any(math.hypot(x - px, y - py) < 1.0 for px, py in keep + [(q[1], q[2]) for q in placed]):
            continue
        placed.append((kinds[len(placed) % len(kinds)], round(x, 2), round(y, 2), rng.randrange(0, 360)))
    for kind, x, y, yaw in placed:
        spawn(kind, x, y, yaw)
    out = os.path.join(here, "..", "results", "random_scene.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(dict(seed=a.seed, map=mp, objects=placed), open(out, "w"), indent=1)
    print(f"seed {a.seed}: placed {len(placed)} objects -> {out}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("add")
    r = sub.add_parser("add-random")
    r.add_argument("--seed", type=int, required=True)
    r.add_argument("--n", type=int, default=6)
    r.add_argument("--map", default=None)
    s = sub.add_parser("add-at")
    s.add_argument("kind", choices=["chair", "box", "bin", "person", "table", "lowbox"])
    s.add_argument("x", type=float)
    s.add_argument("y", type=float)
    s.add_argument("yaw", type=float, nargs="?", default=0.0)
    m = sub.add_parser("move")
    m.add_argument("--x", type=float, default=PRESET["move"]["x"])
    m.add_argument("--y1", type=float, default=PRESET["move"]["y1"])
    m.add_argument("--y2", type=float, default=PRESET["move"]["y2"])
    m.add_argument("--speed", type=float, default=0.4)
    m.add_argument("--pause", type=float, default=1.0)
    k = sub.add_parser("kidnap")
    k.add_argument("x", type=float)
    k.add_argument("y", type=float)
    k.add_argument("yaw", type=float, nargs="?", default=0.0)
    sub.add_parser("clear")
    sub.add_parser("list")
    a = p.parse_args()

    if a.cmd == "add":
        for kind, x, y, yaw in PRESET["objects"]:
            spawn(kind, x, y, yaw)
    elif a.cmd == "add-random":
        cmd_random(a)
    elif a.cmd == "kidnap":
        wx, wy = to_world(a.x, a.y)
        q = math.radians(a.yaw) / 2
        ok = ign_service("set_pose", "ignition.msgs.Pose",
                         f'name: "rosbot" position: {{x: {wx} y: {wy} z: 0.05}} '
                         f'orientation: {{x: 0 y: 0 z: {math.sin(q)} w: {math.cos(q)}}}', timeout=2000)
        print(f"kidnap: robot carried to map ({a.x}, {a.y}, {a.yaw} deg): {'ok' if ok else 'FAILED'}")
    elif a.cmd == "add-at":
        spawn(a.kind, a.x, a.y, a.yaw)
    elif a.cmd == "move":
        cmd_move(a)
    elif a.cmd == "clear":
        names = list_models()
        for n in names:
            print(f"{'removed' if remove(n) else 'FAILED '} {n}")
        if not names:
            print("no test objects")
    elif a.cmd == "list":
        print("\n".join(list_models()) or "no test objects")


if __name__ == "__main__":
    main()
