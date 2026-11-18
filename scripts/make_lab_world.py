#!/usr/bin/env python3
"""Generate worlds/lab.sdf: a 12 m x 9 m robotics lab for the ROSbot.

Layout (world frame, metres; the robot spawns at (2.0, 2.6) facing +x):

  y=9 +-----------------------------+-----------------------------+
      | STORAGE: open shelving      |  DESK CORNER                |
      | racks (4 thin posts each),  |  2 desks, 2 office chairs,  |
      | boxes on the floor          |  whiteboard, plant          |
  y=6 +----D------------------------+-------------D---------------+
      | shelf        cart                                  tool   |
      |          [ island bench ]         |  robot arm cell |  cab. |
      |  ROBOT    stools (north)          |  (fence: posts  |       |
      |                                   |   + 2 rails)    |       |
      |  stools                           |                 |       |
      | [ bench ]  [ bench ]  along the wall                       |
  y=0 +-------------------------------------------------------------+
     x=0                                                          x=12
  D = 1.2 m doorway

Hard for a 2D lidar (beam about 16 cm above the floor on the ROSbot XL):
  lab benches and the island stand on 4 thin legs; stools are a thin post on a small base;
  the robot-arm fence is posts every 0.6 m with rails at 0.35 m and 1.0 m (above the beam);
  shelving racks are 4 corner posts with shelves above the beam; the cart's low shelf is at 0.25 m.
"""
import math

from world_parts import (box, color, desk, geom_box, geom_cyl, model, office_chair, plant, wall,
                         write_world)

METAL, DARK = color(0.55, 0.57, 0.6), color(0.2, 0.2, 0.22)
TOP_WHITE, TOP_GREY = color(0.9, 0.9, 0.88), color(0.7, 0.72, 0.74)


def lab_bench(x, y, w, d, yaw=0.0, h=0.9):
    """Lab bench: top on 4 thin square legs (lidar sees 4 small dots)."""
    legs = [(geom_box(0.04, 0.04, h - 0.03), (sx * (w / 2 - 0.05), sy * (d / 2 - 0.05), (h - 0.03) / 2), METAL)
            for sx in (-1, 1) for sy in (-1, 1)]
    model("lab_bench", x, y, yaw, [(geom_box(w, d, 0.03), (0, 0, h - 0.015), TOP_WHITE)] + legs)


def stool(x, y):
    """Lab stool: small round base, thin post, round seat at 0.65 m."""
    model("stool", x, y, 0, [(geom_cyl(0.17, 0.03), (0, 0, 0.015), DARK),
                             (geom_cyl(0.025, 0.62), (0, 0, 0.34), METAL),
                             (geom_cyl(0.18, 0.05), (0, 0, 0.65), DARK)])


def fence(x1, y1, x2, y2, spacing=0.6):
    """Safety fence: thin posts plus two rails (0.35 m and 1.0 m) - the lidar sees only the posts."""
    length = math.hypot(x2 - x1, y2 - y1)
    yaw = math.atan2(y2 - y1, x2 - x1)
    n = max(1, int(round(length / spacing)))
    links = [(geom_cyl(0.025, 1.1), (-length / 2 + i * length / n, 0, 0.55), color(0.95, 0.75, 0.1))
             for i in range(n + 1)]
    links += [(geom_box(length, 0.03, 0.03), (0, 0, z), color(0.95, 0.75, 0.1)) for z in (0.35, 1.0)]
    model("fence", (x1 + x2) / 2, (y1 + y2) / 2, yaw, links)


def robot_arm(x, y):
    """Industrial arm on a pedestal (solid, inside the fence)."""
    orange = color(0.95, 0.45, 0.1)
    model("robot_arm", x, y, 0, [(geom_cyl(0.18, 0.8), (0, 0, 0.4), DARK),
                                 (geom_cyl(0.12, 0.3), (0, 0, 0.95), orange),
                                 (geom_box(0.12, 0.12, 0.7), (0.15, 0, 1.3), orange),
                                 (geom_box(0.6, 0.1, 0.1), (0.4, 0, 1.6), orange)])


def shelving_rack(x, y, w=1.8, d=0.5, yaw=0.0):
    """Open shelving: 4 corner posts, shelves at 0.4 / 0.9 / 1.4 m (lowest above the lidar beam)."""
    posts = [(geom_box(0.035, 0.035, 1.8), (sx * (w / 2 - 0.02), sy * (d / 2 - 0.02), 0.9), METAL)
             for sx in (-1, 1) for sy in (-1, 1)]
    shelves = [(geom_box(w, d, 0.02), (0, 0, z), TOP_GREY) for z in (0.4, 0.9, 1.4)]
    model("shelving_rack", x, y, yaw, posts + shelves)


def cart(x, y, yaw=0.0):
    """Mobile equipment cart: 4 thin legs, low shelf at 0.25 m, top at 0.85 m."""
    legs = [(geom_cyl(0.015, 0.85), (sx * 0.42, sy * 0.22, 0.425), METAL) for sx in (-1, 1) for sy in (-1, 1)]
    model("cart", x, y, yaw, legs + [(geom_box(0.9, 0.5, 0.02), (0, 0, 0.25), TOP_GREY),
                                     (geom_box(0.9, 0.5, 0.02), (0, 0, 0.85), TOP_GREY)])


# ---------------- layout ----------------
# outer walls
wall(0, 0, 12, 0); wall(12, 0, 12, 9); wall(12, 9, 0, 9); wall(0, 9, 0, 0)
# partition y=6 with two 1.2 m doorways, and the divider between storage and desk corner
for x1, x2 in [(0, 2.5), (3.7, 8.3), (9.5, 12)]:
    wall(x1, 6, x2, 6)
wall(6, 6, 6, 9)

# main lab: benches along the bottom wall, with stools
lab_bench(1.6, 0.5, 2.4, 0.75)
lab_bench(4.2, 0.5, 2.4, 0.75)
for sx in (1.0, 2.2, 3.6, 4.8):
    stool(sx, 1.25)
# central island bench, stools on its north side
lab_bench(5.6, 3.3, 3.0, 1.2)
for sx in (4.6, 6.6):
    stool(sx, 4.25)
# robot-arm cell (fenced, closed)
fence(9.0, 0.6, 11.6, 0.6); fence(11.6, 0.6, 11.6, 3.6); fence(11.6, 3.6, 9.0, 3.6); fence(9.0, 3.6, 9.0, 0.6)
robot_arm(10.3, 2.1)
# solid furniture
box("tall_cabinet", 0.3, 3.6, 0.4, 1.6, 1.8, (0.45, 0.5, 0.6))
box("tool_cabinet", 11.65, 5.0, 0.5, 1.0, 1.2, (0.7, 0.2, 0.2))
cart(7.8, 4.8)

# storage room (x 0..6, y 6..9): open shelving racks + boxes on the floor
shelving_rack(1.3, 8.65)
shelving_rack(3.6, 8.65)
shelving_rack(5.65, 7.6, w=1.6, yaw=math.pi / 2)
box("storage_box", 0.6, 6.7, 0.6, 0.4, 0.45, (0.65, 0.5, 0.3))
box("storage_box", 4.6, 6.6, 0.5, 0.5, 0.6, (0.65, 0.5, 0.3), yaw=0.3)

# desk corner (x 6..12, y 6..9)
desk(8.0, 8.5, math.pi)
desk(10.4, 8.5, math.pi)
office_chair(8.0, 7.75, math.pi / 2)
office_chair(10.4, 7.75, math.pi / 2)
box("whiteboard", 11.95, 7.4, 0.04, 1.6, 1.2, (0.97, 0.97, 0.97))
plant(6.45, 8.55)

write_world("lab", "lab.sdf", (6, 4.5), (14, 11))
