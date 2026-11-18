#!/usr/bin/env python3
"""Generate worlds/office.sdf: a 14 m x 10 m office for the ROSbot.

Layout (world frame, metres; the robot spawns at (4, 5) facing +x):

  y=10 +---------------------------------+-----------------+
       | kitchen  fridge  water          |  MEETING ROOM   |
       |                                 |  conf. table    |
       |   [desk][desk][desk]            D  + 6 chairs      |
       |   [desk][desk][desk]            |                 |
       |                                 +-----------------+
       | shelf        open-plan  ROBOT   D  PRINT ROOM      |
       |                                 |                 |
       |   [desk][desk][desk]            +-----------------+
       |   [desk][desk][desk]            D  MANAGER OFFICE  |
       | plant                     plant |  desk, cabinet  |
  y=0  +---------------------------------+-----------------+
      x=0                               x=9               x=14
  D = 1.1 m doorway
"""
import math

from world_parts import box, color, conference_table, desk, geom_cyl, model, office_chair, plant, wall, write_world

# ---------------- layout ----------------
# outer walls
wall(0, 0, 14, 0); wall(14, 0, 14, 10); wall(14, 10, 0, 10); wall(0, 10, 0, 0)
# partition x=9 with three 1.1 m doorways
for y1, y2 in [(0, 1.2), (2.3, 4.45), (5.55, 7.45), (8.55, 10)]:
    wall(9, y1, 9, y2)
# room dividers
wall(9, 3.5, 14, 3.5); wall(9, 6.5, 14, 6.5)

# open plan: two back-to-back desk clusters with chairs
for cx in (2.2, 3.6, 5.0):
    desk(cx, 6.55, 0)              # faces south
    desk(cx, 7.25, math.pi)        # faces north
    office_chair(cx, 5.9, math.pi / 2)
    office_chair(cx, 7.95, -math.pi / 2)
    desk(cx, 3.45, math.pi)
    desk(cx, 2.75, 0)
    office_chair(cx, 4.1, -math.pi / 2)
    office_chair(cx, 2.1, math.pi / 2)

# kitchenette along the top wall
box("counter", 1.7, 9.55, 3.0, 0.6, 0.9, (0.85, 0.85, 0.88))
box("fridge", 3.75, 9.5, 0.7, 0.7, 1.8, (0.95, 0.95, 0.97))
model("water_dispenser", 4.6, 9.7, 0, [(geom_cyl(0.15, 1.2), (0, 0, 0.6), color(0.6, 0.75, 0.95))])
# bookshelf on the left wall, plants
box("bookshelf", 0.27, 5.0, 0.38, 2.0, 1.8, (0.5, 0.35, 0.2))
plant(0.5, 0.5); plant(8.5, 0.5); plant(8.5, 9.4)

# manager office (bottom right)
desk(12.8, 1.75, math.pi / 2, w=1.6, d=0.8)
office_chair(13.6, 1.75, math.pi)
office_chair(11.9, 1.4, 0)
box("cabinet", 10.0, 0.4, 1.0, 0.5, 1.2, (0.6, 0.6, 0.65))
plant(13.6, 3.1)

# print / copy room (middle right)
box("printer", 13.55, 4.2, 0.6, 0.6, 1.0, (0.85, 0.85, 0.85))
desk(11.5, 6.05, 0, w=1.2)
office_chair(11.5, 5.4, math.pi / 2)
box("paper_shelf", 13.7, 5.8, 0.4, 0.9, 1.6, (0.5, 0.5, 0.55))

# meeting room (top right)
conference_table(11.75, 8.25)
for cx in (10.75, 11.75, 12.75):
    office_chair(cx, 7.3, math.pi / 2)
    office_chair(cx, 9.2, -math.pi / 2)
box("tv", 13.9, 8.25, 0.06, 1.4, 0.8, (0.05, 0.05, 0.05))


write_world("office", "office.sdf", (7, 5), (16, 12))
