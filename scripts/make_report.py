#!/usr/bin/env python3
"""Write report.md for one full test run (called by full_test.sh).

  make_report.py <run folder> <world> <robot model> <camera>
Reads from the run folder: eval.txt, tour.json, new_objects.json, timing.txt and the screenshots.
"""
import glob
import json
import math
import os
import sys

run, world, robot, camera = sys.argv[1:5]


def read(name):
    p = os.path.join(run, name)
    return open(p).read() if os.path.exists(p) else ""


def img(name, caption):
    return f"![{caption}]({name})\n*{caption}*\n" if os.path.exists(os.path.join(run, name)) else ""


REAL = world == "real"
lines = [f"# Full test: {'real robot' if REAL else world + ' room'}", "",
         f"Robot: **{robot}**, camera: **{camera}**, run folder: `{os.path.basename(run)}`", ""]
if REAL:
    lines += ["Steps: 1. the robot was driven through the room to learn the map; tape crosses were put on the floor "
              "at a few spots (their map position was recorded) · 2. the maps were saved · "
              "3. objects that were not there during mapping were added (if any) · "
              "4. the robot drove to every tape mark; after each goal the distance of its centre from the cross "
              "was measured with a tape measure = its true position.", ""]
    ch = read("changes.txt").strip()
    if ch:
        lines += [ch, ""]
else:
    lines += ["Steps: 1. the robot learns the map by itself · 2. the map is scored against the real room · "
              "3. objects that are not in the map are added and a person walks around · "
              "4. the robot drives a tour of goals; after each goal its estimate is compared with its true position.", ""]

timing = read("timing.txt").strip()
if timing:
    lines += ["## Timing", "", "```", timing, "```", ""]

lines += ["## 1. Map building", ""]
lines += [img("mapping_rviz.png", "RViz at the end of mapping"), img("mapping_gazebo.png", "Gazebo at the end of mapping")]

if REAL:
    lines += ["## 2. The saved maps", "",
              "(There is no exact plan of a real room, so the maps are not scored automatically; "
              "compare them with the room by eye or with a measured floor plan.)", ""]
    for name, cap in (("learned_map.png", "Laser map"), ("learned_map_furniture.png", "Camera furniture map"),
                      ("learned_map_combined.png", "Combined map (laser + camera)")):
        lines.append(img(name, cap))
    marks = json.loads(read("marks.json") or "[]")
    if marks:
        lines += ["Tape marks (map positions recorded while mapping):", "", "| Mark | x | y | heading |", "|---|---|---|---|"]
        lines += [f"| {m['name']} | {m['x']:.2f} | {m['y']:.2f} | {math.degrees(m['yaw']):.0f}° |" for m in marks]
        lines.append("")
lines += [] if REAL else ["## 2. Map quality (compared with the real room)", ""]
ev = "" if REAL else read("eval.txt")
lines += (["```", ev.strip(), "```", ""] if ev else ([] if REAL else ["(no evaluation output)", ""]))
for f in sorted(glob.glob(os.path.join(run, "*_vs_truth.png"))):
    lines.append(img(os.path.basename(f), os.path.basename(f).replace("_", " ").replace(".png", "")))

lines += ["## 3. Navigation in the changed room", ""]
tour = json.loads(read("tour.json") or "[]")
if tour:
    lines += ["| # | Goal | Nav2 said | " + ("Measured position" if REAL else "True position") + " " + "| Robot's estimate | Localization error | Really arrived (≤ 0.3 m) | Time |",
              "|---|---|---|---|---|---|---|---|"]
    for r in tour:
        if "true_x" in r:
            lines.append(f"| {r['goal']} | {r['name']} ({r['goal_x']}, {r['goal_y']}) | {r['nav2']} | "
                         f"({r['true_x']:.2f}, {r['true_y']:.2f}) | ({r['est_x']:.2f}, {r['est_y']:.2f}) | "
                         f"**{r['loc_error_m']:.2f} m** | {'yes' if r['really_arrived'] else '**no**'} "
                         f"({r['true_dist_to_goal_m']:.2f} m away) | {r['seconds']:.0f} s |")
        else:
            lines.append(f"| {r['goal']} | {r['name']} | {r['nav2']} | – | – | – | – | {r['seconds']:.0f} s |")
    errs = [r["loc_error_m"] for r in tour if "loc_error_m" in r]
    arrived = sum(1 for r in tour if r.get("really_arrived"))
    claimed = sum(1 for r in tour if r["nav2"] == "SUCCEEDED")
    lines += ["", f"**Summary:** really arrived at {arrived} of {len(tour)} goals (Nav2 claimed {claimed}); "
              + (f"localization error max {max(errs):.2f} m, mean {sum(errs) / len(errs):.2f} m." if errs else ""), ""]
    for r in tour:
        lines.append(img(f"goal{r['goal']}_rviz.png", f"Goal {r['goal']} ({r['name']}): RViz"))
        lines.append(img(f"goal{r['goal']}_gazebo.png", f"Goal {r['goal']} ({r['name']}): Gazebo"))
else:
    lines += ["(no tour results)", ""]

lines += ["## 4. Objects detected that are not in the map", ""]
det = json.loads(read("new_objects.json") or "{}")
if det:
    lines += [f"{det.get('static_count', 0)} still objects, {det.get('moving_count', 0)} moving objects.", ""]
    objs = det.get("objects", [])
    if objs:
        keys = [k for k in ("id", "type", "x", "y", "size_m", "detections") if k in objs[0]]
        lines += ["| " + " | ".join(keys) + " |", "|" + "---|" * len(keys)]
        for o in objs:
            lines.append("| " + " | ".join(str(round(o[k], 2) if isinstance(o[k], float) else o[k]) for k in keys) + " |")
    lines.append("")
else:
    lines += ["(no detector output)", ""]

open(os.path.join(run, "report.md"), "w").write("\n".join(lines) + "\n")
print(os.path.join(run, "report.md"))
