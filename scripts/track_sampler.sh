#!/usr/bin/env bash
# Moving-object test helper (simulation). Every 10 s writes one line to <run>/samples.jsonl:
# the walking person's and the robot's TRUE positions (Gazebo, map frame) and what the
# new-object detector reports (results/new_objects.json). RViz screenshot every 40 s.
# Runs while <run>/.running exists:   touch R/.running; scripts/track_sampler.sh R &; ...; rm R/.running
#   SPAWN_X/SPAWN_Y: the room's spawn point (map frame = world - spawn), default office (4, 5)
R=$1
DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$DIR" || exit 1
SX=${SPAWN_X:-4.0}; SY=${SPAWN_Y:-5.0}
pose() { ign model -m "$1" -p 2>/dev/null | grep -m1 -E '^\s*\[[-0-9.e+]+ [-0-9.e+]+ [-0-9.e+]+\]' | tr -d '[]'; }
n=0
while [ -f "$R/.running" ]; do
  sleep 10; n=$((n + 10))
  python3 - "$n" "$(pose test_person_mover)" "$(pose rosbot)" "$SX" "$SY" >> "$R/samples.jsonl" <<'EOF'
import json, sys
t, p, b, sx, sy = int(sys.argv[1]), sys.argv[2].split(), sys.argv[3].split(), float(sys.argv[4]), float(sys.argv[5])
try:
    d = json.load(open("results/new_objects.json"))
except Exception:
    d = {"objects": [], "moving_count": 0}
f = lambda v: [round(float(v[0]) - sx, 2), round(float(v[1]) - sy, 2)] if v else [None, None]
print(json.dumps(dict(
    t=t, person=f(p), robot=f(b),
    moving_now=[(o["id"], o["x"], o["y"]) for o in d["objects"] if o["type"] == "moving" and o.get("currently_tracked")],
    static=[(o["id"], o["x"], o["y"]) for o in d["objects"] if o["type"] == "static"],
    moving_total=d.get("moving_count", 0))))
EOF
  [ $((n % 40)) -eq 0 ] && python3 scripts/screenshot.py RViz "$R/rviz_${n}s.png" >/dev/null
done
