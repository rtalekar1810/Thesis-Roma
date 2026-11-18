#!/usr/bin/env bash
# Full simulation test, from map building to navigation in a changed room:
#
#   ./full_test.sh            # the lab (default)
#   ./full_test.sh office     # the office
#   CAMERA=none ./full_test.sh lab   # laser only (for comparison)
#
#   1. map building : the robot explores the empty room by itself and learns the map
#                     (laser map + camera furniture map + combined map)
#   2. map quality  : the maps are compared with the true room
#   3. changed room : objects that are NOT in the map are added, a person walks around
#   4. navigation   : the robot drives a tour of goals; after each goal its own position
#                     estimate is compared with its TRUE position in Gazebo
#   5. report       : results/full_<room>_<date>/report.md (+ screenshots, tables)
#
# Takes about 20-30 minutes. Windows open by themselves - just watch, don't close them.
# Ctrl+C here stops the test (then run ./rosbot.sh stop).
set -eo pipefail
DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$DIR"
export WORLD=${1:-lab}
export CAMERA=${CAMERA:-realsense}
export ROBOT_MODEL=${ROBOT_MODEL:-rosbot_xl}
case "$WORLD" in lab|office) ;; *) echo "Use: ./full_test.sh [lab|office]"; exit 1 ;; esac

RUN=$DIR/results/full_${WORLD}_$(date +%Y%m%d_%H%M)
mkdir -p "$RUN"
exec > >(tee -a "$RUN/run.log") 2>&1
say() { echo -e "\n\e[1;36m==== $* ($(date +%H:%M:%S)) ====\e[0m"; }
stamp() { echo "$1: $(date +%H:%M:%S)" >> "$RUN/timing.txt"; }
eval "$(./rosbot.sh worldinfo)"   # ROSBOT_WORLD_NAME, ROSBOT_SPAWN_X/Y and MAP_BASE (same as rosbot.sh uses)
echo "Room: $WORLD   robot: $ROBOT_MODEL   camera: $CAMERA   results: $RUN"
stamp "start"

# ------------------------------------------------------------------ 1. map building
say "1/5 Map building: the robot explores the room by itself"
if ls "${MAP_BASE}"* >/dev/null 2>&1; then          # keep the previous maps of this room
  mkdir -p "$RUN/previous_maps"; cp "${MAP_BASE}"* "$RUN/previous_maps/"
  rm -f "${MAP_BASE}.yaml" "${MAP_BASE}.pgm" "${MAP_BASE}_combined.yaml" "${MAP_BASE}_combined.pgm"
fi
./rosbot.sh map
echo "Exploring ... (the 'Frontier explorer' window shows progress; this takes 5-15 minutes)"
for i in $(seq 1 360); do                            # up to 30 min
  if [ "$CAMERA" = realsense ]; then [ -f "${MAP_BASE}_combined.yaml" ] && break
  else [ -f "${MAP_BASE}.yaml" ] && break; fi
  sleep 5
done
[ -f "${MAP_BASE}.yaml" ] || { echo "Mapping did not finish within 30 min - stopping."; ./rosbot.sh stop; exit 1; }
sleep 5
python3 scripts/screenshot.py RViz "$RUN/mapping_rviz.png" || true
python3 scripts/screenshot.py Gazebo "$RUN/mapping_gazebo.png" || true
cp "${MAP_BASE}"*.yaml "${MAP_BASE}"*.pgm "$RUN/" 2>/dev/null || true
stamp "map saved"

# ------------------------------------------------------------------ 2. map quality
say "2/5 Map quality: comparing the learned maps with the true room"
./rosbot.sh eval | tee "$RUN/eval.txt"
# the comparison pictures (blue = real, purple = mapped correctly, red = mapped wrongly)
for f in $(grep -o '/[^ ]*_vs_truth\.ppm' "$RUN/eval.txt" | sort -u); do
  python3 -c "import sys; from PIL import Image; Image.open(sys.argv[1]).save(sys.argv[2])" "$f" "$RUN/$(basename "${f%.ppm}").png" || true
done
stamp "map evaluated"

# ------------------------------------------------------------------ 3. changed room
say "3/5 Navigation set-up on the learned map"
./rosbot.sh stop
sleep 3
rm -f results/new_objects.json
./rosbot.sh nav
say "    Changing the room: objects that are not in the map + a walking person"
./rosbot.sh obstacles add
./rosbot.sh obstacles move > "$RUN/person.log" 2>&1 &
MOVER=$!
trap 'kill $MOVER 2>/dev/null || true' EXIT
sleep 10
stamp "room changed"

# ------------------------------------------------------------------ 4. navigation tour
say "4/5 Navigation tour (every goal is checked against the true position)"
python3 -W ignore scripts/goal_tour.py --out "$RUN"
cp results/new_objects.json "$RUN/" 2>/dev/null || true
stamp "tour done"

# ------------------------------------------------------------------ 5. report
say "5/5 Report"
kill $MOVER 2>/dev/null || true
python3 scripts/make_report.py "$RUN" "$WORLD" "$ROBOT_MODEL" "$CAMERA"
./rosbot.sh stop
stamp "end"
echo -e "\nDone. Open the report:\n  $RUN/report.md\n"
