#!/usr/bin/env bash
# Full test on the REAL ROSbot XL, from map building to navigation (the counterpart of full_test.sh).
#
#   ./robot_test.sh                 # laser + camera
#   CAMERA=none ./robot_test.sh     # laser only (for comparison)
#   ./robot_test.sh --nav-only      # keep the saved map and marks, only repeat the navigation part
#
# It is GUIDED: it tells you what to do and waits for Enter. Someone must stay next to the robot
# with the emergency stop in reach the whole time.
#
#   1. map building : you drive the robot slowly through the room; at 3-5 spots you put a tape cross
#                     on the floor under the robot (the first one is 'start') -> the true positions
#   2. map saving   : laser map + camera furniture map + combined map
#   3. changing     : (optional) you put objects in the room that are not in the map
#   4. navigation   : the robot drives to every tape mark and back to 'start'; after each goal you
#                     measure in cm how far its centre is from the cross
#   5. report       : results/robot_<date>/report.md
set -eo pipefail
DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$DIR"
export TARGET=robot
export CAMERA=${CAMERA:-realsense}
NAV_ONLY=0; [ "${1:-}" = "--nav-only" ] && NAV_ONLY=1
MAPS=$DIR/maps/robot
RS="./rosbot.sh"

RUN=$DIR/results/robot_$(date +%Y%m%d_%H%M)
mkdir -p "$RUN"
exec > >(tee -a "$RUN/run.log") 2>&1
say() { echo -e "\n\e[1;36m==== $* ($(date +%H:%M:%S)) ====\e[0m"; }
stamp() { echo "$1: $(date +%H:%M:%S)" >> "$RUN/timing.txt"; }
ask() { echo; read -r -p "$(echo -e "\e[1;33m>> $1\e[0m ")" REPLY </dev/tty; }
checkpoint() {  # pre-flight check; on FAIL the person decides
  if ! $RS check; then
    ask "The check has FAIL lines (see above). Fix them and type 'r' to re-check, 'c' to continue anyway, or Enter to stop:"
    case "$REPLY" in r) checkpoint ;; c) ;; *) $RS stop; exit 1 ;; esac
  fi
}
trap 'echo; echo "Stopped. Run: TARGET=robot ./rosbot.sh stop  (stops the robot stack too)"' INT
echo "Real ROSbot XL   camera: $CAMERA   results: $RUN"
stamp "start"

say "0/5 Before we start"
cat <<EOF
  - Laptop on the robot's Wi-Fi, robot switched on, battery charged.
  - Emergency stop in reach of a second person (or you) at all times.
  - Masking tape and a tape measure ready.
  - Camera/laser positions in robot/robot.env measured? (CAM_MEASURED=$(. robot/robot.env; echo "$CAM_MEASURED"))
EOF
ask "Enter to connect to the robot:"
$RS sync

if [ $NAV_ONLY = 0 ]; then
  # ---------------------------------------------------------------- 1. map building
  say "1/5 Map building"
  if ls "$MAPS"/learned_map* "$MAPS"/marks.json >/dev/null 2>&1; then
    mkdir -p "$RUN/previous_maps"; cp "$MAPS"/* "$RUN/previous_maps/" 2>/dev/null || true
    rm -f "$MAPS"/marks.json
  fi
  $RS map
  checkpoint
  $RS teleop
  $RS marks
  cat <<EOF

  Two new windows: 'Teleop ROBOT' (drive) and 'Tape marks'.
   1. FIRST, before driving: put a tape cross under the robot's centre, one arm pointing the way
      it faces. In 'Tape marks' type  start  + Enter.
   2. Drive SLOWLY (click into the Teleop window; i = forward, j/l = turn, k = stop) through the
      whole room, so the walls and furniture appear in RViz. Go round the furniture.
   3. At 3-5 interesting spots (e.g. between furniture, near a door, a far corner): stop, put a tape
      cross under the robot (arm in its heading), type a name in 'Tape marks' + Enter.
   4. Drive back near 'start'. Press Enter (empty name) in 'Tape marks' to finish it.
EOF
  ask "When the map in RViz looks complete and the marks are recorded, press Enter to save:"
  stamp "mapping done"
  python3 scripts/robot_marks.py list --file "$MAPS/marks.json"
  python3 scripts/screenshot.py RViz "$RUN/mapping_rviz.png" || true

  # ---------------------------------------------------------------- 2. map saving
  say "2/5 Saving the map"
  $RS save
  stamp "map saved"
else
  say "1-2/5 Using the saved map and marks (--nav-only)"
  [ -f "$MAPS/map.yaml" ] && [ -f "$MAPS/marks.json" ] || { echo "No saved map/marks in $MAPS: run without --nav-only first."; exit 1; }
  python3 scripts/robot_marks.py list --file "$MAPS/marks.json"
fi
cp "$MAPS"/*.yaml "$MAPS"/*.pgm "$MAPS"/marks.json "$RUN/" 2>/dev/null || true
for f in "$RUN"/learned_map*.pgm; do   # picture of each map for the report
  [ -f "$f" ] && python3 -c "import sys; from PIL import Image; Image.open(sys.argv[1]).save(sys.argv[2])" "$f" "${f%.pgm}.png" || true
done

# ------------------------------------------------------------------ 3. changing the room
say "3/5 Navigation set-up"
$RS stop
sleep 3
rm -f results/new_objects.json
$RS nav
ask "Put the robot on the 'start' cross (centre on the cross, facing along the arm). Enter when done:"
$RS initpose start
sleep 3
checkpoint
ask "OPTIONAL: now put objects in the room that were NOT there while mapping (a box, a chair, a bag), and write down where. Describe them here (or just Enter):"
echo "Objects added: ${REPLY:-none}" > "$RUN/changes.txt"
stamp "room changed"

# ------------------------------------------------------------------ 4. navigation tour
say "4/5 Navigation tour: the robot drives to every tape mark, then back to 'start'"
USE_SIM_TIME=false python3 -W ignore scripts/goal_tour.py --out "$RUN" --marks "$MAPS/marks.json"
cp results/new_objects.json "$RUN/" 2>/dev/null || true
stamp "tour done"

# ------------------------------------------------------------------ 5. report
say "5/5 Report"
python3 scripts/make_report.py "$RUN" real rosbot_xl "$CAMERA"
ask "Enter to stop the robot stack (or Ctrl+C to keep it running):"
$RS stop
stamp "end"
echo -e "\nDone. Open the report:\n  $RUN/report.md\n"
