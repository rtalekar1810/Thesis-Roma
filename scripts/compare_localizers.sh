#!/usr/bin/env bash
# AMCL vs EKF localizer comparison in the simulated office (same map, same tour, same camera).
#
#   scripts/compare_localizers.sh [OUT_DIR] [REPEATS]      default: results/loc_compare_<date>, 2
#   TESTS="wrongstart" REPS="1" scripts/compare_localizers.sh OUT_DIR   only these (to resume/repeat)
#   LOCS="ukf" scripts/compare_localizers.sh OUT_DIR                     only these localizers (amcl ekf ukf)
#
# For each localizer (amcl, ekf) and each test, the whole stack is started fresh ('rosbot.sh nav'):
#   unchanged   the room as it was mapped
#   objects     6 new objects in the room (chairs, box, bin, 10 cm box, side table)
#   person      a person walking back and forth across the open-plan area
#   wrongstart  the robot is told it starts 1.0 m away from where it really is: (1.0, 0.0), in free
#               space (0.55 m to the nearest obstacle; a told pose inside furniture stops Nav2 from planning)
#   wrongstartB told (-1.0, 0.0): 1.0 m to the other side (0.81 m clearance)
#   wrongstartC told (1.5, 0.0): 1.5 m off, i.e. 3 sigma of the initial uncertainty (0.65 m clearance)
#   kidnap      60 s into the tour the robot is carried back to the start (0, 0, 0 deg) without telling
#               the localizer ("kidnapped robot"): only a global method (camera relocalization) can notice
#   randobj     6 objects at random free places, seed = run number (obstacles.py add-random)
# Localizers: amcl, ekf, ukf, hybrid, hybridorb (= hybrid + ORB camera relocalization, needs TEXTURED=1
# and maps/xl/office_map_orb.npz) (LOCS=...). Tests: TESTS=... (default: the original four)
# Logged: loc_error.csv (estimate vs Gazebo truth, every second), tour.json (the 3 goals),
# cpu.json (first 'unchanged' run of each localizer). Summary: scripts/compare_localizers_report.py
cd "$(dirname "$0")/.." || exit 1
OUT=${1:-results/loc_compare_$(date +%Y%m%d_%H%M)}
REPEATS=${2:-2}
export WORLD=office CAMERA=${CAMERA:-oakd}
source /opt/ros/humble/setup.bash
mkdir -p "$OUT"
log() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$OUT/runs.log"; }

wrong_start() {
  ros2 topic pub -t 3 -r 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {position: {x: ${WRONG_X:-1.0}, y: ${WRONG_Y:-0.0}}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.07]}}" >/dev/null 2>&1
}

moved() {  # did the robot drive at all? (Nav2 sometimes starts with a stale map->odom TF and never moves, F-06)
  python3 -c "
import json, math, sys
rows = json.load(open('$1/tour.json'))
sys.exit(0 if any(math.hypot(r.get('true_x', 0), r.get('true_y', 0)) > 0.5 for r in rows) else 1)" 2>/dev/null
}

run_one() {  # localizer test repeat
  local loc=$1 test=$2 rep=$3 R=$OUT/$1/$2_$3 PERSON=""
  for attempt in 1 2; do
    rm -rf "$R"; mkdir -p "$R"
    log "$loc / $test / run $rep (attempt $attempt): starting the stack"
    ./rosbot.sh stop >/dev/null 2>&1
    local L=$loc O=0
    [ "$loc" = hybridorb ] && { L=hybrid; O=1; }
    if ! LOCALIZER=$L ORB=$O ./rosbot.sh nav > "$R/nav_start.log" 2>&1; then
      mkdir -p "$OUT/failed_starts"; cp "$R/nav_start.log" "$OUT/failed_starts/${loc}_${test}_${rep}_$attempt.log"
      cp results/logs/nav2.log "$OUT/failed_starts/${loc}_${test}_${rep}_${attempt}_nav2.log" 2>/dev/null
      log "  stack did not start (log: $OUT/failed_starts/)"; continue
    fi
    touch "$R/.running"
    python3 scripts/loc_error_logger.py --out "$R/loc_error.csv" --world office --stop-file "$R/.running" > "$R/loc_error_logger.log" 2>&1 &
    local LOGGER=$!
    case $test in
      objects)    ./rosbot.sh obstacles add > "$R/objects.log" 2>&1 ;;
      randobj)    ./rosbot.sh obstacles add-random --seed "$rep" > "$R/objects.log" 2>&1
                  cp results/random_scene.json "$R/" 2>/dev/null ;;
      person)     ./rosbot.sh obstacles move > "$R/person.log" 2>&1 & PERSON=$!; sleep 5 ;;
      wrongstart) wrong_start; sleep 3 ;;
      wrongstartB) WRONG_X=-1.0 WRONG_Y=0.0 wrong_start; sleep 3 ;;
      wrongstartC) WRONG_X=1.5 WRONG_Y=0.0 wrong_start; sleep 3 ;;
      kidnap)     ( sleep "${KIDNAP_AFTER:-60}"; ./rosbot.sh obstacles kidnap 0 0 0 ) > "$R/kidnap.log" 2>&1 & ;;
    esac
    local CPU=""
    if [ "$test" = unchanged ] && [ "$rep" = 1 ]; then
      python3 scripts/cpu_profile.py --seconds 120 --out "$R/cpu.json" --label "$loc" > "$R/cpu.txt" 2>&1 & CPU=$!
    fi
    python3 scripts/goal_tour.py --out "$R" --timeout 180 > "$R/tour.log" 2>&1
    [ -n "$CPU" ] && wait "$CPU"
    [ -n "$PERSON" ] && kill "$PERSON" 2>/dev/null
    rm -f "$R/.running"; wait "$LOGGER" 2>/dev/null
    cp results/new_objects.json "$R/" 2>/dev/null
    [ "$loc" != amcl ] && cp "results/logs/$L.log" "$R/localizer.log" 2>/dev/null
    [ "$O" = 1 ] && cp results/logs/orb.log "$R/orb.log" 2>/dev/null
    grep -E "really arrived" "$R/tour.log" | sed 's/^/    /' | tee -a "$OUT/runs.log"
    if moved "$R" || [[ "$test" == wrongstart* || "$test" == kidnap ]]; then return 0; fi   # wrong start: not moving can be the result
    log "  the robot never moved (stale TF at start, F-06): repeating"
  done
  log "  $loc / $test / run $rep FAILED twice"
}

log "Localizer comparison (${LOCS:-amcl ekf}) -> $OUT (camera $CAMERA, $REPEATS runs per test)"
for rep in ${REPS:-$(seq 1 "$REPEATS")}; do
  for test in ${TESTS:-unchanged objects person wrongstart}; do
    for loc in ${LOCS:-amcl ekf}; do
      run_one "$loc" "$test" "$rep"
    done
  done
done
./rosbot.sh stop >/dev/null 2>&1
python3 scripts/compare_localizers_report.py "$OUT" | tee -a "$OUT/runs.log"
log "ALL DONE"
