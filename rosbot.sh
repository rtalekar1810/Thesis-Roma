#!/usr/bin/env bash
# ROSbot map-learning + dynamic-obstacle navigation test.
#
# PHASE 1 - learn the map (robot starts with no map)
#   ./rosbot.sh map              sim + SLAM + Nav2 + RViz + autonomous frontier exploration;
#                                saves the map to maps/learned_map.{yaml,pgm} when done.
#                                With the RealSense (default) it also builds a 3D furniture map and
#                                saves maps/<name>_furniture + the merged maps/<name>_combined
#   ./rosbot.sh map --manual     same, but no explorer: drive it yourself ('./rosbot.sh teleop'),
#                                then run './rosbot.sh save'
#   ./rosbot.sh save             save the current SLAM map (+ furniture map + merged map)
#
# PHASE 2 - navigate on the learned map with new objects
#   ./rosbot.sh nav              sim + Nav2 on the learned map + RViz + new-object detector
#                                (uses the merged lidar+camera map when it exists)
#   ./rosbot.sh obstacles add    spawn chairs / cabinet / bin   (see scripts/obstacles.py)
#   ./rosbot.sh obstacles move   a 'person' walks back and forth across the route
#   ./rosbot.sh obstacles clear  remove all test objects
#   ./rosbot.sh goto X Y [YAW]   send the robot to point B (learned-map coordinates)
#
# Other
#   WORLD=office ./rosbot.sh eval   score the learned office maps against the true geometry
#   ./rosbot.sh rviz             (re)open RViz (RVIZ_CFG=config/video.rviz: whole-office view for recordings)
#   ./rosbot.sh real-camera      start a REAL camera on this computer (launch/oakd.launch.py or realsense_d435.launch.py)
#   ./rosbot.sh teleop           keyboard driving window
#   ./rosbot.sh stop             stop everything
#
# Worlds: prefix any command with WORLD=office to use the office (default WORLD=husarion), e.g.
#   WORLD=office ./rosbot.sh map      WORLD=office ./rosbot.sh nav      WORLD=office ./rosbot.sh obstacles add
#
# Camera: CAMERA=oakd (default: Luxonis OAK-D stereo camera, used for costmaps, furniture mapping and
#   object detection), CAMERA=realsense (Intel RealSense D435, the camera of the runs logged up to
#   Step 4.45) or CAMERA=none (lidar only, the original setup).
#
# Real robot: prefix with TARGET=robot to run on the real ROSbot XL instead of Gazebo, e.g.
#   TARGET=robot ./rosbot.sh check     TARGET=robot ./rosbot.sh map     TARGET=robot ./rosbot.sh nav
#   (settings in robot/robot.env, guide in robot/README.md; 'TARGET=robot ./rosbot.sh' lists the commands)
#
# Coordinates: the learned map's origin (0,0) is where the robot spawns, facing +x.

DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROS_SETUP=/opt/ros/humble/setup.bash
WS_SETUP=$HOME/rosbot_ws/install/setup.bash
NAV2_PARAMS=${NAV2_PARAMS:-$DIR/config/nav2_params.yaml}  # override to test other Nav2 configs
SLAM_PARAMS=$DIR/config/slam_params.yaml
RVIZ_CFG=${RVIZ_CFG:-$DIR/config/rosbot.rviz}   # RVIZ_CFG=$DIR/config/video.rviz: whole office, for recordings
LOG_DIR=$DIR/results/logs

log() { echo -e "\e[1;32m[rosbot]\e[0m $*"; }
die() { echo -e "\e[1;31m[rosbot] $*\e[0m" >&2; exit 1; }

# Target: TARGET=sim (default, Gazebo simulation) or TARGET=robot (the real ROSbot XL, see robot/README.md)
TARGET=${TARGET:-sim}
# Localization on a saved map: amcl (particle filter, default) or ekf (scripts/ekf_localizer.py, for comparison)
LOCALIZER=${LOCALIZER:-amcl}
case "$LOCALIZER" in amcl|ekf) ;; *) die "Unknown LOCALIZER='$LOCALIZER' (use amcl or ekf)" ;; esac
case "$TARGET" in
  sim)   SIM_TIME=true ;;
  robot) SIM_TIME=false ;;
  *) die "Unknown TARGET='$TARGET' (use sim or robot)" ;;
esac
export USE_SIM_TIME=$SIM_TIME   # read by frontier_explorer.py and new_object_detector.py

# World selection: WORLD=husarion (default), WORLD=office or WORLD=lab
WORLD=${WORLD:-husarion}
case "$WORLD" in
  husarion) GZ_WORLD_ARG="";                               WORLD_NAME=husarion_world
            SPAWN_X=-1.0; SPAWN_Y=-2.0; MAP_BASE=$DIR/maps/learned_map; GOAL_HINT="9 -5" ;;
  office)   GZ_WORLD_ARG="gz_world:=$DIR/worlds/office.sdf"; WORLD_NAME=office
            SPAWN_X=4.0;  SPAWN_Y=5.0;  MAP_BASE=$DIR/maps/office_map;  GOAL_HINT="5.8 3.0" ;;
  lab)      GZ_WORLD_ARG="gz_world:=$DIR/worlds/lab.sdf"; WORLD_NAME=lab     # scripts/make_lab_world.py
            SPAWN_X=2.0;  SPAWN_Y=2.6;  MAP_BASE=$DIR/maps/lab_map;     GOAL_HINT="7.0 4.4" ;;
  *) die "Unknown WORLD='$WORLD' (use husarion, office or lab)" ;;
esac
export ROSBOT_WORLD_NAME=$WORLD_NAME ROSBOT_SPAWN_X=$SPAWN_X ROSBOT_SPAWN_Y=$SPAWN_Y

# Camera selection: CAMERA=oakd (default), realsense or none
CAMERA=${CAMERA:-oakd}
case "$CAMERA" in
  oakd|realsense)
             ROBOT_ARGS="config_dir:=$DIR/robot_config configuration:=custom"  # OAK-D = CAM11, D435 = CAM02
             # overlay/: Husarion's camera models at 640x400 / 640x480 @ 15 Hz (like the real cameras in
             # launch/), instead of 1280x720 @ 30 Hz, which floods ROS and starves SLAM in simulation
             SIM_ENV="export AMENT_PREFIX_PATH=$DIR/overlay:\$AMENT_PREFIX_PATH;" ;;
  none)      ROBOT_ARGS=""; NAV2_PARAMS=$DIR/config/nav2_params_lidar.yaml ;;
  *) die "Unknown CAMERA='$CAMERA' (use oakd, realsense or none)" ;;
esac
# Depth image topics (depth_obstacles.py turns them into /camera/obstacles, /camera/clearing, /camera/points;
# everything after that is the same for both cameras). Minimum range: OAK-D 0.35 m (400P, no extended
# disparity), D435 0.28 m.
case "$CAMERA" in
  oakd) DEPTH_ARGS="-p depth_topic:=/camera/stereo/image_raw -p info_topic:=/camera/stereo/camera_info -p min_range:=0.35" ;;
  *)    DEPTH_ARGS="-p depth_topic:=/camera/depth/image_rect_raw -p info_topic:=/camera/depth/camera_info -p min_range:=0.28" ;;
esac
# Robot model (simulation): ROBOT_MODEL=rosbot_xl (default) = the real robot: ROSbot XL, RPLIDAR A2M12,
#   D435 at the position in robot/robot.env, and the real robot's Nav2 + SLAM settings
#   (scripts/make_sim_config.py derives config/sim_xl/ from them on every start).
# ROBOT_MODEL=rosbot = the earlier simulation (ROSbot, RPLIDAR S2, config/nav2_params*.yaml), to
#   reproduce the results logged in docs/thesis_log.md up to Step 4.23.
ROBOT_MODEL=${ROBOT_MODEL:-rosbot_xl}
NAV2_MAP_PARAMS=$DIR/config/nav2_params_lidar.yaml   # Nav2 while mapping (lidar-only costmaps)
case "$ROBOT_MODEL" in
  rosbot_xl)
    ROBOT_ARGS="config_dir:=$DIR/$([ "$CAMERA" != none ] && echo robot_config || echo robot_config_lidar) configuration:=custom"
    NAV2_PARAMS=$DIR/config/sim_xl/nav2_params$([ "$CAMERA" != none ] || echo _lidar).yaml
    NAV2_MAP_PARAMS=$DIR/config/sim_xl/nav2_params_lidar.yaml
    SLAM_PARAMS=$DIR/config/sim_xl/slam_params.yaml
    MAP_BASE=$DIR/maps/xl/$(basename "$MAP_BASE"); mkdir -p "$DIR/maps/xl" ;;   # keep the ROSbot maps
  rosbot) [ "$CAMERA" = oakd ] && die "ROBOT_MODEL=rosbot (the earlier simulation) has only CAMERA=realsense or none" ;;
  *) die "Unknown ROBOT_MODEL='$ROBOT_MODEL' (use rosbot_xl or rosbot)" ;;
esac
SELF="TARGET=$TARGET ROBOT_MODEL=$ROBOT_MODEL WORLD=$WORLD CAMERA=$CAMERA bash $DIR/rosbot.sh"  # for commands run inside other windows
PY="python3 -W ignore"

# VS Code (snap) leaks env vars that break RViz and force software rendering
clean_snap_env() {
  [ -n "${XDG_DATA_DIRS_VSCODE_SNAP_ORIG:-}" ] && export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
  [ -n "${XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG:-}" ] && export XDG_CONFIG_DIRS="$XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG"
  unset GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE GIO_MODULE_DIR GIO_LAUNCHED_DESKTOP_FILE \
        GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR LOCPATH GSETTINGS_SCHEMA_DIR
  for v in $(compgen -e | grep -E '^SNAP'); do unset "$v"; done
}

stop_all() {
  log "Stopping simulation, SLAM, Nav2, RViz and test scripts..."
  killall -9 ruby ign-gazebo-gui ign gazebo-server gzserver gzclient rviz2 \
    component_container_isolated async_slam_toolbox_node teleop_twist_keyboard \
    controller_server planner_server bt_navigator behavior_server smoother_server \
    waypoint_follower velocity_smoother lifecycle_manager 2>/dev/null || true
  pkill -9 -f "ros2 launch (rosbot_gazebo|nav2_bringup|slam_toolbox)" 2>/dev/null || true
  pkill -9 -f "ign gazebo" 2>/dev/null || true
  # sim helpers (bridges republish /clock: a leftover one makes Nav2 see time jumping back)
  killall -9 parameter_bridge robot_state_publisher ekf_node joy_node joy2twist \
    scan_to_scan_filter_chain ros2_control_node 2>/dev/null || true
  pkill -9 -f "/opt/ros/humble/lib/(ros_gz_bridge|controller_manager|laser_filters)/" 2>/dev/null || true
  pkill -9 -f "rosbot_ws/install/.*/lib/" 2>/dev/null || true
  pkill -9 -f "scripts/(frontier_explorer|new_object_detector|obstacles|depth_obstacles|furniture_mapper|ekf_localizer).py" 2>/dev/null || true
  # the windows opened by open_term wait for Enter after their program ends: close them too
  pkill -f "\[exited\] press Enter to close" 2>/dev/null || true
  ros2 daemon stop >/dev/null 2>&1 || true
}

# Open a terminal window; output is also logged to results/logs/<name>.log
open_term() {
  local name=$1 title=$2 cmd=$3
  mkdir -p "$LOG_DIR"
  gnome-terminal --title="$title" -- bash -c \
    "source $ROS_SETUP; source $WS_SETUP; echo -e '\e[1m== $title ==\e[0m'; ($cmd) 2>&1 | tee $LOG_DIR/$name.log; echo; echo '[exited] press Enter to close'; read"
}

wait_for() {  # wait_for <description> <timeout_s> <command...>
  local desc=$1 timeout=$2; shift 2
  log "Waiting for $desc..."
  local start=$SECONDS
  until "$@" >/dev/null 2>&1; do
    (( SECONDS - start > timeout )) && die "Timed out waiting for $desc (see $LOG_DIR/)"
    sleep 2
  done
  log "$desc: OK"
}

tf_ok() { timeout 6 ros2 run tf2_ros tf2_echo "$1" "$2" 2>&1 | grep -q Translation; }
lifecycle_active() { timeout 10 ros2 lifecycle get "$1" 2>/dev/null | grep -q '^active'; }

start_sim() {
  stop_all
  rm -rf ~/.ignition/gazebo/log* ~/.gz/ 2>/dev/null || true
  sleep 2
  if [ "$ROBOT_MODEL" = rosbot_xl ]; then
    $PY "$DIR/scripts/make_sim_config.py" || die "make_sim_config.py failed"
  fi
  log "Launching Gazebo simulation (robot: $ROBOT_MODEL, world: $WORLD, camera: $CAMERA)..."
  open_term sim "1: Gazebo simulation" "$SIM_ENV ros2 launch rosbot_gazebo simulation.launch.py robot_model:=$ROBOT_MODEL $GZ_WORLD_ARG x:=$SPAWN_X y:=$SPAWN_Y rviz:=False $ROBOT_ARGS"
  wait_for "/clock (sim running)" 120 timeout 5 ros2 topic echo /clock --once
  wait_for "odom -> base_link TF" 60 tf_ok odom base_link
  if [ "$CAMERA" != none ]; then
    open_term depth "Camera ($CAMERA) -> obstacle clouds" "$PY $DIR/scripts/depth_obstacles.py --ros-args -p use_sim_time:=$SIM_TIME $DEPTH_ARGS"
    wait_for "camera obstacle clouds" 60 timeout 5 ros2 topic echo /camera/points --once --field width
  fi
}

set_initial_pose() {  # x y
  local POSE="{header: {frame_id: map}, pose: {pose: {position: {x: $1, y: $2}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.07]}}"
  log "Setting initial pose to ($1, $2)..."
  for attempt in 1 2 3 4 5; do
    timeout 10 ros2 topic pub -t 2 -r 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "$POSE" >/dev/null 2>&1
    tf_ok map base_link && { log "Localized."; return 0; }
    log "  not accepted yet, retrying ($attempt/5)..."
  done
  log "Could not confirm pose; use '2D Pose Estimate' in RViz."
}

cmd_map() {
  local manual=0; [ "${1:-}" = "--manual" ] && manual=1
  start_sim
  log "Launching SLAM (slam_toolbox)..."
  open_term slam "2: SLAM (slam_toolbox)" \
    "ros2 launch slam_toolbox online_async_launch.py use_sim_time:=$SIM_TIME slam_params_file:=$SLAM_PARAMS"
  wait_for "SLAM map -> odom TF" 60 tf_ok map odom
  if [ "$CAMERA" != none ]; then
    log "Launching camera furniture mapper (3D voxels -> ${MAP_BASE}_furniture)..."
    open_term furniture "3D furniture mapper" "$PY $DIR/scripts/furniture_mapper.py --ros-args -p use_sim_time:=$SIM_TIME -p save_path:=${MAP_BASE}_furniture -p autosave_s:=30.0"
  fi
  log "Launching Nav2 (navigation only, map comes from SLAM)..."
  # Mapping drives on the lidar-only costmaps (the robot explores open space; the camera's job here is
  # the furniture map). With slam_toolbox's map->odom, the camera costmap layers made the controller's
  # TF go stale in simulation. Camera costmaps are used in the 'nav' phase.
  open_term nav2 "3: Nav2" "ros2 launch nav2_bringup navigation_launch.py use_sim_time:=$SIM_TIME params_file:=$NAV2_MAP_PARAMS"
  wait_for "Nav2 navigation active" 90 lifecycle_active /bt_navigator
  open_term rviz "4: RViz2" "rviz2 -d $RVIZ_CFG --ros-args -p use_sim_time:=$SIM_TIME"
  mkdir -p "$DIR/maps"
  if [ $manual = 1 ]; then
    log "Manual mapping: run '$0 teleop' to drive, then '$0 save'."
  else
    log "Starting autonomous frontier exploration..."
    open_term explorer "5: Frontier explorer" "python3 $DIR/scripts/frontier_explorer.py --save $MAP_BASE && $SELF save"
    log "Exploring. When the explorer window says 'Phase 1 done', the map is saved to $MAP_BASE.yaml"
    [ "$CAMERA" != none ] && log "  ... plus ${MAP_BASE}_furniture.yaml and the merged ${MAP_BASE}_combined.yaml"
  fi
}

cmd_save() {
  mkdir -p "$DIR/maps"
  ros2 run nav2_map_server map_saver_cli -f "$MAP_BASE" --ros-args -p use_sim_time:=$SIM_TIME
  if [ "$CAMERA" != none ]; then
    log "Saving the camera furniture map..."
    ros2 service call /furniture_mapper/save std_srvs/srv/Trigger | grep -E "message|success" || true
    [ -f "${MAP_BASE}_furniture.yaml" ] && $PY "$DIR/scripts/merge_maps.py" "$MAP_BASE.yaml" "${MAP_BASE}_furniture.yaml" "${MAP_BASE}_combined"
  fi
}

cmd_nav() {
  [ -f "$MAP_BASE.yaml" ] || die "No learned map at $MAP_BASE.yaml - run '$0 map' first."
  local MAP=$MAP_BASE.yaml DET_ARGS=""
  if [ "$CAMERA" != none ]; then
    if [ -f "${MAP_BASE}_combined.yaml" ]; then
      MAP=${MAP_BASE}_combined.yaml; DET_ARGS="--camera"
    else
      log "No merged lidar+camera map (${MAP_BASE}_combined.yaml): using the lidar map; the detector"
      log "uses the lidar only (re-run '$0 map' with the camera to get furniture in the map)."
    fi
  fi
  local PARAMS=$NAV2_PARAMS
  if [ "$LOCALIZER" = ekf ]; then
    # EKF instead of AMCL: AMCL keeps running but no longer publishes map -> odom (tf_broadcast: false);
    # scripts/ekf_localizer.py publishes it. Everything else (map, Nav2, costmaps) stays the same.
    PARAMS=$LOG_DIR/nav2_params_ekf.yaml; mkdir -p "$LOG_DIR"
    sed 's/^\( *\)tf_broadcast: true/\1tf_broadcast: false/' "$NAV2_PARAMS" > "$PARAMS"
    grep -q "tf_broadcast: false" "$PARAMS" || die "could not switch off AMCL's tf_broadcast in $PARAMS"
  fi
  start_sim
  log "Launching Nav2 on $(basename "$MAP") (localization: $LOCALIZER)..."
  open_term nav2 "2: Nav2 (learned map)" \
    "ros2 launch nav2_bringup bringup_launch.py use_sim_time:=$SIM_TIME map:=$MAP params_file:=$PARAMS"
  wait_for "AMCL active" 90 lifecycle_active /amcl
  if [ "$LOCALIZER" = ekf ]; then
    open_term ekf "EKF localizer" "USE_SIM_TIME=$SIM_TIME $PY $DIR/scripts/ekf_localizer.py"
    sleep 3
  fi
  open_term rviz "3: RViz2" "rviz2 -d $RVIZ_CFG --ros-args -p use_sim_time:=$SIM_TIME"
  set_initial_pose 0.0 0.0
  wait_for "Nav2 navigation active" 90 lifecycle_active /bt_navigator
  open_term detector "4: New-object detector" "python3 $DIR/scripts/new_object_detector.py $DET_ARGS"
  log "Ready for Phase 2."
  echo "  1) $0 obstacles add        # place chairs/cabinet/bin"
  echo "  2) $0 obstacles move       # (separate terminal) moving person"
  echo "  3) $0 goto $GOAL_HINT          # drive to point B"
  echo "  Detections: detector window, 'New Objects' in RViz, results/new_objects.json"
}

cmd_goto() {
  [ $# -ge 2 ] || die "Usage: $0 goto <x> <y> [yaw_degrees]"
  local GX=$1 GY=$2 YAW=${3:-0} QZ QW
  read -r QZ QW < <(python3 -c "import math,sys; y=math.radians(float(sys.argv[1])); print(math.sin(y/2), math.cos(y/2))" "$YAW")
  log "Sending goal: x=$GX y=$GY yaw=${YAW}deg (map frame)"
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $GX, y: $GY}, orientation: {z: $QZ, w: $QW}}}}" \
    --feedback | grep --line-buffered -E "distance_remaining|Goal (accepted|rejected)|Goal finished|status|SUCCEEDED|ABORTED|CANCELED"
}

clean_snap_env
# shellcheck disable=SC1090
source "$ROS_SETUP"; source "$WS_SETUP"
command -v gnome-terminal >/dev/null || die "gnome-terminal not found"

if [ "$TARGET" = robot ]; then   # the real ROSbot XL: commands in robot/robot_mode.sh
  # shellcheck disable=SC1091
  source "$DIR/robot/robot_mode.sh"
  robot_dispatch "$@"
  exit $?
fi

case "${1:-}" in
  map)       shift; cmd_map "$@" ;;
  save)      cmd_save ;;
  nav)       cmd_nav ;;
  obstacles) shift; python3 "$DIR/scripts/obstacles.py" "$@" ;;
  goto)      shift; cmd_goto "$@" ;;
  eval)      [ "$WORLD" != husarion ] || die "eval needs a primitive-shape world: use WORLD=office or WORLD=lab"
             EV="$PY $DIR/scripts/eval_map.py $DIR/worlds/$WORLD.sdf"
             LIDAR_EVAL_Z=0.13; [ "$ROBOT_MODEL" = rosbot_xl ] && LIDAR_EVAL_Z=0.164   # laser height above the floor
             log "1) Lidar map vs what a lidar can see (${LIDAR_EVAL_Z} m slice)"
             $EV "$MAP_BASE.yaml" "$SPAWN_X" "$SPAWN_Y" --lidar-z $LIDAR_EVAL_Z; echo
             log "2) Lidar map vs the full furniture footprint (3 cm - 1 m)"
             $EV "$MAP_BASE.yaml" "$SPAWN_X" "$SPAWN_Y" --band 0.03 1.0; echo
             if [ -f "${MAP_BASE}_combined.yaml" ]; then
               log "3) Merged lidar + camera map vs the full furniture footprint"
               $EV "${MAP_BASE}_combined.yaml" "$SPAWN_X" "$SPAWN_Y" --band 0.03 1.0
             else log "3) no ${MAP_BASE}_combined.yaml yet (run '$0 map' with a camera)"; fi ;;
  real-camera) if [ "$CAMERA" = realsense ]; then
               open_term realcam "Real RealSense D435" "ros2 launch $DIR/launch/realsense_d435.launch.py ${*:2}"
             else
               open_term realcam "Real Luxonis OAK-D" "ros2 launch $DIR/launch/oakd.launch.py ${*:2}"
             fi
             log "Then: $PY $DIR/scripts/depth_obstacles.py --ros-args -p use_sim_time:=false -p min_height:=0.05 $DEPTH_ARGS" ;;
  teleop)    open_term teleop "Teleop (i/j/l/, move, k stop)" "ros2 run teleop_twist_keyboard teleop_twist_keyboard" ;;
  rviz)      open_term rviz "4: RViz2" "rviz2 -d $RVIZ_CFG --ros-args -p use_sim_time:=$SIM_TIME" ;;   # (re)open RViz
  stop)      stop_all; log "Done." ;;
  worldinfo) echo "export ROSBOT_WORLD_NAME=$WORLD_NAME ROSBOT_SPAWN_X=$SPAWN_X ROSBOT_SPAWN_Y=$SPAWN_Y; MAP_BASE=$MAP_BASE" ;;  # for full_test.sh
  *)         awk 'NR>1 && /^#/ {sub(/^# ?/, ""); print; next} NR>1 {exit}' "$0"; exit 1 ;;
esac
