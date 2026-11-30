# shellcheck shell=bash
# TARGET=robot commands for rosbot.sh (the real ROSbot XL). Sourced by rosbot.sh, which provides
# log, die, open_term, wait_for, tf_ok, lifecycle_active, stop_all, cmd_goto, $DIR, $CAMERA, $PY.
#
# Laptop  <-- Wi-Fi -->  robot (Jetson)
#   RViz, teleop,          Husarion stack (rosbotxl-full-version-main, unchanged): driver, lidar, Nav2 + SLAM/AMCL
#   furniture mapper,      + robot/compose.slamroma.yaml: our Nav2 settings and map folder
#   new-object detector,   + robot/compose.camera.yaml:  RealSense + depth_obstacles.py (CAMERA=realsense)
#   explorer, map saving

# shellcheck disable=SC1091
source "$DIR/robot/robot.env"
ROBOT_MAP_DIR=$DIR/maps/robot
MAP_BASE=$ROBOT_MAP_DIR/learned_map
SSH_OPTS=(-o ConnectTimeout=5 -o ServerAliveInterval=5 -o ControlMaster=auto
          -o "ControlPath=$HOME/.ssh/cm-%r@%h:%p" -o ControlPersist=10m)

ssh_robot() { ssh "${SSH_OPTS[@]}" "$ROBOT_USER@$ROBOT_HOST" "$@"; }

robot_reachable() {
  mkdir -p "$HOME/.ssh"
  ping -c 1 -W 2 "$ROBOT_HOST" >/dev/null 2>&1 || die "Robot $ROBOT_HOST does not answer. Is this laptop on the robot's Wi-Fi? (laptop IP: $(hostname -I | awk '{print $1}'); the robot network is 192.168.10.x)"
  ssh_robot true || die "ping works but 'ssh $ROBOT_USER@$ROBOT_HOST' fails. Check user/IP in robot/robot.env; set up a key once with: ssh-copy-id $ROBOT_USER@$ROBOT_HOST"
}

robot_sync() {  # copy the code the robot needs (not docs/results/simulation maps)
  mkdir -p "$ROBOT_MAP_DIR"
  log "Copying scripts, launch, config, robot and maps/robot to $ROBOT_HOST:~/$ROBOT_SLAM_DIR ..."
  (cd "$DIR" && rsync -azR -e "ssh ${SSH_OPTS[*]}" scripts launch config robot maps/robot \
     "$ROBOT_USER@$ROBOT_HOST:$ROBOT_SLAM_DIR/") || die "rsync to the robot failed"
}

robot_compose() {  # <SLAM True|False> <nav2 params file> <docker compose arguments...>
  local slam=$1 params=$2; shift 2
  local files='-f compose.yaml -f "$SR/robot/compose.slamroma.yaml"'
  [ "$CAMERA" = realsense ] && files="$files"' -f "$SR/robot/compose.camera.yaml"'
  ssh_robot "set -e; SR=\$HOME/$ROBOT_SLAM_DIR; cd \$HOME/$ROBOT_STACK_DIR; \
    export SLAM=$slam SLAM_ROMA_DIR=\$SR NAV2_ROBOT_PARAMS=$params ROS_DOMAIN_ID=$ROS_DOMAIN_ID \
           CAM_X=$CAM_X CAM_Y=$CAM_Y CAM_Z=$CAM_Z CAM_PITCH=$CAM_PITCH; \
    docker compose $files $*"
}

robot_up() {  # map | nav
  robot_reachable
  robot_sync
  local slam=False params=nav2_params_robot_lidar.yaml
  if [ "$1" = map ]; then
    slam=True   # mapping: lidar-only costmaps (F-06); the camera builds the furniture map
  elif [ "$CAMERA" = realsense ] && [ "$CAMERA_COSTMAP" = true ]; then
    params=nav2_params_robot.yaml
  fi
  if [ "$CAMERA" = realsense ] && [ "$CAM_MEASURED" != true ]; then
    log "\e[1;33mWARNING: the camera position in robot/robot.env is not measured yet (CAM_MEASURED=false).\e[0m"
    log "\e[1;33m         Camera obstacles will be in the wrong place until CAM_X/Y/Z/PITCH are measured.\e[0m"
  fi
  log "Starting the robot stack on $ROBOT_HOST (SLAM=$slam, Nav2 settings: $params, camera: $CAMERA)..."
  robot_compose "$slam" "$params" down --remove-orphans --timeout 20 || true
  robot_compose "$slam" "$params" up -d --build --remove-orphans || die "docker compose up failed on the robot (see: TARGET=robot $0 logs)"
}

robot_ros_link() {  # can this laptop see the robot's ROS topics over Wi-Fi? If not, say why.
  log "Waiting for the robot's ROS topics to be visible on this laptop..."
  local start=$SECONDS
  until timeout 8 ros2 topic list 2>/dev/null | grep -q '^/scan'; do
    if (( SECONDS - start > 90 )); then
      log "\e[1;31mThe robot stack runs, but this laptop does not see its ROS topics.\e[0m"
      local renv; renv=$(ssh_robot "cd \$HOME/$ROBOT_STACK_DIR && docker compose exec -T rosbot printenv" 2>/dev/null \
                          | grep -E '^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|ROS_LOCALHOST_ONLY|FASTRTPS_DEFAULT_PROFILES_FILE|CYCLONEDDS_URI)=')
      echo "  robot  : ${renv:-(could not read)}" | tr '\n' ' '; echo
      echo "  laptop : ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp (default)} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0} FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-(unset)}"
      echo "  Fix: the same ROS_DOMAIN_ID and RMW on both (export them in robot/robot.env), ROS_LOCALHOST_ONLY=0,"
      echo "       laptop firewall off for the robot network (sudo ufw status), and a Wi-Fi that passes multicast."
      echo "       Test by hand:  TARGET=robot $0 ssh  ->  docker compose exec rosbot ros2 topic list"
      die "No ROS connection to the robot."
    fi
    sleep 3
  done
  log "Robot topics visible: OK"
}

robot_wait_data() {
  robot_ros_link
  wait_for "robot laser (/scan_filtered)" 120 timeout 5 ros2 topic echo /scan_filtered --once --field header
  wait_for "robot odometry TF (odom -> base_link)" 60 tf_ok odom base_link
  if [ "$CAMERA" = realsense ]; then
    wait_for "camera point clouds (/camera/points)" 180 timeout 5 ros2 topic echo /camera/points --once --field width
  fi
}

robot_map() {
  local explore=0; [ "${1:-}" = "--explore" ] && explore=1
  stop_all   # nothing from the simulation may run on the laptop: same ROS network
  robot_up map
  robot_wait_data
  wait_for "SLAM map -> odom TF" 120 tf_ok map odom
  if [ "$CAMERA" = realsense ]; then
    open_term furniture "3D furniture mapper (robot)" \
      "$PY $DIR/scripts/furniture_mapper.py --ros-args -p use_sim_time:=false -p save_path:=${MAP_BASE}_furniture -p autosave_s:=30.0"
  fi
  wait_for "Nav2 active" 120 lifecycle_active /bt_navigator
  open_term rviz "RViz2 (robot)" "rviz2 -d $RVIZ_CFG --ros-args -p use_sim_time:=false"
  log "Tape marks (the true positions for the test): TARGET=robot $0 marks"
  if [ $explore = 1 ]; then
    log "Starting autonomous exploration. Stay next to the robot with the emergency stop in reach!"
    open_term explorer "Frontier explorer (robot)" \
      "USE_SIM_TIME=false python3 $DIR/scripts/frontier_explorer.py --save $MAP_BASE && TARGET=robot CAMERA=$CAMERA bash $DIR/rosbot.sh save"
  else
    log "Mapping is running. Drive the robot slowly through the room:"
    echo "  TARGET=robot $0 teleop        # keyboard driving (starts at 0.2 m/s)"
    echo "  TARGET=robot $0 save          # when the map is complete"
    echo "  (autonomous instead: TARGET=robot $0 map --explore)"
  fi
}

robot_save() {
  mkdir -p "$ROBOT_MAP_DIR"
  ros2 run nav2_map_server map_saver_cli -f "$MAP_BASE" --ros-args -p use_sim_time:=false || die "map saving failed"
  local chosen=$MAP_BASE.yaml
  if [ "$CAMERA" = realsense ]; then
    log "Saving the RealSense furniture map..."
    ros2 service call /furniture_mapper/save std_srvs/srv/Trigger | grep -E "message|success" || true
    if [ -f "${MAP_BASE}_furniture.yaml" ]; then
      $PY "$DIR/scripts/merge_maps.py" "$MAP_BASE.yaml" "${MAP_BASE}_furniture.yaml" "${MAP_BASE}_combined" && chosen=${MAP_BASE}_combined.yaml
    fi
  fi
  cp "$chosen" "$ROBOT_MAP_DIR/map.yaml"   # Nav2 on the robot loads /maps/map.yaml (image path is relative)
  log "Nav2 will use $(basename "$chosen") (copied to maps/robot/map.yaml)."
  robot_reachable && robot_sync
}

robot_nav() {
  [ -f "$ROBOT_MAP_DIR/map.yaml" ] || die "No robot map yet ($ROBOT_MAP_DIR/map.yaml): run 'TARGET=robot $0 map' and 'save' first."
  stop_all
  robot_up nav
  robot_wait_data
  wait_for "AMCL active" 120 lifecycle_active /amcl
  wait_for "Nav2 active" 120 lifecycle_active /bt_navigator
  open_term rviz "RViz2 (robot)" "rviz2 -d $RVIZ_CFG --ros-args -p use_sim_time:=false"
  local DET_ARGS=""; [ "$CAMERA" = realsense ] && DET_ARGS="--camera"
  open_term detector "New-object detector (robot)" "USE_SIM_TIME=false python3 $DIR/scripts/new_object_detector.py $DET_ARGS"
  if [ -f "$ROBOT_MAP_DIR/marks.json" ]; then
    log "Ready. Put the robot on the 'start' tape mark, then: TARGET=robot $0 initpose"
    echo "  (or click '2D Pose Estimate' in RViz: click where the robot stands, drag in its heading)"
  else
    log "Ready. First tell the robot where it is: '2D Pose Estimate' in RViz (click + drag in its heading)."
  fi
  echo "  TARGET=robot $0 check          # all data flowing?"
  echo "  TARGET=robot $0 goto 0.5 0     # start with short goals; emergency stop in reach"
}

robot_stop() {
  stop_all
  if ping -c 1 -W 2 "$ROBOT_HOST" >/dev/null 2>&1; then
    log "Stopping the robot stack on $ROBOT_HOST ..."
    robot_compose False nav2_params_robot_lidar.yaml down --remove-orphans --timeout 20 || true
  else
    log "Robot not reachable: only the laptop side was stopped."
  fi
}

robot_dispatch() {
  case "${1:-}" in
    map)    shift; robot_map "$@" ;;
    save)   robot_save ;;
    nav)    robot_nav ;;
    goto)   shift; cmd_goto "$@" ;;
    marks)  open_term marks "Tape marks (type a name + Enter at each mark)" \
              "USE_SIM_TIME=false python3 $DIR/scripts/robot_marks.py record --file $ROBOT_MAP_DIR/marks.json" ;;
    initpose) shift; USE_SIM_TIME=false python3 "$DIR/scripts/robot_marks.py" initpose "${1:-start}" --file "$ROBOT_MAP_DIR/marks.json" ;;
    teleop) open_term teleop "Teleop ROBOT (i/j/l/, move, k stop, shift = sideways)" \
              "ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.5" ;;
    check)  $PY "$DIR/scripts/robot_check.py" $([ "$CAMERA" = realsense ] && echo --camera) ;;
    sync)   robot_reachable; robot_sync ;;
    up)     shift; robot_up "${1:-nav}" ;;
    down|stop) robot_stop; log "Done." ;;
    logs)   shift; robot_reachable; robot_compose False nav2_params_robot_lidar.yaml logs --tail=80 "$@" ;;
    ssh)    ssh_robot ;;
    obstacles|eval|real-camera) die "'$1' only exists in the simulation (TARGET=sim)." ;;
    *) cat <<EOF
TARGET=robot commands (real ROSbot XL, see robot/README.md):
  map [--explore]   start the robot stack in mapping mode (+ furniture mapper, RViz); drive with 'teleop'
  save              save lidar + furniture + merged map to maps/robot/ and copy them to the robot
  nav               start the robot stack on maps/robot/map.yaml (+ detector, RViz)
  marks             (while mapping) record tape marks on the floor = true positions for the test
  initpose [NAME]   (in nav) robot stands on tape mark NAME (default start): tell AMCL where it is
  goto X Y [YAW]    send a Nav2 goal (map frame)
  teleop            keyboard driving at 0.2 m/s
  check             pre-flight check: laser, odometry, TF, camera, clock sync
  sync | up map|nav | down | logs [service] | ssh
Settings: robot/robot.env (robot IP, user, camera position)
EOF
       exit 1 ;;
  esac
}
