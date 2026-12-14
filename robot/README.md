# Running slam-roma on the real ROSbot XL

The same start script runs the simulation or the real robot:

```
./rosbot.sh nav                  # simulation (default, TARGET=sim)
TARGET=robot ./rosbot.sh nav     # real ROSbot XL
```

## How it is split

| Runs on the **robot** (Jetson Orin NX) | Runs on the **laptop** |
|---|---|
| The Husarion stack from `rosbotxl-full-version-main`, **unchanged**: robot driver, RPLIDAR A2M12, Nav2 with SLAM or AMCL | RViz (viewer), keyboard driving |
| + `robot/compose.slamroma.yaml`: Nav2 uses our settings (`config/nav2_params_robot*.yaml`) and our map folder (`maps/robot/`) | furniture mapper, new-object detector, explorer |
| + `robot/compose.camera.yaml`: `depth_obstacles.py` on the RealSense D435 depth image (`/realsense/d435/depth/*`; the D435 driver runs in the Husarion stack; raw depth stays on the robot, only small clouds go over Wi-Fi) | map saving, pre-flight check |

The two sides talk over the robot's Wi-Fi (ROS 2 finds the robot's topics by itself on the same network).

## One-time setup

1. **Laptop on the robot's Wi-Fi.** The robot is at `192.168.10.158` (check with `hostname -I` on the Jetson). Change it in `robot/robot.env` if needed.
2. **SSH key**, so the script doesn't ask for the password every time:
   `ssh-copy-id jetson@192.168.10.158`
3. **The Husarion stack on the robot** must be in `~/rosbot-xl-autonomy` (the folder name from its README). If it has another name, set `ROBOT_STACK_DIR` in `robot/robot.env`.
4. **Clocks.** The laptop and the Jetson must agree on the time to within about 0.2 s, or position data between them is rejected. `check` measures this. If it fails, install `chrony` on both, or set the Jetson's time from the laptop.
5. **Measure the camera position** on the robot. Measure from the centre of the robot (`base_link`) to the camera's front glass, and work out the tilt. Put the values in `robot/robot.env` (`CAM_X`, `CAM_Y`, `CAM_Z`, `CAM_PITCH`) and set `CAM_MEASURED=true`. Until then, the script prints a warning.
6. **The first `map` or `nav` builds the camera container on the robot.** This needs internet on the Jetson once, and takes several minutes.

## Lab day: the guided test (recommended)

```
./robot_test.sh                  # map -> tape marks -> save -> navigation tour -> report
CAMERA=none ./robot_test.sh      # laser only
./robot_test.sh --nav-only       # keep map + marks, repeat only the tour
```

The true position comes from **tape crosses** on the floor: while mapping, `scripts/robot_marks.py record` saves the map position of the robot standing on each cross (the first one is `start`). For the test, `initpose` puts the robot's estimate on the `start` cross, `scripts/goal_tour.py --marks` drives to every cross, and after each goal you type the measured offset of the robot's centre from the cross (cm forward / left along the cross's arms). Report: `results/robot_<date>/report.md`.

## Lab day, step by step

Keep the **emergency stop** in reach whenever the motors are on.

```
TARGET=robot ./rosbot.sh map          # 1. robot stack in mapping mode + furniture mapper + RViz
TARGET=robot ./rosbot.sh check        # 2. all PASS? (laser, odometry, TF, camera, clocks)
TARGET=robot ./rosbot.sh teleop       # 3. drive slowly through the room (0.2 m/s)
TARGET=robot ./rosbot.sh save         # 4. save lidar + furniture + merged map, copy to the robot
TARGET=robot ./rosbot.sh nav          # 5. navigation on the saved map + detector + RViz
                                      #    -> set '2D Pose Estimate' in RViz first
TARGET=robot ./rosbot.sh check        # 6. map -> odom present, AMCL active?
TARGET=robot ./rosbot.sh goto 0.5 0   # 7. short goals first
TARGET=robot ./rosbot.sh stop         # stops the laptop programs AND the robot stack
```

`CAMERA=none` in front of any command runs everything without the camera (laser only). The default, `CAMERA=realsense`, uses the robot's Intel RealSense D435.

`DISPLAY_OFF=true` in front of any command runs without a screen (for example over SSH on the Jetson): RViz and the Gazebo window are not opened, and every other window runs in the background with its output in `results/logs/<name>.log`. It switches on by itself when there is no screen; `DISPLAY_OFF=false` forces the windows back on.

`CAMERA_COSTMAP=false` keeps the camera for the furniture map and the detector, but not in Nav2's obstacle avoidance.

## When something goes wrong

| Symptom | What to do |
|---|---|
| "Robot … does not answer" | The laptop is not on the robot's Wi-Fi, or the IP in `robot/robot.env` is wrong |
| Lidar spins, but no data on the laptop or the Jetson (outside the containers) | Fixed in our compose files (shared memory → `ipc: host` + UDP-only network profile). Make sure you started with `TARGET=robot ./rosbot.sh map`/`nav`, not with plain `docker compose up` in the old folder |
| "No ROS connection to the robot" | The stack runs, but the laptop sees no topics. The message prints both sides' `ROS_DOMAIN_ID` / `RMW_IMPLEMENTATION`: make them equal (export them in `robot/robot.env`); `sudo ufw disable` on the laptop for the test; some Wi-Fi routers block multicast |
| `check`: clocks FAIL | Sync the clocks (setup step 4) |
| `check`: `/camera/...` FAIL | `TARGET=robot ./rosbot.sh logs slam_roma_camera` (camera unplugged? USB 3 port?) |
| `check`: TF map -> odom WARN in `nav` | Set '2D Pose Estimate' in RViz |
| Camera obstacles in the wrong place | Camera position in `robot/robot.env` is not measured or is wrong |
| Anything else on the robot side | `TARGET=robot ./rosbot.sh logs navigation` (or `rosbot`, `rplidar`), `TARGET=robot ./rosbot.sh ssh` |

## Simulation = real robot

Since Step 4.29 in the thesis log, the simulation (`ROBOT_MODEL=rosbot_xl`, the default) uses the same hardware and settings as the real robot:

| | Simulation (`TARGET=sim`) | Real robot (`TARGET=robot`) |
|---|---|---|
| Robot | ROSbot XL, mecanum drive controller | ROSbot XL |
| Laser | RPLIDAR A2M12 (LDR03): 1,600 samples, 12 m | RPLIDAR A2M12 |
| Camera | RealSense D435 from the Husarion stack, at the position in the robot's own model | the same camera and position (simulated in `overlay/`) |
| Nav2 + SLAM settings | `config/sim_xl/`, **generated** from the robot's files by `scripts/make_sim_config.py` | `config/nav2_params_robot*.yaml` |

The only deliberate differences, printed on every simulation start: the simulation clock; 60 s instead of 0.25 s tolerance for old position data; and a 10-scan SLAM queue with 30 s of position history (the simulation runs at about 0.6 × real time). Map evaluation (`eval`) and test objects (`obstacles`) only exist in the simulation. On the real robot, check positions with tape marks on the floor.

`ROBOT_MODEL=rosbot` runs the earlier simulated ROSbot (RPLIDAR S2, `config/nav2_params*.yaml`), to reproduce the results up to Step 4.23.

## Not tested yet (needs the robot)

- Building `robot/Dockerfile.camera` on the Jetson, and whether the Husarion stack's D435 topics are named `/realsense/d435/depth/image_rect_raw` and `.../camera_info` (check with `ros2 topic list | grep realsense`).
- Our Nav2 settings inside the Husarion Nav2 1.1.12 container, especially the camera VoxelLayer.
- Whether problem F-06 from the simulation (Nav2's controller losing position updates with camera clouds in the costmaps) also happens on the real robot. If it does: `CAMERA_COSTMAP=false`.
- Data rates over the robot's Wi-Fi.
- Whether the laptop sees the robot's ROS topics at all: the old project only used Foxglove and a web page, never `ros2 topic list` on the laptop.
- `robot_test.sh` end to end (each part was tested in the simulation: marks, `initpose`, tour with typed measurements, report).
