# Thesis-Roma: ROS 2 / Nav2 localization on the ROSbot XL

Bachelor thesis: *Improving ROS 2/Nav2 Localization Robustness in Dynamic and Changing Indoor Environments.*

The robot learns a map of a room (laser scanner + 3D camera), then uses that map to drive to goals while the room changes (moved furniture, new boxes, people walking). The same code runs in the **simulation** (Gazebo) and on the **real Husarion ROSbot XL**.

This page explains how to run it **on the real robot in a real room**. For the simulation, see [Simulation](#simulation-no-robot-needed) at the end.

---

## 1. What you need

| Item | Why |
|---|---|
| **Husarion ROSbot XL** with its Jetson computer, charged battery | The robot |
| **RPLIDAR A2M12** laser on top, **Luxonis OAK-D** camera (or RealSense D435 with `CAMERA=realsense`) on a **USB 3** (blue) port | The sensors |
| **Emergency stop** in reach at all times | Stops the motors at once |
| **Laptop** with Ubuntu 22.04 + **ROS 2 Humble** (`ros-humble-desktop`, `ros-humble-navigation2`, `ros-humble-teleop-twist-keyboard`) | Runs the viewer (RViz), the furniture map, the object detector and the start script |
| The **Wi-Fi network the robot is on** (in the lab: 192.168.10.x) | Laptop and robot talk over it |
| Tape measure, masking tape, phone camera | To check positions and take photos of the room |

**From the person who set up the robot, you need:** the Wi-Fi name and password, the robot's IP address, the login name and password of the robot's computer, and how to switch it on, charge it and use the emergency stop.

---

## 2. One-time setup

```bash
# on the laptop
git clone git@github.com:rtalekar1810/Thesis-Roma.git ~/slam-roma
cd ~/slam-roma
```

1. **Join the robot's Wi-Fi** with the laptop. Check: `hostname -I` should show `192.168.10.x` (the same third number as the robot).
2. **Check the robot answers:** `ping 192.168.10.158` (use the robot's real IP).
3. **Robot address and login:** open `robot/robot.env` and set `ROBOT_HOST` (IP) and `ROBOT_USER` (login name) if they differ.
4. **Log in without a password** (asks for the robot's password once):
   ```bash
   ssh-copy-id jetson@192.168.10.158
   ```
5. **Robot software folder:** the Husarion robot software must be in `~/rosbot-xl-autonomy` on the robot (`ssh jetson@192.168.10.158 "ls ~/rosbot-xl-autonomy"` should list `compose.yaml`). If it is elsewhere, set `ROBOT_STACK_DIR` in `robot/robot.env`.
6. **Internet on the robot the first time:** the first start builds the camera software on the robot (a few minutes).
7. *(Recommended)* **Measure the camera position** (cm from the robot's centre: forward, sideways, height, and how much it tilts down) and enter it in `robot/robot.env` (`CAM_X/Y/Z` in metres, `CAM_PITCH` in radians, `CAM_MEASURED=true`). Until then camera obstacles may appear slightly in the wrong place.

---

## 3. Running it in a real room

All commands run **on the laptop**, in `~/slam-roma`. The script starts the robot's side by itself over Wi-Fi.
Keep the **emergency stop** in your hand whenever the robot can move.

### Step 1: prepare
- Clear cables and loose things from the floor.
- Switch the robot on and wait 1–2 minutes.
- Take phone photos of the room (to compare with the map later).

### Step 2: build the map

```bash
TARGET=robot ./rosbot.sh map        # starts the robot in map-building mode; RViz opens
TARGET=robot ./rosbot.sh check      # pre-flight check: every line should say PASS
TARGET=robot ./rosbot.sh teleop     # keyboard driving window
```

In the teleop window: `i` forward, `,` back, `j` / `l` turn, `k` stop.
- Drive **slowly** through the whole room and around the furniture, then back to where you started.
- Watch RViz: walls should become sharp lines. If they look **doubled or blurry**, stop and drive slower.

### Step 3: save the map and look at it

```bash
TARGET=robot ./rosbot.sh save
eog maps/robot/learned_map_combined.pgm
```

Three maps are saved in `maps/robot/`:

| File | What it shows |
|---|---|
| `learned_map.pgm` | laser only (sees things at about 16 cm height) |
| `learned_map_furniture.pgm` | camera only (table tops, chair legs, low objects) |
| `learned_map_combined.pgm` | both together; this one is used for driving |

Compare them **by eye** with the room and your photos: are the walls straight, is furniture missing, do the tables appear in the combined map but not in the laser map?

### Step 4: drive on the map

```bash
TARGET=robot ./rosbot.sh stop
TARGET=robot ./rosbot.sh nav        # navigation on the saved map; RViz opens
```

1. **Tell the robot where it is:** in RViz click **2D Pose Estimate**, click where the robot really stands and drag in the direction it faces. The red laser dots should now lie on the walls; if not, do it again.
2. Check again: `TARGET=robot ./rosbot.sh check`
3. **Send goals:** in RViz click **Nav2 Goal** and click a spot. Start with short goals (~1 m), then longer ones.
4. After each goal, compare where the robot **really** stopped with where RViz shows it. Note the difference.

### Step 5: change the room
Put a box, a chair or a bag where it was not during mapping, or walk past the robot. Send goals past it and watch: does it go around, and does RViz still show it in the right place?

### Step 6: finish

```bash
TARGET=robot ./rosbot.sh stop       # stops the laptop programs AND the robot side
```

### Stop at once (emergency stop first) if
- the robot pushes against something and its wheels keep spinning,
- RViz shows the robot clearly somewhere else,
- it heads towards people or stairs.

---

## 4. Useful options

| Option | Effect |
|---|---|
| `CAMERA=none TARGET=robot ./rosbot.sh map` (or `nav`) | laser only, without the camera (for comparison) |
| `CAMERA_COSTMAP=false TARGET=robot ./rosbot.sh nav` | camera used for the map, but not for obstacle avoidance |
| `ROBOT_HOST=192.168.10.xxx TARGET=robot ./rosbot.sh ...` | use another robot IP for one command |
| `TARGET=robot ./rosbot.sh goto 1.0 0.5` | send a goal by command (map coordinates in metres) |
| `TARGET=robot ./rosbot.sh logs navigation` | show the robot side's messages (also `rosbot`, `rplidar`, `slam_roma_camera`) |
| `TARGET=robot ./rosbot.sh ssh` | open a terminal on the robot |
| `./robot_test.sh` | optional guided test with tape marks on the floor that measures the localization error and writes a report (see `docs/run_script.md`) |

---

## 5. When something goes wrong

| You see | Meaning | Do this |
|---|---|---|
| "Robot … does not answer" | laptop not on the robot's Wi-Fi, or wrong IP | join the right Wi-Fi; check `ROBOT_HOST` in `robot/robot.env` |
| asks for a password every time | password-free login not set up | `ssh-copy-id jetson@<robot IP>` |
| Lidar spins, but no data on the laptop or the Jetson (outside the containers) | Fixed in our compose files (shared memory → `ipc: host` + UDP-only network profile). Make sure you started with `TARGET=robot ./rosbot.sh map`/`nav`, not with plain `docker compose up` in the old folder |
| "No ROS connection to the robot" | laptop reaches the robot but sees none of its data | `sudo ufw disable` on the laptop; the message shows both sides' network settings, which must match |
| `check`: clock FAIL | laptop and robot clocks disagree | sync the clocks (e.g. install `chrony` on both) |
| `check`: camera FAIL | camera not found | plug it into a blue USB 3 port; `TARGET=robot ./rosbot.sh logs slam_roma_camera` |
| robot lost in RViz | position estimate wrong | set **2D Pose Estimate** again |
| camera obstacles in the wrong place | camera position not measured | measure it (setup step 7) |

More detail: [`robot/README.md`](robot/README.md) and [`docs/run_script.md`](docs/run_script.md).

---

## How it is split

| On the **robot** (Jetson) | On the **laptop** |
|---|---|
| Husarion's robot software, unchanged: motors, laser, Nav2 (path planning and driving), SLAM / AMCL (map and position) | RViz viewer, keyboard driving |
| Our Nav2 settings (`config/nav2_params_robot*.yaml`) and map folder (`maps/robot/`) | 3D furniture map from the camera, new-object detector |
| Camera driver + obstacle points (`robot/compose.camera.yaml`) | Start script, map saving, pre-flight check |

## Simulation (no robot needed)

```bash
./full_test.sh lab                     # whole test in the simulated lab: map -> score -> changed room -> tour -> report
WORLD=office ./rosbot.sh map           # build a map in the simulated office
WORLD=office ./rosbot.sh nav           # drive on it
```

Needs ROS 2 Humble, Gazebo Fortress and the Husarion ROSbot packages on the laptop.

## Folders

| Folder | Contents |
|---|---|
| `rosbot.sh` | the start script (simulation and real robot) |
| `scripts/` | our ROS 2 programs (explorer, camera mapping, detector, tests) |
| `config/` | Nav2, map-building and RViz settings |
| `robot/` | everything for the real robot (`robot.env` = settings) |
| `worlds/` | simulated rooms |
| `maps/` | saved maps (`maps/robot/` = real robot) |
| `docs/` | thesis work log, observations, run guide |
