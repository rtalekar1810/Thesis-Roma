# How to run the system

This system can run in two ways:
- **in the simulation**, on a laptop only;
- **on the real robot**, with a laptop plus the ROSbot XL.

All commands are run from the `slam-roma` folder.

---

## 1. Hardware you need

### For the simulation only

| Item | What I used | Minimum, roughly |
|---|---|---|
| Laptop or PC | Intel i9-12900H, 15 GB RAM, RTX 3070 Ti | Modern 8-core processor, 16 GB RAM |
| Operating system | Ubuntu 22.04 | Ubuntu 22.04 (needed for ROS 2 Humble) |
| Software | ROS 2 Humble, Nav2, slam_toolbox, Gazebo Fortress, Husarion's ROSbot packages | The same |

Nothing else is needed: the robot, the sensors and the rooms are all simulated.

### For the real robot

| Item | Why |
|---|---|
| **Husarion ROSbot XL** with its **Nvidia Jetson Orin NX** computer | The robot and its on-board computer |
| **RPLIDAR A2M12** laser scanner (with its USB adapter) | Localization and mapping |
| **Luxonis OAK-D** stereo depth camera (or Intel RealSense D435), on a **USB 3** cable and port | 3D obstacles and the furniture map (USB 2 is too slow) |
| Charged robot **battery** and the charger | The robot runs on battery |
| **Emergency stop** within reach | Stops the motors immediately |
| The **laptop** above | Runs the viewer, the furniture map and the object detector, and saves maps |
| The **robot's Wi-Fi network** (192.168.10.x) | The laptop and the robot talk over it |
| **Tape measure** and a **phone level or protractor** | To measure where the laser and camera are mounted, and the camera's tilt |
| **Masking tape** for the floor | To mark known positions and check where the robot really is |
| **Test objects**: a box about 10 cm high, chairs, a table, a person | To "change the room" |
| Only for first-time Jetson setup: monitor, HDMI cable, keyboard, mouse, Ethernet cable | See the old project's `full_guide.md` |

---

## 2. How to run it

### In the simulation

```bash
cd ~/slam-roma
WORLD=office ./rosbot.sh map             # 1. the robot learns the office map by itself (about 7 min)
WORLD=office ./rosbot.sh nav             # 2. the robot uses the map; simulation, viewer and detector open
WORLD=office ./rosbot.sh obstacles add   # 3. change the room: chairs, a box, a table
WORLD=office ./rosbot.sh obstacles move  #    (in a second terminal) a "person" walks around
WORLD=office ./rosbot.sh goto 5.8 3.0    # 4. send the robot somewhere (here: the meeting room)
WORLD=office ./rosbot.sh eval            # score the maps against the real room
./rosbot.sh stop                         # close everything
```

Optional switches, written in front of any command:

| Switch | Meaning |
|---|---|
| `WORLD=husarion` / `office` | Which simulated room |
| `CAMERA=oakd` / `realsense` / `none` | With the OAK-D (default), the RealSense D435, or laser only |
| `ROBOT_MODEL=rosbot_xl` / `rosbot` | The real robot's model (default), or the old smaller robot (to repeat earlier results) |

### On the real robot

**Once, before the first lab day:**
1. Connect the laptop to the robot's Wi-Fi.
2. Run `ssh-copy-id jetson@192.168.10.158`, so the script does not ask for the password every time.
3. Check that the old robot project is in `~/rosbot-xl-autonomy` on the robot. If it has another name, change `ROBOT_STACK_DIR` in `robot/robot.env`.
4. Measure where the camera and the laser are mounted, and enter the values in `robot/robot.env`.
5. Make sure the Jetson has internet: the first start builds the camera software on the robot.

**Every lab day, the easy way (recommended):** one guided script that does the whole test, like `full_test.sh` in the simulation. It tells you what to do at each step and waits for Enter.

```bash
./robot_test.sh                   # map -> tape marks -> save -> navigation tour -> report
CAMERA=none ./robot_test.sh       # the same with the laser only (for the comparison)
./robot_test.sh --nav-only        # same room again: keep the map and the marks, repeat only the tour
```

How it knows where the robot **really** is: there is no Gazebo on a real robot, so tape on the floor takes its place.
1. While you drive the robot to build the map, you stop at 3–5 spots and stick a **tape cross** under the robot's centre, with one arm pointing the way the robot faces. You type a name for the spot. The first one is called `start`. The script saves where each cross is in the map.
2. For the test, you put the robot on the `start` cross. The script tells the robot where it is, so there is no clicking in RViz.
3. The robot drives to every cross and back to `start`. Before each trip it waits for your Enter, so you are ready at the emergency stop.
4. When it stops, you measure how far its centre is from the cross: so many cm **forward** along the arm, so many cm to the **left**. Type the two numbers. That is the robot's true position, and the script compares it with where the robot thinks it is.
5. The report is written to `results/robot_<date>/report.md`.

**Every lab day, step by step by hand** (the same as the script does):

```bash
TARGET=robot ./rosbot.sh map         # 1. start the robot in mapping mode
TARGET=robot ./rosbot.sh check       # 2. pre-flight check: is everything PASS?
TARGET=robot ./rosbot.sh teleop      # 3. drive slowly through the room with the keyboard
TARGET=robot ./rosbot.sh marks       #    (optional) record tape marks while driving
TARGET=robot ./rosbot.sh save        # 4. save the map
TARGET=robot ./rosbot.sh nav         # 5. navigate on the saved map
TARGET=robot ./rosbot.sh initpose    #    robot on the 'start' cross: tell it where it is
TARGET=robot ./rosbot.sh check       # 6. check again
TARGET=robot ./rosbot.sh goto 0.5 0  # 7. short goals first
TARGET=robot ./rosbot.sh stop        # stops the laptop programs AND the robot
```

More details and troubleshooting: `robot/README.md`.

---

## 3. What to do while it is running

### Before the robot moves
- Clear the floor of cables and anything you do not want hit.
- Hold the emergency stop.
- Run `check` and fix every **FAIL** line first. The most common ones:
  - the laptop is not on the robot's Wi-Fi;
  - the laptop is on the Wi-Fi but cannot see the robot's data. The script then prints the robot's and the laptop's network settings side by side; they must match. Also turn off the laptop's firewall for the robot network;
  - the laptop's and the robot's clocks disagree;
  - the camera is not plugged into a USB 3 port.

### While mapping
- Drive **slowly** with `teleop` (it starts at 0.2 m/s).
- Watch the map grow in RViz. If walls appear **doubled or blurry**, stop: the laser's position or direction in `robot/robot.env` is probably wrong.
- Drive past every part of the room, and return to the start once. Returning lets the map program correct its drift.
- Watch the camera's furniture map appear on top of the laser map.

### When navigation starts
- First tell the robot where it is: put it on the `start` tape cross and run `initpose` (the guided script does this), or click **"2D Pose Estimate"** in RViz, click where the robot stands and drag in the direction it faces.
- Check that the red laser points **line up with the walls** in RViz. If they do not, the robot is lost: set the pose again.
- Start with **short goals** (about 0.5 m). Make them longer only when it behaves well.

### During a test
- Mark the start and goal points on the floor with tape.
- After every trip, **measure where the robot really stopped** and compare it with where RViz says it is. That difference is the main measurement of the thesis. Never trust "goal reached" alone.
- Write down every run in the work log, in the format *Task → Challenges faced → How I resolved them → Result*: what you changed in the room, the result, and any problem.
- Take screenshots of RViz and phone photos of the real room **at the moment**. You cannot take them afterwards.

### Stop immediately if
- the robot pushes against something and its wheels keep turning (the wheel-slip problem from the low-box test);
- RViz shows the robot somewhere it clearly is not;
- the robot drives towards people or stairs.

Press the emergency stop first, then run `TARGET=robot ./rosbot.sh stop`.
