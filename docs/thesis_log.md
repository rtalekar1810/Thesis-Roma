# Thesis Work Log

**Thesis:** *Improving ROS 2/Nav2 Localization Robustness in Dynamic and Changing Indoor Environments* (Bachelor thesis)

**The question behind it, in plain words:** a robot first learns a map of a room. Later, the room changes: chairs are moved, a table is added, people walk around. The robot's sensor then sees things that don't match its map, and it can lose track of where it is. How can we make the robot keep knowing where it is in that situation?

This is my work log. Every step says, in short and clear words: **the task** I tried to do, **the challenges** I faced, **how I resolved them**, and the **result**.

**How to read it.** Chapter 1 shows the rooms the robot was tested in. Chapter 2 explains the words, the tools, how the robot learns a map, how the camera builds its 3D furniture map, and how to run the code. Chapters 3 and 4 are the work steps. Chapter 5 sums up, and Chapters 6–8 are reference lists. **The thesis-style results are in a separate document, `observations.md` / `observations.docx`.**

Some pictures were taken while the test was running. Others were taken afterwards by running the same test again, because I hadn't taken a screenshot the first time. The charts and coloured maps are drawn from the numbers recorded during the tests.

All times are on 10 November 2026 unless another date is given.

---

## Contents
1. [The test environments (the rooms the robot was tested in)](#1-the-test-environments-the-rooms-the-robot-was-tested-in)
2. [The basics: the words, the tools, and the robot](#2-the-basics-the-words-the-tools-and-the-robot)
3. [Part 1: getting the robot to work with the laser scanner only](#3-part-1-getting-the-robot-to-work-with-the-laser-scanner-only)
4. [Part 2: the laser misses tables and chairs, so I added a 3D camera](#4-part-2-the-laser-misses-tables-and-chairs-so-i-added-a-3d-camera)
5. [What I found out, and what is still open](#5-what-i-found-out-and-what-is-still-open)
6. [List of all problems and fixes](#6-list-of-all-problems-and-fixes)
7. [Reference: software versions and my files](#7-reference-software-versions-and-my-files)
8. [How to add new entries](#8-how-to-add-new-entries)

---

## 1. The test environments (the rooms the robot was tested in)

Before the story starts, here are the places where it happens. All tests ran in two simulated rooms: a simple one that comes with the robot, and an office that I built to be harder.

### Test room 1: the Husarion world (used in Part 1)

This room comes with the robot's software: a walled square of about 20 × 20 m with an H-shaped wall block and six teardrop-shaped pillars. Everything in it is tall and solid, so the laser scanner sees every obstacle completely. That makes it an easy room. I used it to get everything working.

![Husarion world from above](images/env_husarion_topdown.png)
*Figure 1.1: the Husarion world from above. The robot starts at the small dot just below the H.*

![Husarion world, oblique view](images/env_husarion_overview.png)
*Figure 1.2: the same room from the side. All walls and pillars reach from the floor up past the laser height.*

![ROSbot in the Husarion world](images/env_husarion_ground.png)
*Figure 1.3: the robot at its start point. There is no furniture, nothing low and nothing with thin legs.*

### Test room 2: the office (built by me, used from Step 3.7 on)

To get a realistic and harder room, I wrote a program that builds a 14 × 10 m office with 2.2 m high walls:
- **open-plan area:** 12 desks with 12 office chairs, a kitchenette (counter, fridge, water dispenser), a bookshelf and plants;
- **behind a dividing wall** with three doorways (1.1 m wide): a **meeting room** (large table, 6 chairs, TV), a **print room** (printer, desk, paper shelf) and a **manager's office** (desk, 2 chairs, cabinet).

I made it hard for the laser on purpose. Desks and tables stand on thin legs or side panels, and office chairs stand on a thin post with a flat round base. At 13 cm height the laser only hits these thin parts, but the robot can still crash into a table edge above them.

![Office world from above](images/env_office_topdown.png)
*Figure 1.4: the office from above. The open-plan area is on the left. On the right, from top to bottom: meeting room, print room, manager's office. The robot (small red mark) starts in the middle of the open-plan area.*

![Office world, oblique view](images/env_office_overview.png)
*Figure 1.5: the office seen from the side.*

![Open-plan area](images/env_office_openplan.png)
*Figure 1.6: the open-plan area. The laser only cuts through the desks' side panels and the chairs' thin posts.*

![Kitchenette](images/env_office_kitchen.png)
*Figure 1.7: the kitchenette and the bookshelf.*

![Meeting room](images/env_office_meeting_room.png)
*Figure 1.8: the meeting room. The big table stands on thin legs, so the laser hardly sees it.*

![Print room](images/env_office_print_room.png)
*Figure 1.9: the print room: printer, paper shelf, and a desk with a chair.*

![Manager's office](images/env_office_manager_office.png)
*Figure 1.10: the manager's office: desk, two chairs, cabinet and plant. Its centre was one of the robot's destinations in the navigation tests.*


### Test room 3: the robotics lab (built by me, from Step 4.32 on)

A 12 × 9 m robotics lab, the kind of room my problem statement talks about. I generated it with `scripts/make_lab_world.py`. It is hard for a 2D laser in new ways:
- **Main lab:** two lab benches along the wall and a large island bench, all on four thin legs. Lab stools are a thin post on a small base.
- **Robot-arm cell:** a fenced area. The laser sees only the fence posts every 60 cm; the camera also sees the rails.
- **Other furniture:** a tall cabinet, a red tool cabinet, and a mobile cart with a low shelf.
- **Storage room** (behind a wall with a 1.2 m doorway): open shelving racks, of which the laser sees only the four corner posts, and boxes on the floor.
- **Desk corner** (second doorway): two desks, office chairs, a whiteboard and a plant.

The robot starts in the open area of the main lab. Test objects for the "changed room": a chair north of the island, the 10 cm low box in the aisle next to the robot cell, boxes in front of the desk-corner door, a bin, a side table, and a person walking across the room.

### The "changed room": test objects added after the map was made

To test what happens when the room changes, I place these objects **after** the robot has learned its map, so they are not on it:

| Object | Position (m) | Why it's interesting |
|---|---|---|
| Wooden chair | (1.8, 0.0) | In the aisle; 4 legs, seat at 47 cm |
| Cabinet | (4.0, −0.8) | 0.6 × 0.4 × 0.8 m |
| Bin | (4.0, 1.1) | Round, 40 cm across |
| Chair | (4.3, 2.0) | Outside the meeting room |
| **Low box** | (2.4, 1.0) | **Only 10 cm tall, so it's lower than the laser and invisible to it** |
| Side table | (2.0, −3.6) | Top at 72 cm on 4 thin legs |
| Walking "person" | walks up and down at x = 3.0 | A 1.7 m tall cylinder moving at 0.4 m/s |

![Office with test objects from above](images/env_office_topdown_test_objects.png)
*Figure 1.11: the office with the test objects: wooden chair in the aisle, cabinet and bin near the print-room door, chair outside the meeting room, the low box, the side table (bottom left) and the "person" (red circle).*

![Test objects in the aisle](images/env_test_objects_aisle.png)
*Figure 1.12: the aisle the robot drives along, with the test chair, the low box and the person.*

![Low box close-up](images/env_test_lowbox_closeup.png)
*Figure 1.13: the 10 cm low box in the middle. The laser beam passes right over it. Behind it are the test chair, the person (red) and the robot.*

![Side table close-up](images/env_test_table_closeup.png)
*Figure 1.14: the side table. The laser only sees four small dots (the legs); the camera sees the table top.*

---

## 2. The basics: the words, the tools, and the robot

This chapter explains the words and programs that appear in the story, so that you can follow it without any background in robotics. If you already know them, you can skip straight to [Chapter 3](#3-part-1-getting-the-robot-to-work-with-the-laser-scanner-only).

### The words

| Word | What it means here |
|---|---|
| **Simulation (Gazebo)** | Everything so far ran in a computer simulation, like a video game with real physics. Gazebo shows the robot and the rooms in 3D. No real robot was used yet. |
| **ROS 2** | The standard software toolkit for robots. Small programs ("nodes") send each other messages, for example "here is the latest laser scan". |
| **ROSbot** | The robot: a small four-wheeled robot made by the company Husarion, about 20 cm wide. |
| **Lidar (laser scanner)** | A sensor that spins and measures distances with a laser all around the robot, 360°. It only measures **one flat slice**, here 13 cm above the floor. Anything above or below that slice is invisible to it. |
| **Depth camera (Intel RealSense D435)** | A camera that measures, for every pixel, how far away things are. So it sees in 3D, but only in front of the robot (87° wide). |
| **Odometry** | The robot estimates how far it moved by counting wheel turns. If the wheels slip, this estimate becomes wrong. |
| **Map** | A floor plan the robot builds itself: black = wall or obstacle, white = free floor, grey = not explored yet. |
| **SLAM** | "Simultaneous Localization and Mapping": building the map while driving through an unknown room, and knowing where you are in it at the same time. I used a program called **slam_toolbox**. |
| **Localization (AMCL)** | Working out where the robot is on a map it already has. AMCL makes many guesses ("particles") of where the robot could be. It keeps the guesses whose laser view best matches the map. |
| **Nav2** | The navigation software. You give it a goal point, and it plans a path and drives the robot there while avoiding obstacles. |
| **Costmap** | Nav2's own obstacle map, with a safety margin around every obstacle (light blue in the pictures). The robot avoids these areas. |
| **RViz** | A viewer that shows what the robot "thinks": its map, its laser data, its path, and where it believes it is. |
| **Frontier exploration** | My program that makes the robot explore by itself. It keeps driving to the edge between known and unexplored space until nothing unexplored is left. |
| **Transform ("map → odom")** | How the robot's position is passed between programs. If this information arrives too late, Nav2 refuses to drive or makes mistakes. |
| **Coordinates (x, y)** | Positions in metres. (0, 0) is where the robot starts. |
| **Run names** | Test runs have short names: **M** = mapping run (M1, M2, …), **N** = navigation test (N1–N4), **E** = map evaluation (E0, E1), **C** = control run for comparison. |
| **F-xx** | Problem number. Every problem is listed in [Chapter 6](#6-list-of-all-problems-and-fixes). |

### The main tools, explained simply

Think of the whole setup as a **robot in a video game**. One program is the game world, other programs are the robot's "brain", and one program lets me look inside the brain.

**Gazebo: the pretend world.**
- Gazebo is a 3D simulator. It draws the rooms, the furniture and the robot, and it calculates real physics: the wheels grip the floor, the robot can bump into things, and a box can block it.
- It also pretends to be the robot's sensors. It works out what the laser scanner and the camera *would* measure from where the robot stands, and sends that data out as if it came from real sensors.
- **Why I use it:** I can test for hours without a real robot. Nothing breaks, and I can move furniture, add a walking person or reset the robot with one command. I also always know the robot's **true position**, which a real robot can't tell me. I use that to check whether the robot's own guess is right.
- **How I use it:** it opens as a window showing the 3D world (Figure 2.1). I mostly just watch: is the robot driving, did it get stuck? My scripts place the test objects into it.

![Gazebo window](images/env_office_overview.png)
*Figure 2.1: Gazebo, showing the simulated office. This is the "real world" of the tests.*

**RViz: looking inside the robot's head.**
- RViz is a viewer. It doesn't simulate anything. It shows what the robot **believes**: its map, the laser points it currently sees, where it thinks it is, the path it plans, and the areas it wants to avoid.
- **Why I use it:** comparing RViz with Gazebo shows when the robot is wrong. If Gazebo shows the robot in the aisle but RViz shows it 3 m away, the robot is lost (as in Figure 4.20).
- **How I use it:** it opens as a second window (Figure 2.2). I can click a point on the map to send the robot there, or tell it where it starts.

![RViz window](images/n4_rviz_navigation_with_detections.png)
*Figure 2.2: RViz, showing what the robot "thinks": its map (black and white), the areas it avoids (blue and pink), and objects it has noticed (orange and red dots).*

**ROS 2: the messaging system that connects everything.**
- ROS 2 is not one program. It's a toolkit that lets many small programs talk to each other.
- Each program publishes messages on a named channel ("topic"), for example `/scan` for laser data or `/map` for the map. Any other program can listen to that channel.
- **Example:** Gazebo publishes the laser data → the map program listens and builds the map → Nav2 listens to the map and decides where to drive → Nav2 publishes driving commands → Gazebo moves the robot.

**slam_toolbox: the map maker.** It listens to the laser and the wheel movement, builds the map as the robot drives through an unknown room, and keeps track of where the robot is in it. It's used in the mapping phase.

**AMCL: the "where am I?" program.** Once a map exists, AMCL works out where the robot is on it by comparing what the laser sees with the map. It's used in the navigation phase.

**Nav2: the driver.** You give Nav2 a destination. It plans a route on the map, steers the robot around obstacles, and reports "succeeded" or "failed" at the end.

**My own programs.** These add what the standard tools don't do: exploring by themselves, turning camera pictures into 3D points, building the furniture map, finding new objects, and scoring maps. They are listed in [Chapter 7](#7-reference-software-versions-and-my-files).

**The start script (`rosbot.sh`).** Starting all these programs by hand takes about 5 terminal windows and many commands, in the right order. My script does it with one command, for example `./rosbot.sh map` to learn a map or `./rosbot.sh nav` for a navigation test.

### How one test runs, step by step

1. **Start:** `./rosbot.sh map`. Gazebo opens with the office and the robot; then the map program, Nav2 and RViz start.
2. **Learn the map (mapping phase):** my exploration program sends the robot to unexplored places. In RViz the map grows bit by bit. When nothing is left to explore, the map is saved.
3. **Change the room:** I stop everything, start `./rosbot.sh nav`, and add test objects that aren't on the map (chairs, a box, a walking person).
4. **Navigate:** I send the robot to destinations (for example the meeting room). AMCL keeps track of where it is, and Nav2 drives it there.
5. **Check:** after each trip I compare where the robot **really** is (from Gazebo) with where it **thinks** it is (from AMCL). The difference is the error, which is the main number in my thesis.

### How the robot learns a map

The robot repeats five things while it drives:
1. **Measure:** ten times a second, the laser measures the distance to everything around it at its height. That gives a "slice" of the room.
2. **Guess the movement:** the wheels and a motion sensor estimate how far the robot moved and turned. This guess slowly goes wrong, especially when the wheels slip.
3. **Fit the new slice onto the map ("scan matching"):** the map program (slam_toolbox) shifts and turns the new slice until it fits best with the walls already drawn. That corrects the wheel guess. It then draws the slice into the map: black where the laser hit something, white where the beam passed through (free floor), and grey where nothing has been measured yet.
4. **Fix old mistakes ("loop closure"):** when the robot comes back to a place it has seen before, the program notices how far it has drifted and straightens the whole map at once.
5. **Decide where to go next ("frontier exploration"):** my exploration program sends the robot to the border between known floor and unknown space, until no border is left. Then the map is saved.

Later, when the robot navigates on this map, it compares each new slice with the saved map to find itself (AMCL). If furniture has moved, the slice no longer fits well, and the robot can lose track of where it is. That is the problem of my thesis.

### How the camera builds a 3D furniture map

1. **From pixels to 3D points:** the depth camera gives the distance for every pixel. Using the camera's lens properties (the pinhole camera model), each pixel becomes a point in 3D space in front of the camera.
2. **Placing the points in the room:** each point is moved from the camera to the robot (using where the camera is mounted and how it is tilted), and then from the robot to the map (using where the map program says the robot is).
3. **A grid of small cubes:** the space from 3 cm to 1 m above the floor is divided into 5 cm cubes ("voxels").
4. **Collecting evidence for each cube:** a cube where a point lands gets a "hit", and every cube the camera's line of sight passes through gets a "miss". After about two net hits a cube counts as occupied. The evidence is capped, so a moved chair can be cleared again. Because this works in 3D, looking *under* a table clears the floor below it but keeps the table top.
5. **Flattening to a floor plan:** if any cube above a spot on the floor is occupied, that spot is marked as an obstacle. A table becomes a solid rectangle instead of four leg dots. This furniture map is then combined with the laser map.

### How to run the code

Everything starts from one script in the `slam-roma` folder. It opens all other windows by itself.

| Command | What it does |
|---|---|
| `WORLD=office ./rosbot.sh map` | The robot explores the office and learns the map (about 7 minutes) |
| `WORLD=office ./rosbot.sh nav` | The robot uses that map; the simulation, the viewer and the object detector open |
| `WORLD=office ./rosbot.sh obstacles add` | Puts chairs, a box and a table into the room (`obstacles move`: a walking person) |
| `WORLD=office ./rosbot.sh goto 5.8 3.0` | Sends the robot to a point (here: the meeting room) |
| `WORLD=office ./rosbot.sh eval` | Scores the maps against the real room |
| `./rosbot.sh stop` | Closes everything |

Put `TARGET=robot` in front to use the real robot instead of the simulation (steps in `robot/README.md`). `CAMERA=none` switches the camera off, and `ROBOT_MODEL=rosbot` uses the old, smaller simulated robot.

### The robot, its sensors and the computer

There are two robots in this story. Parts 1 and 2 (Steps 3.1–4.23) used a smaller simulated ROSbot. From Step 4.29 on, the simulation uses **the same robot as the real one in the lab**, the ROSbot XL, with the same laser, camera and settings.

| Part | Simulated ROSbot (Steps 3.1–4.23) | **Real robot, and the simulation from Step 4.29** |
|---|---|---|
| Robot | Husarion ROSbot: four wheels, drives like a tank. Treated by Nav2 as a circle with a 22 cm radius. | **Husarion ROSbot XL**, 33 × 29 cm, mecanum wheels (they can also drive sideways, but the navigation settings drive it like a tank). Nvidia Jetson Orin NX computer on board. |
| Laser scanner | Slamtec RPLIDAR S2: 3,000 measurements per turn, 5 cm–30 m, 13 cm above the robot's centre point. | **Slamtec RPLIDAR A2M12**: 1,600 measurements per turn, 20 cm–12 m, 10 turns per second, 16 cm above the robot's centre point. |
| 3D camera | Intel RealSense D435, 18 cm up, tilted 12° down. | **Intel RealSense D435** at the position written in `robot/robot.env` (still to be measured on the real robot). Tilted 12° down. |
| Both | Camera at 640 × 480 pixels, 15 pictures per second. Movement estimate from the wheels plus a motion sensor (gyroscope). | the same |
| Navigation settings | my own (DWB controller) | **the real robot's** (MPPI controller, top speed 0.3 m/s) |

![ROSbot in Gazebo](images/s1_repro_rosbot_closeup.png)
*Figure 2.3: the simulated ROSbot. The round sensor on top is the laser scanner. Behind the robot is a test cabinet.*

![ROSbot close-up in the office](images/env_rosbot_closeup.png)
*Figure 2.4: the ROSbot next to office chairs, for scale. It is lower than a chair seat.*

### The computer

| Item | Details |
|---|---|
| Laptop processor | Intel Core i9-12900H (20 threads) |
| Memory | 15 GB |
| Graphics card | NVIDIA GeForce RTX 3070 Ti Laptop. Gazebo probably did not use it and drew the 3D world with the processor instead, which is slower. |
| Simulation speed | about 0.6 × real time with the camera (1 simulated second took about 1.7 real seconds) |
| Operating system | Ubuntu 22.04 Linux |

**Important:** everything so far ran in simulation. I have a real RealSense camera and the program to start it is written, but it has **not been tested on real hardware yet**.

---

## 3. Part 1: getting the robot to work with the laser scanner only

*Session 1, 10 November 2026, 09:39–11:31*

### Step 3.1: Start the robot and the navigation software (09:39–09:47)

**Task:** Start the simulated robot, the navigation software (Nav2) and the viewer (RViz), following a four-step guide.

**Challenges faced:**
1. The guide's start file for Nav2 does not exist in the robot's software.
2. Nav2 could not find the robot: it looks for a robot part called `base_footprint`, but this robot calls it `base_link`.
3. The viewer crashed when started from my code editor (VS Code).
4. The viewer showed only the map and "Global Status: Error": the robot did not know where it was (Figure 3.1).

**How I resolved them:**
1. Used Nav2's standard start file with the map that comes with the Husarion room (F-S1-1).
2. Changed the name of the robot part in Nav2's settings to `base_link` (F-S1-3).
3. The editor passes its own settings to every program it starts, and those break the viewer. I clear them before starting the viewer (F-S1-2).
4. Told the robot its starting position. The first message was ignored, so I now send it several times until the robot appears on the map (F-S1-5).

**Result:** Robot, navigation and viewer all working (Figure 3.2).

![RViz before the start position was set](images/s1_rviz_before_initial_pose.png)
*Figure 3.1: the viewer before the robot knew where it was: only the map and "Error".*

![RViz with AMCL, lidar only](images/s1_repro_rviz_husarion_lidar_only.png)
*Figure 3.2: once it worked. Green dots are the robot's position guesses, red is the laser hitting the walls, blue and pink are the safety margins, and the line is the planned path.*

### Step 3.2: The computer was overloaded (09:50)

**Task:** Keep the setup running smoothly.

**Challenges faced:**
1. A "VS Code isn't responding" warning appeared. The real cause was that the computer was overloaded: the 3D simulation used almost four processor cores and drew the world without the graphics card.

**How I resolved them:**
1. Started the simulation from a normal terminal instead of the code editor, so the editor is no longer involved.

**Result:** No more freezes from the editor.

### Step 3.3: One command instead of four windows (09:51–09:53)

**Task:** Start everything with one command (`rosbot.sh`) instead of typing commands into four windows.

**Challenges faced:**
1. The script crashed immediately, because a strict safety setting in it conflicted with ROS's own start files.

**How I resolved them:**
1. Removed that setting (F-S1-6).

**Result:** One command starts every part in the right order and waits until each part is ready.

![ROSbot in Gazebo](images/s1_repro_rosbot_closeup.png)
*Figure 3.3: the simulated ROSbot started by the script. The round sensor on top is the laser.*

### Step 3.4: Understand how the robot knows where it is (09:56)

**Task:** Understand the localization method (AMCL), because it is the core of my thesis.

**Challenges faced:** None. This was a study step.

**What I learned:** AMCL keeps hundreds of guesses of the robot's position. It moves them with the wheel movement and scores each guess by how well the laser view matches the map. Bad guesses are dropped and good ones are copied. **So localization depends on the map matching what the laser sees, and that is exactly what breaks when a room changes.**

### Step 3.5: Send the robot to a point, and fix Nav2's settings (09:59–10:06)

**Task:** Add a command that sends the robot to a point (`goto X Y`), and check Nav2's settings.

**Challenges faced:**
1. Nav2 was listening for the robot's movement under the wrong name, so it did not know the robot's speed.
2. Nav2 used the raw laser data instead of the robot's cleaned-up version.
3. The area Nav2 watches around the robot was small and updated slowly.

**How I resolved them:**
1. Corrected the name.
2. Switched Nav2 to the cleaned-up laser data.
3. Enlarged the watched area from 3 × 3 m to 5 × 5 m, updated 10 times a second instead of 5.

**Result:** The robot drives to any point I give it.

### Step 3.6: The two-phase test in the Husarion room (10:07–10:27)

**Task:** Phase 1: let the robot learn the map by itself. Phase 2: add chairs, a cabinet, a bin and a walking person that are not on the map, and check that the robot still reaches its goal and notices them.

**Challenges faced:**
1. The new-object detector reported nothing at all.
2. One chair came out as four objects (one per leg), and objects standing still were called "moving".
3. The ready-made map of this room was shifted by 2 m compared with the simulated room.

**How I resolved them:**
1. For each laser scan, the detector needed to know where the robot was at that moment, but that answer always arrived a fraction of a second late, so every scan was thrown away. Scans now wait briefly for the answer (F-S1-9).
2. Points closer than 45 cm are grouped into one object. "Moving" now requires more than 60 cm of movement at more than 0.2 m/s (F-S1-10).
3. The robot always learns its own map instead of using the ready-made one (F-S1-11).

**Result:** Phase 1: 13 areas explored in about 6 minutes, with 98% of walls within 15 cm of their real position (Figure 3.4). Phase 2: the robot reached its goal and came back, and the detector found all four placed objects:

| Placed object | Found at | Labelled |
|---|---|---|
| Chair at (3.0, −1.7) | (2.9, −1.7) | still ✔ |
| Chair at (2.0, −4.0) | (1.9, −4.0) | still ✔ |
| Cabinet at (5.2, −2.9) | (5.0, −2.8) | still ✔ |
| Bin at (7.0, −3.9) | (6.8, −3.6) | still ✔ |
| Walking person | found, but counted as 2 people | moving |
| (nothing there) | a wall corner slightly off in the map | false alarm |

![Husarion learned map](images/s1_husarion_learned_map.png)
*Figure 3.4: the map the robot learned by itself in the Husarion room. The orange triangle is the start.*

![Husarion world in Gazebo](images/s1_repro_gazebo_husarion_world.png)
*Figure 3.5: the Husarion room with the robot and the test objects.*

### Step 3.7: The same test in a realistic office (10:51–11:18)

**Task:** Repeat the test in a harder, furnished office (Chapter 1), and write a program that scores the robot's map against the real room.

**Challenges faced:**
1. The meeting-room trip failed.
2. Furniture already on the map was reported as "new", about 30 cm off.
3. One chair was reported again and again.
4. The walking person "took over" the cabinet, so the cabinet seemed to move.
5. The same object was announced as "NEW" several times.

**How I resolved them:**
1. The goal was right next to a table leg, so I moved it 60 cm away (F-S1-12).
2. The robot only updated its position every 25 cm of driving and lagged behind. It now updates every 10 cm, and a point must be 40 cm (instead of 30 cm) from the map to count as new (F-S1-13).
3. The chair's legs were split into separate groups. Grouping within 45 cm again fixed it (F-S1-14).
4. Objects that have been seen standing still many times now stay "still" and only accept points very close to them (F-S1-15).
5. Repeat sightings are now added to the known object silently (F-S1-16).

**Result:** Mapping took 6.6 minutes. Judged by what a laser can see, the map was almost perfect: 99.4% of walls within 10 cm, and 97.5% of everything found (Figures 3.6, 3.7). All 8 of 8 trips succeeded, and the detector found exactly the 4 placed objects plus the walking person.

**What I noticed:** the laser only sees a slice 13 cm above the floor, so **desk tops, chair seats and table tops are missing from the map**. This led to Part 2.

![Office lidar map](images/s1_office_lidar_map.png)
*Figure 3.6: the office map learned with the laser only.*

![Office lidar map vs truth at lidar height](images/s1_office_lidar_map_vs_slice.png)
*Figure 3.7: the same map compared with the real room at laser height. Purple = correct, blue = missing, red = wrong. Desks appear only as two side panels, and chairs and tables only as their legs.*

---

## 4. Part 2: the laser misses tables and chairs, so I added a 3D camera

*Session 2, 10 November 2026, 12:36–14:50, and 11 November 2026*

### Step 4.1: Measure how much furniture the laser map misses (12:36–about 13:05)

**Task:** Put a number on the problem from Step 3.7.

**Challenges faced:**
1. My scoring program only compared the map with the laser's own slice, so it could not see the problem.
2. Scoring by the whole area of each piece of furniture was unfair, because no sensor can see inside a solid cabinet.

**How I resolved them:**
1. The scoring now compares the map with **everything between 3 cm and 1 m high**, which is what the robot can actually bump into.
2. It scores how much of each object's **outline** is in the map.

**Result (test E0):** the laser map holds only **26%** of the furniture outlines: chairs 0.9%, meeting table 5.4%, desks 44.1% (Figures 4.1, 4.2).

![Lidar map vs full footprint](images/e0_lidar_map_vs_full_footprint.png)
*Figure 4.1: the laser map compared with everything the robot can bump into. Blue = real furniture that is missing from the map.*

![Office chair bases](images/office_chair_bases_closeup.png)
*Figure 4.2: office chairs. The bases are below the laser and the seats are above it; the laser only sees the thin post.*

### Step 4.2: Plan how to use the camera

**Task:** Decide how to add my Intel RealSense 3D camera.

**Challenges faced:**
1. The camera sees only 87° in front of the robot, while the laser sees all around and far away. Using the camera for localization could make it worse.

**How I resolved them:**
1. Gave each sensor its own job. The **laser** keeps working out where the robot is. The **camera** finds the 3D shape of obstacles: it feeds Nav2's obstacle avoidance, builds a separate 3D furniture map, and helps the new-object detector.

### Step 4.3: Put the camera on the simulated robot (about 12:56–13:00)

**Task:** Mount a simulated RealSense D435 on the robot, 12° tilted down.

**Challenges faced:** None. The robot maker provides a simulated D435.

**Result:** The camera delivered colour and depth pictures straight away (Figures 4.3, 4.4).

![RealSense colour image](images/n4_realsense_color.png)
*Figure 4.3: the camera's colour picture: the cabinet in the manager's office and the walking "person" (red).*

![RealSense depth image](images/n4_realsense_depth.png)
*Figure 4.4: the same view as a depth picture. Brightness shows distance.*

### Step 4.4: Write the camera programs (about 13:00–13:05)

**Task:** Turn camera pictures into something the robot can use.

**Challenges faced:** None at this step. The problems appeared in the test runs below.

**What I built:**
- **Camera to 3D points:** turns each depth picture into 3D points and sorts them into floor, low obstacles (3–40 cm) and everything up to 1 m.
- **3D furniture map:** keeps evidence for every 5 cm cube of space (explained in Chapter 2).
- **Map merger:** adds the furniture map to the laser map.
- Two new test objects that the laser cannot handle: a table on thin legs, and a 10 cm low box.

![Camera vs lidar, top-down](images/n4_camera_vs_lidar_topdown.png)
*Figure 4.5: what each sensor sees, from above. Blue: the laser's slice. Orange: low obstacles seen by the camera. Grey: floor seen by the camera.*

### Steps 4.5–4.16: Twelve mapping runs to make the camera work (13:05–14:00)

**Task:** Learn the office map with the camera switched on.

**Challenges faced (one per run):**
1. **M1:** the furniture-map program crashed.
2. **M2:** Nav2 never started. Time "jumped back" 13,490 times.
3. **M3:** the robot gave up on most places. The camera program used more than four processor cores (412%).
4. **M4:** the robot got pushed against a wall and was "lost outside the building". The map program's position updates stopped arriving (Figure 4.7).
5. **M5:** suspected too much camera data (88 MB per second).
6. **C1 (comparison without camera):** I needed to know whether the delay is normal.
7. **M6:** the robot stood still in a room. I suspected the camera was inventing obstacles.
8. **M7:** every trip ended instantly with "position data too old", and the explorer repeated the same place 24 times.
9. **M8:** position updates still stopped for about 10 seconds at a time.
10. **M9:** the simulation didn't start at first. Then Nav2 reported about 20 trips as "succeeded" while the robot did not move.
11. **M10:** found the pattern. Only Nav2's driving part stopped receiving position updates, and only when camera points were in its obstacle map.

**How I resolved them:**
1. I had handed ROS a number in a format it rejects. I convert it first (F-01).
2. Leftover programs from an earlier test were sending a second clock. The stop command now closes all helper programs, and the script stops waiting after 10 seconds (F-02, F-03).
3. A maths library had started 30 threads, and one calculation was slow. I limited it to 1 thread and replaced the slow calculation, which brought it down to 69% of one core. I also switched off a second viewer (F-04, F-05; Figure 4.6).
4. and 5. Lowered the camera to 640 × 480 at 15 pictures per second, which are also the settings for the real camera. This helped, but did not solve it (F-07).
6. Without the camera, the delay was also about 3 seconds, but the robot drove fine. So a short delay is normal in this slow simulation. The real problem is that the updates sometimes **stop completely**.
7. Checked Nav2's obstacle map piece by piece: the camera's obstacles were real chair bases and desk panels (Figures 4.8–4.11). The real cause was the stopped position updates again.
8. and 9. Let the map program keep 10 waiting laser scans instead of 1, made Nav2 accept older position data (5 s, later 60 s), and made the explorer skip a place after 3 repeats (F-09).
10. The second Gazebo of a previous run was still running, so I stop and check before every start (F-10). Nav2's "success" is not proof of arrival, so from then on I **check every trip against the robot's true position** (F-08).
11. Root cause still open (F-06). **Workaround:** during mapping, Nav2 drives with the laser only, and the camera only builds the furniture map.

**Result (M11, 13:53–14:00):** the whole office mapped in 6.5 minutes. The furniture map added **10.8 m² of obstacles the laser never saw** (Figures 4.13, 4.14).

![CPU before and after](images/f04_cpu_before_after.png)
*Figure 4.6: processor use of the camera program before and after the fix.*

![SLAM transform lag](images/f06_slam_transform_lag.png)
*Figure 4.7: how old Nav2's position information was. With the camera (M4, M6) it sometimes stopped updating and kept getting older. Without the camera (C1) it stayed at about 3 seconds.*

![Local costmap with chair bases](images/m6_local_costmap_chair_bases.png)
*Figure 4.8: Nav2's obstacle map around the robot with the camera on. Black = obstacle, light blue = safety margin, red = robot. The blobs are real chair bases and desk panels.*

![Local costmap in the manager's office](images/m6_local_costmap_manager_office.png)
*Figure 4.9: the robot standing in the manager's office. Its spot is free and the doorway (left) is open.*

![SLAM map of the manager's office](images/m6_slam_map_manager_office.png)
*Figure 4.10: the robot's map of the manager's office at that moment.*

![Global costmap of the manager's office](images/m6_global_costmap_manager_office.png)
*Figure 4.11: Nav2's obstacle map of the whole area. The doorway is open.*

![Meeting room doorway in the global costmap](images/m10_global_costmap_meeting_room_door.png)
*Figure 4.12: the meeting-room door in Nav2's obstacle map is open, so the failures came from the driving part, not from the map.*

![RViz during mapping](images/m11_repro_rviz_mapping_in_progress.png)
*Figure 4.13: the viewer during the successful mapping run, with the camera's furniture map drawn on top of the laser map.*

![Office during mapping](images/m11_repro_gazebo_office_mapping.png)
*Figure 4.14: the office in the simulation during mapping.*

### Step 4.17: Is the map better with the camera? Test E1 (14:01) ✅

**Task:** Score the new map the same way as the old one.

**Challenges faced:** None.

**Result:**

| | Laser map, judged at laser height | Laser map, judged on everything 3 cm–1 m high | **Laser + camera map, judged on everything 3 cm–1 m high** |
|---|---|---|---|
| Correct (map points within 10 cm of a real object) | 99.8% | 99.9% | **99.9%** |
| Found (share of real obstacles in the map) | 91.6% | 60.3% | **85.9%** |
| Chairs (21) | 95.2% | 0.0% | **68.8%** |
| Meeting table | 100% | 1.2% | **86.9%** |
| Desks (14) | 95.8% | 42.8% | **82.9%** |
| All furniture (48) | 88.1% | 26.3% | **72.9%** |

The camera raises the furniture in the map from about a quarter to almost three quarters, without adding wrong obstacles (Figures 4.15–4.18).

![Furniture coverage chart](images/e1_furniture_coverage_chart.png)
*Figure 4.15: share of each furniture type in the map: laser only (blue) vs laser + camera (orange).*

![Lidar map vs footprint](images/e1_lidar_map_vs_full_footprint.png)
*Figure 4.16: laser-only map vs the real room. Blue = missing.*

![Merged map vs footprint](images/e1_merged_map_vs_full_footprint.png)
*Figure 4.17: laser + camera map vs the real room. Purple = correct. Desks, chairs and the meeting table are filled in.*

![Furniture map only](images/e1_furniture_map_only_vs_full_footprint.png)
*Figure 4.18: the camera's furniture map on its own.*

### Step 4.18: Navigation test N1 (14:01)

**Task:** Navigate on the new map with six test objects and a walking person, and let the detector use the camera.

**Challenges faced:**
1. The detector made 61 reports, and about 55 were fake 10 cm "objects" on the floor (Figure 4.22, left).

**How I resolved them:**
1. The robot tips very slightly when braking, which lifts the floor in the camera picture by a few centimetres. The detector now only uses camera points that are at least 6 cm high, at most 2 m away, and seen in 2 of the last 3 pictures (F-13).

**Result:** All 3 trips "succeeded" (not yet checked against the true position). The detector found the **low box that the laser cannot see**.

### Step 4.19: Navigation test N2 (14:04–14:07)

**Task:** Repeat the navigation test with the improved detector.

**Challenges faced:**
1. All detections were in the wrong places. The robot believed it was **9.3 m** away from its true position.
2. After a reset, all trips "succeeded" within milliseconds while the robot stood still.

**How I resolved them:**
1. Probable cause: the robot got stuck at the test chair, the wheels slipped, and its position estimate followed the wheels (F-14, not seen directly). I reset the robot to its true position.
2. The same fake success as in M9 (F-08). Every trip is now checked against the true position (F-12).

### Step 4.20: Navigation test N3, laser-only obstacle avoidance (14:10)

**Task:** Check whether the camera in Nav2's obstacle avoidance causes the trouble, by switching it back to the laser only.

**Challenges faced:**
1. **The robot drove into the 10 cm low box and got stuck.** The laser cannot see the box. The wheels kept turning, and the robot's position estimate drifted **4.5 m** from the truth. In a repeat, it drifted from 1.5 m to **3 m off in 36 seconds** (Figures 4.19, 4.20).

**How I resolved them:**
1. Put the camera back into the obstacle avoidance (next step) (F-15).

**Why it matters:** this is exactly the problem in my research question. An object that is not on the map blocks the robot, the wheels slip, the position estimate follows the wrong movement, and the laser no longer matches the map.

![Robot stuck at the low box](images/n3_repro_gazebo_robot_stuck_on_low_box.png)
*Figure 4.19: the robot stuck against the 10 cm box (brown, top left). The laser sees neither the box nor the chair base next to it.*

![RViz with drifted AMCL](images/n3_repro_rviz_amcl_drifted.png)
*Figure 4.20: the viewer at the same moment. The red laser points no longer line up with the walls, because the robot thinks it is about 3 m away from where it really is.*

### Step 4.21: Navigation test N4, the same scene with the camera on ✅ partly (14:15)

**Task:** Repeat N3 with the camera in the obstacle avoidance, checking every trip against the true position.

**Challenges faced:**
1. Two of the three trips found no path.
2. The cabinet was reported again under about 4 new numbers, and the person got a new number after each time it disappeared from view.

**How I resolved them:**
1. Probably a real blockage: the test chair leaves only about 37 cm on each side in a 1.2 m aisle for a 44 cm robot. Earlier laser-only maps did not contain the chair bases, so the robot simply drove over them. Not confirmed yet (F-16, open).
2. Not resolved yet (F-17, open).

**Result:**

| Trip | Nav2 said | True position | Robot's estimate | Error |
|---|---|---|---|---|
| To the meeting room | no path (gave up after 240 s) | (0.07, 0.00) | (0.06, 0.03) | 3 cm |
| To the manager's office | **succeeded (checked)** | (6.36, −3.30) | (6.27, −3.25) | 10 cm |
| Back to the start | failed | (6.40, −3.62) | (6.39, −3.53) | 9 cm |

**The robot always knew where it was to within 10 cm** (4.5 m in N3), because the camera saw the low box (Figure 4.21). The detector found every placed object, including the low box, plus the walking person as "moving", with no fake floor objects (Figure 4.22, right).

![Localization error N3 vs N4](images/n3_vs_n4_localization_error.png)
*Figure 4.21: how far off the robot's position estimate was after each trip. Orange: N3 (laser only), about 4.5 m. Blue: N4 (with camera), under 0.1 m.*

![Detections N1 vs N4](images/n1_vs_n4_detections_map.png)
*Figure 4.22: detector reports. Left: N1, 61 reports, mostly fake. Right: N4, 21 reports, all near real objects or on the person's path (green line).*

![RViz during N4](images/n4_rviz_navigation_with_detections.png)
*Figure 4.23: the viewer during N4, with the detected objects and their numbers (orange = still, red = moving person).*

![Gazebo during N4](images/n4_gazebo_office_with_test_objects.png)
*Figure 4.24: the office during N4, with the test objects and the walking person (red).*

### Step 4.22: Write the log and take the missing pictures (14:20–14:50)

**Task:** Document the work.

**Challenges faced:**
1. Some moments had no screenshot.

**How I resolved them:**
1. Ran the same setups again to take the pictures (the Husarion room, the mapping run, and the robot stuck on the low box). Before that I backed up the final maps, and afterwards I checked that they were unchanged.

### Step 4.23: Pictures of the test rooms (11 November 2026, 03:25–03:40)

**Task:** Photograph the two rooms and the test objects (Chapter 1).

**Challenges faced:**
1. The simulation window did not open.
2. The first close-up of the low box showed only a flat beige surface.

**How I resolved them:**
1. The same code-editor settings problem as in Step 3.1. I cleared those settings first (F-19).
2. The viewpoint was inside a desk, so I moved it into the open aisle.

### Step 4.24: Check the old robot project for reuse (11 November 2026)

**Task:** Find out whether my earlier robot project (`rosbotxl-full-version-main`) can be used to connect to the real robot.

**Challenges faced:**
1. The real robot is a different model from my simulation: a **ROSbot XL** with mecanum wheels, a Jetson Orin NX computer and an **RPLIDAR A2M12** laser.
2. Two of my programs always used the simulation clock, so they would wait forever on the real robot.
3. My stop command missed a detector that kept running in the background.

**How I resolved them:**
1. Confirmed that the robot software uses the same names as my programs for the laser data, the movement estimate and the robot's centre point, so the programs can be reused.
2. Added a switch (`USE_SIM_TIME=false`) and tested both settings.
3. Fixed the pattern the stop command looks for (F-20).

**Result:** The old project can be used. It starts the robot driver, the laser and Nav2 on the robot with one command.

### Step 4.25: One switch for simulation or the real robot (11 November 2026)

**Task:** Run the same code in the simulation and on the real robot.

**Challenges faced:**
1. "Use the simulation clock" was written into eight places in the start script.

**How I resolved them:**
1. Replaced all eight with one setting that follows a single switch: `TARGET=sim` (default) or `TARGET=robot`.

### Step 4.26: Prepare the files that run on the robot (11 November 2026)

**Task:** Decide what runs on the robot and what runs on the laptop, without changing the old project.

**Challenges faced:**
1. The camera's raw pictures (about 9 MB per second) are too much for Wi-Fi.
2. The old project should stay untouched, because it works and others use it.
3. The old project's notes say that installing software failed, because the ROS download key had expired.
4. The robot's model does not include the camera's position.
5. I cannot build software containers on my laptop, because I lack the Docker access rights.

**How I resolved them:**
1. The camera driver and my camera program run **on the robot**. Only small point clouds go over Wi-Fi.
2. All new files live in my folder (`robot/`) and are added on top of the old project when it starts.
3. My camera container fetches the current download key first.
4. The camera position is set in one settings file (`robot/robot.env`).
5. Checked on the laptop that my files combine correctly with the old project's. The container itself must be built on the robot.

### Step 4.27: Robot commands in the start script (11 November 2026)

**Task:** Make `map`, `save`, `nav`, `stop` and the other commands work on the real robot.

**Challenges faced:**
1. A robot driving by itself in a lab needs supervision.
2. The laptop was not on the robot's network for testing.

**How I resolved them:**
1. On the real robot I drive by hand at 0.2 m/s during mapping. Autonomous exploration only runs when asked for (`map --explore`). `stop` stops the robot's software as well, so the motors stop too.
2. Made every robot command check the connection first, with a clear message: *"Robot 192.168.10.158 does not answer. Is this laptop on the robot's Wi-Fi?"*

### Step 4.28: A pre-flight check, and testing without the robot (11 November 2026)

**Task:** Be able to see, before the robot moves, that everything works.

**Challenges faced:**
1. The laptop and the robot are two computers with separate clocks. If those differ, they reject each other's data.
2. The robot was not available for testing.

**How I resolved them:**
1. Wrote a pre-flight check (`check`). It shows PASS, WARN or FAIL for the laser, the wheel movement, the robot's position, the camera and Nav2, and it measures whether the two clocks agree.
2. Tested everything I could in the simulation. The simulation still works after the changes, the check passes and measures the camera correctly (Figure 4.25), and a deliberately wrong clock gives FAIL.

**Still to test on the robot:** building the camera container, my settings in the robot's older Nav2 version (1.1.12), and whether problem F-06 also happens there.

![Pre-flight check in the simulation](images/robot_check_in_simulation.png)
*Figure 4.25: the pre-flight check against the simulation: every item passes.*

### Step 4.29: Make the simulated robot the same as the real one (11 November 2026)

**Task:** Make the simulation use the same robot, sensors and settings as the real robot.

**Challenges faced:**
1. The simulation used a smaller robot, an RPLIDAR S2 laser, and my own navigation settings.
2. The real robot's settings expect fresh data within 0.25 s, but the simulation runs at about 0.6 × real time and its map program lags a few seconds.
3. The earlier results should stay reproducible.

**How I resolved them:**
1. Switched to Husarion's ROSbot XL model with mecanum wheels and the real **RPLIDAR A2M12** (1,600 measurements per turn, 12 m range). The camera position is read from the same settings file as the real robot, and the simulation uses the real robot's navigation and mapping settings.
2. A small program makes the simulation's settings from the robot's files at every start, and changes only what the slow simulation needs: more patience for old data, and a longer scan queue.
3. `ROBOT_MODEL=rosbot` still runs the old robot, and the XL's maps go into their own folder.

**Result:** The simulated ROSbot XL drove 1 m with Nav2. Gazebo confirmed that it really arrived, and its own position estimate was off by only **2 cm** (Figures 4.26, 4.27).

![Simulated ROSbot XL](images/xl_sim_rosbot_xl.png)
*Figure 4.26: the simulated ROSbot XL with mecanum wheels and the RPLIDAR A2M12.*

![Camera view of the simulated XL](images/xl_sim_camera_view.png)
*Figure 4.27: the camera's view on the simulated XL is clear: the robot's own body is not in the picture.*

### Step 4.30: Find out where the sensors sit on the real robot (11 November 2026)

**Task:** Find the position and direction of the laser and the camera on the real robot.

**Challenges faced:**
1. The old project does not record them. The camera only has a placeholder at the robot's centre, and the laser position is hidden inside Husarion's software box.
2. The photo of the real robot (Figure 4.28) shows the laser near a corner and the camera on a mast about 25–30 cm up, different from my guess.
3. The real colour camera is **55.6°** wide at 640 × 480 (from a measurement in the old project), but the simulation used 69°.

**How I resolved them:**
1. and 2. Wrote the laser and camera positions into `robot/robot.env` as clearly marked "not measured" values, to be measured on the robot. Camera height and tilt can be computed from the flat floor the camera sees, and the laser's direction can be checked by turning the robot in front of a wall.
3. Recorded the measured 55.6° for the simulation. The depth camera's width will be read from the real robot.

**Why it matters:** a laser turned by only 2° puts points 17 cm off at 5 m, and a camera tilted 2° wrongly makes the floor look 7 cm high at 2 m. Both would make results worse for reasons that have nothing to do with the changed room.

![The real ROSbot XL](images/real_rosbot_xl_photo.png)
*Figure 4.28: the real ROSbot XL (photo from the old project): the laser puck near a corner of the top plate, and the camera on a mast.*

### Step 4.31: Write a "how to run" guide (15 November 2026)

**Task:** Write one guide that says which hardware is needed, how to run the system, and what to watch while it runs.

**Challenges faced:**
1. The information was spread over the start script, the robot guide (`robot/README.md`) and this log.

**How I resolved them:**
1. Collected it in one file, `docs/run_script.md`. It has three parts: the hardware lists (simulation only, and the real robot), the commands in order, and what to do before, during and after a run, including when to stop the robot immediately.

**Result:** One page to follow on the lab day.

### Step 4.32: A new room, and one script for the whole test (15 November 2026)

**Task:** Build a new test room (a robotics lab, Chapter 1), and write one script that runs the complete test from map building to navigation in the changed room, with a report at the end.

**Challenges faced:**
1. The building blocks of the office (walls, desks, chairs) were inside the office program and could not be reused.
2. Until now, every step of a test (mapping, scoring, adding objects, sending goals, checking the true position, taking screenshots) was started by hand.
3. A test result must not depend on Nav2's "goal reached" message (F-08).

**How I resolved them:**
1. Moved the building blocks into a shared file (`scripts/world_parts.py`). The office is rebuilt from it, and I checked that the office file comes out byte-for-byte identical to before. The lab uses the same blocks plus new ones: lab bench, stool, safety fence, robot arm, shelving rack and cart.
2. Wrote `full_test.sh`. With one command (`./full_test.sh lab`), it learns the map, scores it against the true room, adds the test objects and the walking person, drives a tour of goals, and writes a report (`results/full_<room>_<date>/report.md`) with tables and screenshots.
3. The tour program (`goal_tour.py`) compares, after every goal, the robot's own position estimate with its **true position** from Gazebo, and records whether it **really** arrived.

**Result:** see Step 4.33.

### Step 4.33: First full test in the lab (15 November 2026, 10:08–10:45)

**Task:** Run the complete test in the new lab with the ROSbot XL and the camera: map building, map scoring, the changed room, and the navigation tour with true-position checks.

**Challenges faced:**
1. Run 1 stopped after map scoring. The script looked for score pictures ending in `.png`, but they are saved as `.ppm`.
2. The lab map scored only 39% of walls within 10 cm. The scoring compared the lab map with the **office** layout: the office file name was written into the scoring command.
3. The scoring still cut the room at the old robot's laser height (13 cm). The ROSbot XL's laser is at 16.4 cm (read from Gazebo).
4. Run 2 crashed at the first goal. My program read Gazebo's model number ("Model: [332]") as the robot's position.
5. **Run 3: the robot got stuck and lost itself.** None of the 4 goals was reached. The robot stood next to the lab stools near the bench row, and its own position estimate drifted 3.1 m, then 3.9 m, then 4.0 m from its true position.
6. Nav2's log shows problem F-06 again: Nav2's copy of the "map → odom" position correction froze at simulation time 72.6 s, and at 300 s it was still the same. 1,451 "transform data too old" errors.
7. The automatic Gazebo screenshots showed a fixed far-away view, not the robot.

**How I resolved them:**
1. The script converts the `.ppm` pictures to `.png`, and a missing picture no longer stops the test (F-21).
2. The scoring now uses the room that is being tested (F-22). With the right room, the lab scores were sensible (table below).
3. The scoring cuts the room at 16.4 cm for the ROSbot XL and at 13 cm for the old robot (F-22).
4. The program now reads only the bracketed lines with three numbers (F-23). I tested it on the running robot: it gave the right position.
5. and 6. **Not resolved yet** (F-24, F-06). The probable chain:
   - the stool bases (3 cm high) are too low for both sensors; the camera only marks obstacles from 3 cm up;
   - the robot touched them and its wheels slipped;
   - Nav2's position updates were frozen (F-06), so it could not correct itself, and the estimate drifted.

   Two differences from the earlier N4 test, where this worked: the XL uses the real robot's **MPPI controller**, which needs much more processing than DWB, and Nav2 runs all its parts in one process. To be found out with a controlled experiment (see "Ideas and plan" in Chapter 5).
7. The tour now moves Gazebo's view to the robot before every screenshot.

**Result (run 3):**

| | Laser alone, judged at laser height (16.4 cm) | Laser alone, judged on everything 3 cm–1 m high | **Laser + camera** |
|---|---|---|---|
| Walls within 10 cm | 99.7% | 99.8% | **99.9%** |
| Real outlines found | 96.8% | 66.8% | **92.6%** |
| Stools (6) | 100% | **0%** | **92.9%** |
| Lab benches (3) | 97.9% | 37.1% | **97.4%** |
| All furniture (28) | 87.0% | **37.0%** | **80.6%** |

Mapping took 4.5 minutes. The map result repeats the office result in a second room: the laser alone holds about a third of the furniture, and the laser + camera map about four fifths.

The navigation tour failed. The robot got stuck and lost after the first goal, with a localization error of 3–4 m (all 4 goals timed out; the estimate stayed 3.1–4.0 m off). This is the same failure as N3, "robot blocked → wheels slip → robot lost", even with the camera switched on. **The robot does not notice that it is lost. That is the most important open problem.**

![Lab: laser-only map vs truth](images/lab_map_vs_truth.png)
*Figure 4.29: the lab, laser-only map compared with the true room at laser height. Purple = correct, blue = missing, red = wrong.*

![Lab: laser + camera map vs truth](images/lab_map_combined_vs_truth.png)
*Figure 4.30: the lab, laser + camera map compared with everything 3 cm–1 m high. The benches, stools and cart are now filled in.*

![Lab: robot lost](images/lab_robot_lost_rviz.png)
*Figure 4.31: the viewer during the lab tour, after the robot got stuck. Its estimated position and the real position are about 4 m apart.*

### Step 4.34: Getting ready for the full test on the real robot (18 November 2026)

**Task.** Make the full test (map → changed room → navigation tour → report) run on the real ROSbot XL, not only in the simulation, and list everything needed for it.

**Challenges faced.**
1. In the simulation the "true position" comes from Gazebo. A real robot has no Gazebo, so there was no way to measure the localization error automatically.
2. On the real robot, someone has to tell the robot where it starts by clicking in RViz. Every click is a little different, so runs could not be compared fairly.
3. The robot drives by itself during the tour. A person must be ready at the emergency stop before every trip.
4. My old robot project only showed the robot's data through Foxglove and a web page. It never read the robot's data directly on the laptop over Wi-Fi, so it was not known whether that works.
5. While testing, the laser-only simulation of the ROSbot XL did not start at all (problem F-25).

**How I resolved them.**
1. **Tape crosses on the floor as the true position.** While mapping, I stop at 3–5 spots, stick a tape cross under the robot's centre (one arm pointing the way it faces), and type a name. A new small program saves the robot's map position for each cross. After each goal of the tour, I measure how far the robot's centre is from the cross (cm forward and cm to the left along the arms). From that the program works out the true position and the localization error, the same numbers the simulation gives.
2. **The `start` cross sets the start position.** The robot is put on the `start` cross and one command tells it where it is. No more clicking, so every run begins the same way.
3. **The tour waits for Enter before each trip.** Typing `s` skips a goal and `q` ends the tour.
4. **A clear message when the connection fails.** If the robot runs but the laptop sees none of its data, the script prints the network settings of both sides next to each other and says what to change.
5. **Laser-only simulation fixed.** The robot's launch only accepts a fixed list of set-up names. The laser-only set-up now uses the allowed name "custom" in its own folder.
6. **One guided script, `./robot_test.sh`.** It does the whole test and tells the person what to do at each step. The list of things needed and the run instructions are in `docs/run_script.md`.

**Result.** I tested every new part in the simulation, using the same robot data as on the real robot:
- recording a mark, then setting the start position from it;
- the tour to the marks with typed-in measurements;
- the report.

The robot reached both marks (localization error 0.10 m and 0.04 m), and the report table came out correctly (Figure 4.32). Without the robot, the script stops with a clear message ("Robot does not answer. Is this laptop on the robot's Wi-Fi?").

Not tested yet, because it needs the robot: the Wi-Fi connection to the robot's data, the camera on the robot, and the whole script from start to end.

Side note: in this dry run the lab with the **laser only** reached both (short) goals. With the camera in the obstacle map, the lab tour in Step 4.33 reached none. This fits the suspicion that F-06 is linked to the camera, but two short goals are not proof. The controlled experiment is still needed.

![Dry run of the real-robot test in the simulation](images/robot_test_dryrun_rviz.png)
*Figure 4.32: dry run of the real-robot test in the simulation. The robot has reached the tape mark "by the door" ("reached", 0.00 m remaining).*

---

## 5. What I found out, and what is still open

### Findings
1. **The laser-only map misses most furniture.** It contains only 26% of the furniture outlines (chairs 0%, meeting table 1%), even though it looks 99.8% correct when judged by what a laser can see. (Steps 4.1, 4.17)
2. **Adding the 3D camera raises this to 73%** (chairs 69%, table 87%, desks 83%), without adding wrong obstacles. (Step 4.17)
3. **An object the laser can't see can make the robot lose track of where it is.** Stuck on a 10 cm box, the robot's wheels slipped and its position estimate drifted 4.5 m. With the camera on, the same scene kept the error under 0.1 m. (Steps 4.20, 4.21)
4. **The camera lets the robot find new objects the laser can't see** (like the low box) and track walking people, once floor noise is filtered out. (Steps 4.18, 4.21)
5. **Nav2's "success" message cannot be trusted on its own.** Every test has to check the robot's true position. (Steps 4.14, 4.19)

### Still open
- **F-06:** with the camera in the obstacle avoidance, Nav2's driving part sometimes stops receiving position updates in the simulation. The exact cause isn't known yet. The workaround is laser-only obstacle avoidance during mapping, which means the robot can bump into low objects while mapping.
- **F-16:** the blocked aisle is not yet confirmed. **F-17:** objects get new numbers after being out of view. **F-14:** the cause of the 9 m error isn't confirmed.
- **Simulation only.** The simulated camera has very simple noise. A real camera has typical errors: stray points at edges, and holes on black or shiny surfaces. The slow simulation (about 0.6 × real time) probably makes timing problems worse than on a real robot.
- The camera results come from one office and one mapping run.
- **Real robot:** the robot setup is ready but not yet tested on the robot (Steps 4.24–4.29). The positions and directions of the laser and the camera still have to be measured (Step 4.30).
- The numbers for Part 1 come from my notes at the time, because those log files were overwritten later.

### Ideas and plan (from the discussion on 15 November 2026)

**Why the robot is unpredictable in new rooms.** Looking back over all runs, every serious failure came from one of three causes. None of them is specific to one room, so tuning settings for each new room will not fix them:

| Cause | Where it happened | Why it is general |
|---|---|---|
| **A. Late position data:** Nav2's position updates freeze when the computer is overloaded (F-06) | camera mapping runs (Steps 4.5–4.16), the lab tour (4.33) | Can happen in any room whenever the computer is too busy |
| **B. Obstacles that no sensor sees:** the 10 cm box (N3), the 3 cm stool bases (lab) | Steps 4.20, 4.33 | Any object lower than the camera's obstacle threshold, or invisible to the laser |
| **C. The robot does not notice that it is lost:** wheels spin, the estimate drifts, and nothing stops it | Steps 4.19, 4.20, 4.33 | No room-specific setting can fix this; the robot needs a self-check |

**Honest note on method.** Until now I fixed each failure when it appeared ("trial and error"), and some restarts were caused by my own untested scripts. From now on: test each piece on its own first, change one thing at a time, and repeat runs to get statistics.

**Sensor fusion: where it stands today.**

| Level | Fused? | How |
|---|---|---|
| Obstacle avoidance | **yes**, laser + camera | Both feed Nav2's obstacle map |
| Map | **yes**, laser + camera | Laser map + camera furniture map, merged |
| Object detection | **yes**, laser + camera | The detector uses both point sets |
| Movement estimate | **yes**, wheels + IMU | Extended Kalman Filter (EKF) |
| **Localization** | **no**, laser only | AMCL uses only the laser and the movement estimate; the camera plays no part |

That gap explains cause C. When the robot is stuck, the wheels say "moving" and AMCL follows them. The camera could see that nothing moves, but nothing asks it.

**Ideas to make the robot work reliably in any room:**
1. **Find the real cause of F-06 with a controlled experiment.** Run the same lab test while changing one thing at a time: camera obstacles on/off, MPPI vs DWB controller, Nav2 in one process vs separate processes. Measure processor load and how old the position data is.
2. **Visual odometry from the RealSense, fused into the EKF.** Estimate the robot's movement from how the camera picture changes, and use it next to the wheels and the IMU. When the camera sees nothing move while the wheels turn, the estimate stops drifting. A ready-made tool exists (for example RTAB-Map's RGB-D odometry). This is one of the thesis methods (EKF, visual features).
3. **Wheel-slip detection.** Compare the wheels with the camera and the IMU. If they disagree, stop and report "slipping" instead of pushing on.
4. **Health monitor: "am I lost?"** Watch four things:
   - how old the position data is;
   - how confident AMCL is (how spread out its guesses are);
   - how well the current laser scan matches the map;
   - wheel slip.

   If any goes bad: stop, then relocalize. This answers the research question directly: detect unreliable LiDAR, keep a stable pose, recover.
5. **Relocalization with visual features.** Remember what places look like, so a lost robot can recognise where it is again.
6. **Define what the sensors can see.** Measure the smallest obstacle the camera reliably detects, and choose the floor threshold on purpose (now 3 cm in the simulation, 5 cm on the real robot) instead of by trial.
7. **Camera depth as an extra laser line for AMCL.** Possible, but the camera only sees 87° in front, so it adds little. Lowest priority.
8. **Test with statistics instead of single runs.** Several rooms (office, lab, more), randomly placed test objects, 5–10 repeats each. Report success rates and error spreads, comparing "laser only" with "laser + camera fusion".

**Proposed order:** 1 (F-06 cause) → 2 (visual odometry in the EKF) → 3 and 4 (slip detection, health monitor) → 8 (repeated tests in several rooms). 5–7 later, if time allows.


---

## 6. List of all problems and fixes

| No. | Step | What happened | Why | Fix | Status |
|---|---|---|---|---|---|
| F-S1-1 | 3.1 | The guide's start file for navigation was missing | It doesn't exist in this robot's software | Used Nav2's standard start file | Fixed |
| F-S1-2 | 3.1 | Viewer crashed / "VS Code not responding" | The code editor passes its own settings to programs it starts | Clear those settings first | Fixed |
| F-S1-3 | 3.1 | Nav2 couldn't find the robot | Robot centre point has a different name | Changed the name in Nav2's settings | Fixed |
| F-S1-4 | various | A helper command closed itself by mistake | A "stop programs" command matched its own name | Run such commands from a script file | Worked around |
| F-S1-5 | 3.1 | Viewer showed "Error", robot not on the map | Start position not set; first message ignored | Send the start position several times | Fixed |
| F-S1-6 | 3.3 | Start script crashed immediately | A strict script setting conflicts with ROS | Removed that setting | Fixed |
| F-S1-7 | 3.6 | Reading the laser's settings timed out | Slow way of reading them | Read them from the live laser data | Worked around |
| F-S1-8 | 3.6 | My programs couldn't load ROS | A Python safety option hid ROS | Don't use that option for my own ROS programs | Fixed |
| F-S1-9 | 3.6 | Detector reported nothing | Position for each scan arrived slightly late | Scans wait briefly for it | Fixed |
| F-S1-10 | 3.6 | One chair = 4 objects; still objects called "moving" | Grouping and "moving" rule too loose | Group within 45 cm; stricter "moving" rule | Fixed |
| F-S1-11 | 3.6 | Ready-made map didn't match the room | That map is shifted 2 m | Robot learns its own map | Fixed |
| F-S1-12 | 3.7 | Meeting-room trip failed | Goal right next to a table leg | Moved the goal | Fixed |
| F-S1-13 | 3.7 | Known furniture reported as new | Position updated too rarely | Update every 10 cm; 40 cm rule | Fixed |
| F-S1-14 | 3.7 | Same chair reported again and again | Chair legs split into groups | Group within 45 cm again | Fixed |
| F-S1-15 | 3.7 | Person "took over" the cabinet | Objects too easily swapped | Long-seen still objects stay still | Fixed |
| F-S1-16 | 3.7 | Same object announced as "NEW" twice | Repeat sightings | Added silently to the known object | Fixed |
| F-S1-17 | 3.7 | Help text showed an extra line | Small script bug | Fixed the text reading | Fixed |
| F-01 | 4.5 | Furniture program crashed | Number in a format ROS doesn't accept | Convert the number | Fixed |
| F-02 | 4.6 | Nav2 never started; time "jumped back" 13,490 times | Two programs sending the clock (leftovers) | Stop command closes all helpers | Fixed |
| F-03 | 4.6 | Start script waited forever | A status check hung | 10 s time limit | Fixed |
| F-04 | 4.7 | Camera program used 4+ processor cores | Too many threads; slow calculation | 1 thread; fast calculation (now 69% of one core) | Fixed |
| F-05 | 4.7 | Two viewer windows | Robot's start file opens one too | Switched that one off | Fixed |
| F-06 | 4.8–4.15, 4.33 | Nav2's driving part stops getting position updates; trips fail | **Unknown.** Only with camera points in the obstacle avoidance; not processor load, not the laser | Lower camera rate; more patience; exploration waits; **laser-only avoidance while mapping** | Open (worked around) |
| F-07 | 4.9 | Too much camera data | 1280 × 720 at 30 per second ≈ 88 MB/s | 640 × 480 at 15 per second | Fixed |
| F-08 | 4.14, 4.19 | "Goal reached" while the robot didn't move | Nav2 says "success" when it can't use its position data | Check every trip against the true position | Guarded against |
| F-09 | 4.12 | Same exploration point sent 24+ times | Fake successes never counted as failures | Skip a point after 3 repeats | Fixed |
| F-10 | 4.14 | Simulation didn't start | Old Gazebo still running; start too slow | Stop, check, restart | Worked around |
| F-11 | 4.16 | Second map save failed | Unneeded repeat save | None needed (first save fine) | Harmless |
| F-12 | 4.19 | "Success" messages not trustworthy | F-08 and F-14 | Every trip checked against the true position | Fixed (test rule) |
| F-13 | 4.18 | About 55 fake floor objects | Robot tips slightly when braking; camera noise | Only points ≥ 6 cm high, ≤ 2 m away, in 2 of 3 pictures | Fixed |
| F-14 | 4.19 | Robot 9.3 m off from where it thought it was | Probably stuck and wheels slipping at the test chair (not seen) | Reset to the true position | Cause likely, not confirmed |
| F-15 | 4.20 | Robot stuck on the low box; 4.5 m off | Laser-only avoidance can't see a 10 cm box | Camera in the obstacle avoidance (N4: under 0.1 m) | Fixed by the camera |
| F-16 | 4.21 | Two trips in N4 found no path | Probably the aisle really is too narrow with the test chair | Not yet (move the chair; smaller safety margin) | Open |
| F-17 | 4.21 | Cabinet reported again; person gets new numbers | Objects forgotten when out of view | Not yet | Open |
| F-18 | 4.14 | Helper command closed itself again | Same as F-S1-4 | Script files | Worked around |
| F-19 | 4.23 | Simulation window didn't open | Same code-editor settings problem as F-S1-2 | Clear those settings first | Fixed |
| F-20 | 4.24 | A new-object detector kept running after "stop" | It was started with a different path than the stop command looked for | Stop command now matches both | Fixed |
| F-21 | 4.33 | Full test stopped after map scoring | Score pictures are `.ppm`, script looked for `.png` | Convert the pictures; a missing picture no longer stops the test | Fixed |
| F-22 | 4.33 | Lab map scored only 39% of walls | Scoring always used the office layout and the old robot's 13 cm laser height | Scoring uses the tested room, and 16.4 cm for the ROSbot XL | Fixed |
| F-23 | 4.33 | Tour crashed reading the true position | Gazebo's model number "[332]" was read as a position | Read only lines with three numbers | Fixed |
| F-24 | 4.33 | Robot stuck near the lab stools, 3–4 m lost, all goals timed out | Probably: 3 cm stool bases too low for the sensors, wheel slip, and frozen position updates (F-06) | Not yet: controlled experiment, then the health monitor and visual odometry (Chapter 5) | Open |
| F-25 | 4.34 | Laser-only simulation of the ROSbot XL did not start | The robot's launch accepts only fixed set-up names; "lidar" is not one of them | Laser-only set-up is now "custom" in its own folder (`robot_config_lidar`) | Fixed |

---

## 7. Reference: software versions and my files

### Software versions
| Software | Version |
|---|---|
| ROS 2 | Humble |
| Nav2 (navigation) | 1.1.20 |
| slam_toolbox (map building) | 2.6.10 |
| Gazebo (simulation) | Ignition Fortress 6.18.0 |
| ros_gz (link between ROS and Gazebo) | 0.244.26 |
| RealSense camera model | 4.58.4 (model only; the real camera driver is not installed yet) |
| Python libraries | numpy 1.26.3, scipy 1.8.0, matplotlib 3.5.1 |
| Husarion robot software | rosbot_ros 0.15.2, husarion_components_description 0.0.2, husarion_gz_worlds 0d61d49 |

### My files (in the folder `~/slam-roma`)
| File | What it does |
|---|---|
| `rosbot.sh` | The one start script: `map` (learn the map), `nav` (navigation test), `obstacles` (add test objects), `goto X Y` (send the robot somewhere), `eval` (score the map), `stop`. `WORLD=office` picks the office; `CAMERA=none` switches the camera off. |
| `scripts/frontier_explorer.py` | Makes the robot explore by itself |
| `scripts/new_object_detector.py` | Finds new objects that aren't on the map (laser, plus camera if on) |
| `scripts/obstacles.py` | Places the test objects and the walking person |
| `scripts/make_office_world.py` | Builds the office room |
| `scripts/eval_map.py` | Scores the robot's map against the real room |
| `scripts/depth_obstacles.py` | Turns the camera's depth picture into 3D points |
| `scripts/furniture_mapper.py` | Builds the 3D furniture map |
| `scripts/merge_maps.py` | Combines the laser map and the furniture map |
| `config/` | Settings for Nav2, the map program and the viewer |
| `robot_config/`, `overlay/` | Puts the camera on the robot, at the lower resolution |
| `launch/realsense_d435.launch.py` | Starts the real camera (not tested yet) |
| `docs/build_docx/build.sh` | Makes the Word version of this log |
| `scripts/make_sim_config.py` | Makes the simulation's settings from the real robot's (Step 4.29) |
| `scripts/robot_check.py` | Pre-flight check (Step 4.28) |
| `robot/` | Everything for the real robot: settings (`robot.env`), robot commands, camera container, lab-day guide (Steps 4.24–4.28) |
| `full_test.sh` | Full simulation test: map, scoring, changed room, tour, report (Step 4.33) |
| `robot_test.sh` | Guided full test on the real robot (Step 4.34) |
| `scripts/goal_tour.py` | Drives the tour and compares the estimate with the true position (Gazebo, or tape marks on the real robot) |
| `scripts/robot_marks.py` | Records tape marks while mapping; sets the start position from the `start` mark (Step 4.34) |
| `scripts/make_report.py` | Writes the test report |
| `robot_config_lidar/` | Laser-only set-up of the simulated ROSbot XL (made by `make_sim_config.py`, F-25) |

---

## 8. How to add new entries

Every new piece of work is added as a numbered step in this format, in short and clear words:

```
### Step <chapter>.<n>: <the task, in a few words> (<date, time>)

**Task:** what I tried to do, and why.

**Challenges faced:**
1. what went wrong or was difficult

**How I resolved them:**
1. what I did about challenge 1, and whether it worked (F-xx)

**Result:** what came out, with the important numbers (checked against the true position).

![short description](images/<name>.png)
*Figure X.Y: what the picture shows.*
```

Rules:
- Failed tests are written down too.
- Every problem gets a line in [Chapter 6](#6-list-of-all-problems-and-fixes). Lines are never deleted; only their status is updated, with the date.
- Every step gets at least one picture where possible, ideally taken while it happens.
- New equipment or software versions go into Chapters 2 and 7; new rooms or test objects go into Chapter 1.
- New results and what they mean go into the observations document (`observations.md`).
