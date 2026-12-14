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

### Step 4.35: New office map, then: does the robot notice objects that are not in the map? (18 November 2026, 14:40–15:00)

**Task.** Let the robot learn the office map again by itself (with the ROSbot XL settings), then put six objects in the room that are not in the map, drive the robot past them, and check whether the detector finds each one.

**Challenges faced.**
1. The first two mapping runs were stopped before the explorer had finished, so no map was saved. The map is only written at the end ("Phase 1 done").
2. The tour first reported a localization error of about 6.5 m at every goal. That was wrong: I had started the tour by hand without telling it where the robot was placed in the office. Gazebo measures from the room's corner, and the map starts where the robot was placed (4 m, 5 m), so every "true" position was shifted by that amount (problem F-26).
3. The way back to the start timed out: the robot stopped 0.46 m short, after 13 recovery manoeuvres, next to the chair that was placed in the aisle near the start.

**How I resolved them.**
1. The third mapping run was left running until it finished on its own (about 10 minutes).
2. I corrected the three measurements by the placement point. The tour program now looks up the placement point of the room by itself, so starting it by hand gives the right numbers too.
3. Not fixed. It is the known behaviour near obstacles close to a goal (see F-24).

**Result.**
- **Map:** the laser map shows the walls, doors and three rooms cleanly. The camera added 3,353 cells (8.4 m²) of furniture: desk tops, chairs and the meeting table.
- **Detection: all 6 objects were found**, each within 0.15–0.58 m of where it really stood. This includes the 10 cm box that the laser cannot see:

| Object placed | True position (m) | Found at (m) | Distance |
|---|---|---|---|
| Chair in the aisle | (1.8, 0.0) | (1.66, −0.04) | 0.15 m |
| Box by the print-room door | (4.0, −0.8) | (3.65, −0.79) | 0.35 m |
| Bin | (4.0, 1.1) | (3.70, 1.11) | 0.30 m |
| Chair outside the meeting room | (4.3, 2.0) | (4.09, 2.08) | 0.22 m |
| Low box (10 cm, below the laser) | (2.4, 1.0) | (2.62, 0.93) | 0.23 m |
| Side table (only thin legs) | (2.0, −3.6) | (1.52, −3.92) | 0.58 m |

The side table was reported as three separate small objects (its legs), which gives 8 reports for 6 objects. No moving objects were reported, which is correct: nobody walked in this run.
- **Localization:** the error after the corrected measurements was 0.14 m, 0.11 m and 0.14 m. The robot really arrived at the meeting room and the manager's office. In the office room with these changes, the robot stayed well localized, unlike in the lab (Step 4.33).

![Office detection test in RViz](images/office_detect_rviz.png)
*Figure 4.33: RViz after the office tour. The orange circles are the objects the detector reported as new; the camera's furniture map is drawn on top of the laser map.*

### Step 4.36: Does the robot notice a walking person? (18 November 2026, 15:02–15:12)

**Task.** In the office, with the new map and no other test objects, let a simulated person walk back and forth (along x = 3 m, from y = −4 m to +4 m, 0.4 m/s) about 3 m from the standing robot. Check whether the detector reports it as a **moving** object, and how well it follows it.

**Challenges faced.**
1. My first try ran right after the static-object test. The person was found, but its position stopped updating after about 60 s, and the six static objects were still in the room, so the result was mixed up. I stopped everything and redid the test from a clean start.
2. After "stop", two RViz windows stayed open, waiting for Enter (problem F-28).
3. On the first restart, Nav2 did not come up (it timed out waiting for AMCL; the log showed nothing useful). A second clean restart worked.
4. One person was reported as **four** different moving objects (problem F-27).

**How I resolved them.**
1. Clean redo: navigation only, then only the walking person. Every 10 s I wrote down the person's true position from Gazebo and what the detector reported.
2. The stop command now also closes the windows that wait for Enter.
3. Stopping everything (including the background ROS helper) and starting again. Noted; it did not happen again.
4. Not fixed yet. The cause is understood: whenever the person walks out of the robot's view (behind the desks, or more than about 2.2 m along the walk), the detector loses it. When the person comes back, the detector starts a new track instead of recognising the same person. The old tracks also stay in the list.

**Result.**
- **The person was detected as moving every time it was in view**, and never as a static object. While it was tracked, the reported position was within about 0.25 m of the true one along the walk (Figure 4.34).
- **No false alarms:** the furniture in the room was not reported as new (0 static objects).
- **Weak points:**
  - one person became 4 tracks (F-27);
  - at the far ends of the walk the person was not seen at all, because desks hid it and the distance was larger;
  - when the person stopped walking, it was still listed as "moving", because the label comes from how it moved before.
- **Meaning for the thesis:** the robot can tell a moving person apart from new furniture. To count people or follow one person over time, the detector would need to re-recognise a track that comes back into view.

![Walking person: true position vs detector](images/office_moving_person.png)
*Figure 4.34: the walking person's true position (grey line) and the detector's reports (dots, one colour per track). In the grey bands the person was out of view. Each new colour means the detector started a new track for the same person.*

### Step 4.37: Walking person again, this time with the robot driving (18 November 2026, 15:14–15:18)

**Task.** Repeat Step 4.36 properly. The robot drives its office tour (meeting room → manager's office → start), while the person walks back and forth across the robot's path. RViz stays open, so the detection can be seen live.

**Challenges faced.**
1. In Step 4.36 the robot only stood still; I had not sent it anywhere. That is not the real situation: the robot must notice people while it is moving.
2. RViz had closed by itself during Step 4.36, so nothing could be seen on the screen, although the detector was working (it kept sending the markers).

**How I resolved them.**
1. A clean restart, then the person walks and the tour runs at the same time. Every 10 s I recorded the true position of the person and of the robot, and what the detector reported. Every 40 s I took an RViz screenshot.
2. I checked that RViz was running before starting, and the screenshots show it was open the whole time.

**Result.**
- **The person was detected as moving while the robot was driving.** It was seen in 11 of the 14 samples; the 3 misses were when it was at the far ends of its walk, behind desks. While tracked, the reported position was on average 0.51 m from the true one (at most 0.88 m). This is worse than with the robot standing still (about 0.25 m), mostly because the person moves on between the detector's update and the sample.
- In RViz the person appears as a red cylinder labelled "#1 moving 0.3 m/s", with a red trail of where it walked (Figure 4.36).
- **One person became 3 tracks** this time (F-27, still open).
- **2 static reports where no test object was placed** (at (8.8, 0.8) and (6.0, 4.4)). Most likely furniture that the map caught only partly. They are false alarms for this test.
- **Navigation:** Nav2 reported all 3 goals as reached. The robot really arrived at the manager's office and the start (localization error 0.14 m and 0.08 m). At the meeting room it stopped 0.39 m from the goal with a localization error of 0.46 m. The person crossing its path did not make it lose its position.

![Walking person while the robot drives](images/office_moving_person_driving.png)
*Figure 4.35: the person's true position (grey), the detector's reports (dots, one colour per track) and the robot's own movement (orange, dashed) while it drove the tour.*

![RViz while the robot drives and the person walks](images/office_moving_driving_rviz.png)
*Figure 4.36: RViz 40 s into the run. In the middle, the walking person as a red marker ("#1 moving 0.3 m/s") with its red trail. Top left, the robot in the meeting room, and an orange static report.*

### Step 4.38: Learning the office map again: the map came out bent (19 November 2026, 02:45–02:59)

**Task.** Let the robot learn the office map once more by itself, exactly as on 18 November (Step 4.35).

**Challenges faced.**
1. The robot finished on its own and saved the map, but the map is **bent**: the top part of the office (the meeting room and the top wall) is turned by a few degrees, and some walls appear twice (Figure 4.37).
2. The scores confirm it. Walls within 5 cm of the true position: **74%** (18 November: 87%). Within 10 cm: **83%** (18 November: 96%). The camera map was bent the same way, because it is placed on top of the laser map.

**How I resolved them.**
1. Before starting I had saved the 18 November map in `maps/xl/backup_office_20261118/`, so the good map was not lost.
2. The cause is not known yet. Same room, same settings, same program, but a different result. Most likely the map program lost track of the robot's turning somewhere on the way, and it did not notice and correct it when it came back to a place it knew. Logged as problem F-29.

**Result.** The same set-up can give a good map one day and a bent one the next. For the thesis this means:
- a map must always be checked (by eye or with the score) before it is used for navigation tests;
- for comparisons between runs, every run must use the same, checked map.

![Good and bent office map](images/office_map_bad_vs_good.png)
*Figure 4.37: left, the office map from 18 November (walls straight). Right, the map from 19 November: the top part is turned and some walls appear twice.*

**Redo (03:00–03:12).** I kept the bent map in `maps/xl/bent_office_20261119/` and let the robot learn the office once more, with nothing changed. This time the map came out straight again: **86%** of walls within 5 cm and **95%** within 10 cm, almost the same as on 18 November (87% / 96%). The camera added 3,987 cells (10.0 m²) of furniture. This map is now the active office map.

So out of three runs with the same set-up, one map came out bent. The fault appears only sometimes, which makes it harder to find. Because of this, every map is scored before it is used.

![Three office maps](images/office_map_three_runs.png)
*Figure 4.38: the three office maps side by side: 18 November (good), 19 November first try (bent), 19 November redo (good again).*

### Step 4.39: Finding objects that are not in the new office map (19 November 2026, 03:15–03:24)

**Task.** Use the new office map from Step 4.38 (the redo). Put the six test objects in the room, let the robot drive its tour (meeting room → manager's office → start), and check whether it finds each object as "new and not moving".

**Challenges faced.**
1. The side table touches the floor only with four thin legs, so it can show up as several small objects.
2. There are more reports than objects. Some objects were reported twice, and one report shows something that is not there.

**How I resolved them.**
1. I compared every report with the true object positions (and, for the table, with its four legs). I drew both on the learned map (Figure 4.39).
2. Each extra report was sorted into one of three groups: a second report of the same object, a table leg, or a real false alarm.

**Result.**
- **All 6 objects were found**, including the 10 cm box that the laser cannot see:

| Object placed | Found at (m) | Distance from the true position |
|---|---|---|
| Chair in the aisle (1.8, 0.0) | (2.06, 0.12) | 0.29 m |
| Box by the print-room door (4.0, −0.8) | (4.00, −0.87) | 0.07 m |
| Bin (4.0, 1.1) | (4.10, 1.10) | 0.10 m |
| Chair outside the meeting room (4.3, 2.0) | (4.38, 1.89) | 0.14 m |
| Low box, 10 cm (2.4, 1.0) | (2.63, 0.93) | 0.24 m |
| Side table (2.0, −3.6) | all 4 legs, each within about 0.25 m | – |

- **13 reports for 6 objects:**
  - the 4 table legs, each reported separately;
  - one more report between the table legs, wrongly marked as "moving";
  - the box and the low box were each reported twice;
  - **1 real false alarm**, at (−0.7, 3.8), where nothing was placed. It was seen only 29 times, against hundreds of times for the real objects.
- **Compared with Step 4.35** (the 18 November map): all objects were found both times. This time all four table legs were found (before: three), but there were more double reports.
- **Navigation:** Nav2 reported all 3 goals reached. The robot really arrived at the meeting room and the manager's office (localization error 0.17 m and 0.12 m). At the start it stopped 0.32 m away (error 0.26 m), right next to the chair in the aisle.
- **Meaning for the thesis:** with a good map, the robot reliably notices what is new in the room. The weak point is the counting: one object can become several reports. Merging reports that are close together and seen together would fix most of this.

![Test objects vs detections on the learned map](images/office_static_detect_map.png)
*Figure 4.39: the new office map with the six test objects (blue squares; for the table, its four legs) and what the robot reported (orange: new static object; red: wrongly marked as moving).*

![RViz after the tour](images/office_static_detect_rviz.png)
*Figure 4.40: RViz after the tour. The orange markers are the objects the robot reported as new.*

### Step 4.40: Office map, fourth run (19 November 2026, 03:57–04:09)

**Task.** Let the robot learn the empty office map once more, and check whether it comes out straight (problem F-29).

**Challenges faced.** The fault from Step 4.38 (a bent map) appears only sometimes, so every new map has to be checked before it is used.

**How I resolved them.** I saved the previous good map in `maps/xl/good_office_20261119_redo/` first. After the run I scored the new map against the true room and looked at it.

**Result.** The map came out straight, and it is **the best office map so far**:

| Office map | Walls within 5 cm | Walls within 10 cm | Room outline found |
|---|---|---|---|
| 18 Nov | 87% | 96% | 94% |
| 19 Nov, 1st try (bent) | 74% | 83% | 97% |
| 19 Nov, redo | 86% | 95% | 89% |
| **19 Nov, 4th run (now active)** | **88%** | **98%** | **96%** |

The camera added 3,451 cells (8.6 m²) of furniture: desks, chairs and the meeting table are filled in. So far, **1 of 4 runs** gave a bent map.

### Step 4.41: Finding the test objects with the fourth office map (19 November 2026, 04:11–04:17)

**Task.** Repeat the object test from Step 4.39 on the new, best-scoring office map (Step 4.40): the same six objects in the same places, the same tour.

**Challenges faced.**
1. There were **5 false alarms** this time (Step 4.39: 1), although this map scored best against the true room.

**How I resolved them.**
1. I looked up which real furniture stands next to each false alarm:
   - two are next to the plant at the top;
   - one each is next to a chair, the fridge and a desk.

   All are places where the robot drove close by on this tour. This map's camera layer holds less furniture (8.6 m²) than the previous map's (10.0 m²). So parts of real furniture that are **not in the map** look "new" to the detector. Logged as problem F-30.

**Result.**
- **All 6 objects were found again**, closer than before:

| Object placed | Distance from the true position (Step 4.39 → now) |
|---|---|
| Chair in the aisle | 0.29 m → **0.11 m** |
| Box | 0.07 m → 0.13 m |
| Bin | 0.10 m → 0.15 m |
| Chair outside the meeting room | 0.14 m → **0.07 m** |
| Low box, 10 cm | 0.24 m → 0.32 m |
| Side table | 4 legs → **3 of 4 legs** (each within 0.16 m) |

- **13 reports:** 8 belong to the six objects, and **5 are false alarms** (Figure 4.41). No object was wrongly called "moving" this time.
- **Navigation: best tour so far.** The robot really arrived at all 3 goals, with localization errors of 0.19 m, 0.11 m and 0.06 m.
- **Comparison of the three object tests:**

| Test | Map | Objects found | Reports | False alarms |
|---|---|---|---|---|
| Step 4.35 | 18 Nov | 6 of 6 | 8 | 0 |
| Step 4.39 | 19 Nov redo | 6 of 6 | 13 | 1 |
| Step 4.41 | 19 Nov 4th run | 6 of 6 | 13 | 5 |

- **Meaning for the thesis:** finding the objects is reliable: 6 of 6 every time. The number of false alarms depends on **how much of the real furniture made it into the map**. A map can score well on walls and still be missing parts of furniture. So the furniture layer of the map should also be checked, not only the walls. And reports should only count when they are seen often enough.

![Detections and false alarms on the fourth office map](images/office_static_detect_map2.png)
*Figure 4.41: the fourth office map. Blue squares: the test objects. Orange: reports that match a test object. Red crosses: false alarms, each next to real furniture (plant, chair, fridge, desk) that is only partly in the map.*

### Step 4.42: Walking person with the fourth office map, robot driving (19 November 2026, 04:19–04:23)

**Task.** Repeat the moving-object test from Step 4.37 on the fourth office map: the person walks back and forth across the robot's path, while the robot drives its tour.

**Challenges faced.**
1. The small helper that writes down the positions every 10 s had been in a temporary folder, which was cleared overnight. The tour had already started without it.
2. While I was stopping everything at the end, my stop command matched its own name and ended itself (exit code 144). Everything else was still running.

**How I resolved them.**
1. I rewrote the helper as a permanent project script (`scripts/track_sampler.sh`) and started it during the run. The first sample came 20 s late; 14 samples were still recorded.
2. I ran the normal stop command again and checked that nothing was left running. Lesson: never stop a program by a name that also appears in the stop command itself.

**Result.**
- **The person was detected as moving in 11 of 14 samples while the robot drove.** The 3 misses were at the far ends of the walk, behind the desks. Average distance from the true position: **0.49 m** (at most 0.88 m). This is almost the same as Step 4.37 (11 of 14, 0.51 m), so the result repeats.
- **One person became 4 tracks** (Step 4.37: 3). Problem F-27 is still open.
- **2 static false alarms**, both next to furniture: one in the meeting room, one in the manager's office.
- **Navigation:** the robot really arrived at all 3 goals (localization errors 0.16 m, 0.15 m and 0.05 m). The walking person did not disturb it.

![Walking person, fourth office map](images/office_moving_person_driving2.png)
*Figure 4.42: the person's true position (grey), the detector's reports (dots, one colour per track) and the robot's own movement (orange, dashed).*

### Step 4.43: How much computing power does the system need? (19 November 2026, 04:24–04:31)

**Task.** Measure the CPU load and memory of every part of the system, to estimate whether the robot's own computer (Jetson Orin NX) can run its share.

**Challenges faced.**
1. In the simulation, the simulator itself (Gazebo) uses the most CPU, but it does not exist on the real robot. It must be counted separately.
2. The simulation runs **slower than real time**: 0.43× while mapping and 0.37× while navigating. So the programs get less data per second than on the real robot, and the measured load is **too low** for real use.
3. The laptop's processor (Intel i9-12900H, 20 threads) is much faster per core than the Jetson's.

**How I resolved them.**
1. A small measuring program (`scripts/cpu_profile.py`) samples every program once per second for 90 s. It groups the programs by what they do and by where they run on the real robot: **robot**, **laptop**, or **simulation only**.
2. I measured two situations: **map building** (exploring, SLAM, camera furniture map) and **navigation** (tour with a walking person and the detector). I also measured the simulation's speed in each.
3. For the real robot, I scaled the measured load up by the simulation's slow-down (÷ 0.43 or ÷ 0.37). This is a rough upper estimate, because not all work grows with the data rate.

**Result.**

| | Measured in the simulation | Estimated at real speed |
|---|---|---|
| **Robot side**, map building | 2.4 laptop cores, 0.6 GB | about **5.5 laptop cores** |
| **Robot side**, navigation | 1.7 laptop cores, 0.35 GB | about **4.5 laptop cores** |
| **Laptop side**, map building | 2.0 cores, 0.5 GB | about 4.6 cores |
| **Laptop side**, navigation | 0.9 cores, 0.45 GB | about 2.5 cores |
| Simulation only (Gazebo) | 4–5 cores, 1.5 GB | – (not on the robot) |

- **The biggest parts on the robot side:**
  - Nav2 (0.8–1.2 cores in the simulation; the controller and the costmaps);
  - the camera processing (0.5–0.6 cores);
  - the drivers with the wheel odometry (0.3–0.4 cores).
- **Map building (slam_toolbox) is cheap:** 0.15 cores.
- **Memory is not a problem:** under 1 GB on each side. The Jetson has 8–16 GB.
- **The laptop is fine:** even the estimate at real speed uses less than a quarter of its 20 threads.
- **The Jetson may be too slow.** It has 6–8 cores, and each is roughly 2–3 times slower than a laptop core (a rule of thumb, not measured). The estimate of 4.5–5.5 laptop cores would then fill **9–16 Jetson cores**. That is more than it has. On top of that comes the camera driver on the robot, which this test did not include.
- **Meaning for the thesis:** this is an estimate, not a measurement on the robot, but it shows where the risk is. If the real robot is overloaded, position updates arrive late. That is exactly the kind of fault seen in the simulation as F-06. Ways to lower the load, if needed:
  - no camera in Nav2's obstacle map (`CAMERA_COSTMAP=false`);
  - fewer camera pictures per second;
  - a lighter Nav2 controller.

  The first job on the real robot is to measure its real load (with the Jetson's own tool `tegrastats`).

![CPU load per part of the system](images/cpu_load.png)
*Figure 4.43: CPU load of each part of the system, measured in the simulation (100 = one laptop core fully busy). Blue: runs on the robot. Orange: runs on the laptop. Grey: simulation only.*

### Step 4.44: On the real robot, no data arrived outside the containers (19 November 2026)

**Task.** Start the robot stack on the real ROSbot XL with `rosbot.sh` and receive its data on the laptop.

**Challenges faced.**
1. The containers started and the lidar was spinning, but **no data arrived outside the containers**: neither on the laptop nor on the Jetson itself. The pre-flight check failed on every line.

**How I resolved them.**
1. **Cause.** ROS 2's default network layer (Fast DDS) sends data between programs on the same computer through **shared memory**, not over the network. Each Docker container has its own private shared memory. Programs outside can see that a topic exists, but its messages stay inside the container. My old robot project starts the containers without the two settings that prevent this. Husarion's own robot set-up has them (I found them in their example files):
   - `ipc: host`: all containers share one memory space;
   - a "UDP only" Fast DDS profile: data always goes over the network, which works across machines.
2. **Fix.** Our add-on file `robot/compose.slamroma.yaml` now gives these settings to every robot container: driver, micro-ROS, lidar and Nav2. The camera container (`robot/compose.camera.yaml`) gets them too. `ROS_DOMAIN_ID` comes from `robot/robot.env` and is used on both the robot and the laptop, so both are always on the same "channel". My old project's files stay unchanged.
3. **Tests on the laptop:**
   - the combined settings files are valid, and all 5 containers get the new settings;
   - a program using the "UDP only" profile was received by a normal ROS 2 program.

**Result.** The fix is ready, but **not yet tested on the robot** (the laptop was not on the robot's network). Next time in the lab:
1. `TARGET=robot ./rosbot.sh stop`
2. `TARGET=robot ./rosbot.sh map` (this copies the new settings to the robot and restarts the containers)
3. `TARGET=robot ./rosbot.sh check`

### Step 4.45: Matching the laptop's network settings to the robot's working ones (29 November 2026)

**Task.** I collected the settings I really use with the ROSbot XL: the list of Docker services the robot always runs, its settings file, its change log, and the network settings with which I can see the robot's data (`dds_settings.txt`). I compared them with what my start script uses.

**Challenges faced.**
1. Most things already matched: the same robot services (driver, micro-ROS, lidar, Nav2), the same filtered laser topic, the same MPPI controller, no topic name prefix, and SLAM chosen by my script. One thing was different: my working settings tell Fast DDS to use **only the network (UDP)**, never shared memory. My script set this rule only inside the robot's containers, not on the laptop.

**How I resolved them.**
1. My settings file `robot/robot.env` now uses the same rule on the laptop (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`). It also clears two older settings that could override it. Inside the robot's containers I kept the "UDP only" profile file from Step 4.44. The robot's software images are from February 2024, and their Fast DDS may be too old to understand the new setting. The error message for "no connection to the robot" now also prints this setting.
2. Test on the laptop: with the new settings, a test program's messages were received by a normal ROS 2 listener (Fast DDS 2.6.12 on the laptop understands the setting).

**Result.** The laptop now uses the same network settings that work with the robot. This is still **not tested on the robot itself** (F-31).

### Step 4.46: Changing the camera to a Luxonis OAK-D stereo camera (9 December 2026)

**Task.** Replace the Intel RealSense D435 with a **Luxonis OAK-D** stereo depth camera, in the simulation and in the real-robot set-up, and check that object detection still works.

**Challenges faced.**
1. Husarion's simulated OAK-D (model "CAM11", an OAK-D Pro) sends 1280×720 pictures 30 times per second and sees **nothing closer than 1 m**. That floods the simulation (the same problem as with the D435 earlier) and would hide every obstacle near the robot.
2. The first try to start the simulation failed: "Unable to parse the value of parameter robot_description as yaml". A comment I had written into the robot model contained `slam-roma: ...`, and the launch program reads the whole robot model as YAML, where `word: ` has a special meaning.
3. The camera's frames were called `oak_...` instead of `camera_...`, so the rest of my programs could not find it.
4. On the real robot, the OAK-D driver's standard start file also starts its own robot-model publisher on `/robot_description`. That would replace the ROSbot's own robot model in RViz.
5. My first object test ran the **lab** tour in the office: the robot drove to lab goals, and the "localization error" was 3.1 m everywhere. The tour program reads the room from `ROSBOT_WORLD_NAME` (set by `rosbot.sh`), not from `WORLD`, which I had set. 3.1 m is exactly the distance between the start points of the two rooms (√(2.0² + 2.4²)), so the robot's own localization was fine.
6. In the next run the robot wedged itself between a plant pot and a wall on the way to the meeting room. The path planner then refused to plan ("Starting point in lethal space") and all escape moves failed (Figure 4.43).

**How I resolved them.**
1. In my copy of Husarion's camera models (`overlay/`) the OAK-D now matches the settings the real camera will use:
   - depth picture 640×400, 15 times per second (the "400P" mode of the two black-and-white cameras);
   - field of view 72° across (data sheet), so the focal length is f = 320 / tan(36°) ≈ 440 pixels;
   - closest distance 0.35 m. A stereo camera measures depth from the shift (disparity) d between the two pictures: z = f·B / d, with B = 7.5 cm between the lenses. The largest shift the camera can search is 95 pixels, so the closest distance is 440 · 0.075 / 95 ≈ 0.35 m;
   - noise 1.5 cm. The depth error grows with the square of the distance: Δz ≈ z² / (f·B) · Δd. With "subpixel" matching, Δd = 1/8 pixel, this gives 0.4 cm at 1 m, 1.5 cm at 2 m (the detector's range) and 3.4 cm at 3 m. Gazebo can only add the same noise at every distance, so I used the value at 2 m.
   - The depth topic has the same name as on the real camera (`/camera/stereo/image_raw`).
2. I removed the colons from my comments.
3. The camera entry in the robot model now has `name: camera`.
4. On the real robot, `launch/oakd.launch.py` starts the driver directly. The driver itself publishes where the camera is, using the camera's factory calibration. Settings: `config/oakd.yaml` (depth only, no colour, 400P, 15 Hz, subpixel on). The camera container now installs the OAK-D driver as well.
5. The tour program now also understands `WORLD=office`. The wrong run is kept as `results/INVALID_..._wrong_world`.
6. I repeated the test from a fresh start.

`CAMERA=oakd` is now the default. `CAMERA=realsense` still gives the old camera, so all earlier results can be repeated.

**Result.** The same test as in Steps 4.35–4.41 (same six objects, same map, same tour):

| | D435 (Step 4.41) | OAK-D |
|---|---|---|
| Objects found | 6 of 6 | 6 of 6 |
| Reports | 13 | 9 |
| False alarms | 5 | **0** |
| Goals really reached | 3 of 3 | 2 of 3 (one stop 0.30 m off) |
| Localization error | 0.06–0.19 m | 0.10–0.26 m |

- The 10 cm low box was found, but only barely: seen 34 times (the other objects: 330–1,200 times). The OAK-D sees a narrower area (72° instead of 87°) and nothing closer than 0.35 m, so low things near the robot are in view for a shorter time.
- The side table's 4 legs became 4 reports, one of them wrongly "moving" (as before, F-27).
- One of two runs got stuck (F-32). So far this happened only once with the OAK-D; more runs are needed to say whether the narrower view makes it more likely.

![RViz after the OAK-D tour](images/oakd_detect_rviz.png)
*Figure 4.42: RViz at the end of the OAK-D tour. The camera's obstacle points (red) and the detected objects (orange).*

![Robot stuck between a plant pot and a wall](images/oakd_stuck_plant.png)
*Figure 4.43: the first OAK-D run. The robot drove itself between the plant pot and the wall and could not get out (F-32).*

### Step 4.47: A demo video: the robot learns the map, then finds new objects (9–10 December 2026)

**Task.** Make a short video for my professor: the robot learns the empty office by itself, then new objects are put into the room, and the robot finds them.

**Challenges faced.**
1. `ffmpeg` (the usual video tool) is not installed.
2. The normal RViz view is zoomed in on the robot, and it is turned differently from Gazebo's view.
3. During the tour, the tour program turns Gazebo's camera onto the robot for its own screenshots, so the room view was lost halfway through.
4. In the first take, the robot found all 6 objects but also reported **about 25 false alarms**. Most lay in lines along walls. The map was not the reason: it was the best office map so far (93% of walls within 5 cm), and its furniture layer was as complete as the previous map's (72% vs 69% of the furniture outline). The robot's position estimate was off by up to 0.31 m during this tour. That is close to the detector's 0.40 m limit, so parts of real walls can look "new".
5. The second take failed: the robot never moved. Right after Nav2 started, the controller could not get a fresh map → odom transform ("extrapolation into the past") and rejected every path (the same kind of problem as F-06).

**How I resolved them.**
1. A new program, `scripts/record_video.py`, grabs the Gazebo and RViz windows once every 1–2 seconds, puts them side by side with a caption, and writes an MP4 video with OpenCV (H.264). At 15 pictures per second, the video runs 15–30 times faster than real time.
2. A copy of the RViz settings, `config/video.rviz`, shows the whole office, turned like Gazebo's top view. `RVIZ_CFG=config/video.rviz` selects it, and `./rosbot.sh rviz` (new) opens RViz again. Gazebo's camera is set to look straight down from 15.5 m.
3. New setting `GZ_FOLLOW=0`: the tour program leaves Gazebo's camera alone.
4. and 5. I kept the mapping part of the first take and recorded the object part again on the same map. The third attempt worked.

**Result.**
- The video is `results/video_20261209/slam_roma_demo.mp4` (39 s). It has three parts: (1) learning the map (9.6 minutes of driving), (2) six new objects appear, (3) the tour, where orange circles mark what the robot found.
- In the final take: **all 6 objects found**, 10 reports, **1 false alarm** (seen only 18 times). The robot reached the meeting room and the manager's office (localization errors 0.14 m and 0.17 m). The way back to the start was aborted.
- The map learned in this run is saved in `maps/xl/video_office_20261209/`. The previous best map is active again, so later tests stay comparable.
- The false alarms of the first take (25 against 1) show how much the detector depends on how exactly the robot knows its position. Logged as F-33.

![Demo video: learning the map](images/demo_video_mapping.png)
*Figure 4.44: a frame of the video while mapping. Left: Gazebo seen from above. Right: the map the robot is building.*

![Demo video: new objects found](images/demo_video_end.png)
*Figure 4.45: the end of the video. Orange circles: the objects the robot found as new.*

### Step 4.48: Comparing two localization methods: AMCL against my EKF (2 and 10 December 2026)

**Task.** Nav2 localizes with **AMCL**, a particle filter. On 2 December I wrote a second method, an **extended Kalman filter (EKF) with scan matching** (`scripts/ekf_localizer.py`). On 10 December I compared the two in the simulated office: same map, same tour, same camera (OAK-D), with the true position from Gazebo as the answer key.

How my EKF works, in short (the full math is in the thesis, Chapter 2):
- **State:** the robot's pose x = (x, y, θ) on the map, with a 3×3 covariance P that says how sure the filter is.
- **Prediction (motion):** the change of the wheel-odometry pose between two steps, Δ = (Δx, Δy, Δθ) in the robot's own frame, is added to the pose. P grows: P ← F P Fᵀ + Q. Here F is the Jacobian of the motion, and Q grows with the distance and the turn (factors 0.10 and 0.05, like AMCL's α noise settings).
- **Correction (laser):** 120 laser points are placed on the map for many candidate poses around the prediction, in a search window of ±3σ (at most ±0.5 m and ±20°). Coarse steps come first (5 cm, 1.4°), then fine steps. The candidate whose points lie closest to walls (a Gaussian score with σ = 5 cm on a distance map) is the "measurement" z. The filter then does a normal Kalman update: K = P (P + R)⁻¹, x ← x + K (z − x). The measurement noise R gets larger when fewer points fit (fewer than 45% of points on walls: the match is ignored).
- **Outlier gate:** a match that is too far from the prediction is ignored. The test is the Mahalanobis distance vᵀ S⁻¹ v > 16.27, the 99.9% point of the χ² distribution with 3 degrees of freedom.
- `LOCALIZER=ekf ./rosbot.sh nav` switches it on: AMCL keeps running but stops publishing (`tf_broadcast: false`), and the EKF publishes map → odom instead.

**Challenges faced.**
1. The first try of the "wrong start" test told the robot it was at (0.8, 0.6). That point is 5 cm from a desk on the map, so Nav2 refused to plan ("start in obstacle"), the robot never moved, and AMCL never got the motion it needs to correct itself. The test measured nothing.
2. Twice (in 18 starts) the stack did not come up; once the robot never moved after starting (the stale map → odom problem, F-06).
3. The error logger asks Gazebo for the true pose with the `ign` command, which takes about 4–5 s. So it gets one sample every ~5 s instead of every second.
4. In one EKF run with the walking person, the robot got stuck behind the person and Nav2 gave up. The localization was fine there (error 0.03–0.04 m).

**How I resolved them.**
1. The wrong start is now (1.0, 0.0): 1.0 m from the true start, in free space (0.55 m to the nearest obstacle). The two bad runs are kept as `INVALID_...` folders and are not counted.
2. `scripts/compare_localizers.sh` restarts a run automatically when the stack does not start or the robot never moves.
3. I kept the 5 s sampling: it is the same for both methods, and each run still gives about 40 samples.
4. I count that run as a navigation failure, not a localization failure.

The test set (`scripts/compare_localizers.sh`): 4 tests × 2 methods × 2 runs = 16 runs, each from a fresh start. The tests are: room unchanged; 6 new objects; a person walking across the open-plan area; and a wrong start (the robot is told it is 1.0 m from where it really is, with the usual uncertainty of σ = 0.5 m). `scripts/compare_localizers_report.py` makes the table and the plot.

**Result.**

| Test | Method | Mean error | 95% of the time below | Max error | Time above 0.30 m | Goals really reached |
|---|---|---|---|---|---|---|
| Room unchanged | AMCL | 0.15 m | 0.24 m | 0.33 m | 2% | 5 of 6 |
| | **EKF** | **0.07 m** | **0.12 m** | 0.15 m | 0% | **6 of 6** |
| 6 new objects | AMCL | 0.16 m | 0.43 m | 0.59 m | 9% | 5 of 6 |
| | **EKF** | **0.07 m** | **0.13 m** | 0.14 m | 0% | **6 of 6** |
| Walking person | AMCL | 0.13 m | 0.22 m | 0.24 m | 0% | 6 of 6 |
| | **EKF** | **0.06 m** | **0.10 m** | 0.14 m | 0% | 3 of 6 (blocked by the person, not lost) |
| Wrong start (1.0 m) | **AMCL** | **0.23 m** | 0.87 m | 0.97 m | 23% | **4 of 6** |
| | EKF | 1.42 m | 1.54 m | 1.63 m | 100% | **0 of 6** |

Heading error was small for both: on average 1.4–3.4°.

- **When the start is known, the EKF is about twice as accurate**: on average 0.06–0.07 m against 0.13–0.16 m. The new objects and the walking person hardly changed this for either method. The worst moment was one AMCL run with the new objects, which was off by up to 0.59 m for about 50 s.
- **When the start is wrong, only AMCL recovers.** Its particles are spread over ±0.5 m (σ), some lie near the true pose, and they win as soon as the robot moves. After 30–70 s its error was below 0.3 m (Figure 4.46, bottom). The EKF searches only ±0.5 m around its own guess, so the true pose 1 m away is never tried. It stayed about 1.4 m off for the whole tour. In one run **Nav2 even reported all three goals as reached**, while the robot was really 1.4 m away from each. This silent failure is the main danger of a purely local method.
- **CPU:** my EKF uses about 0.7 of one core (Python, mainly the grid search). AMCL runs inside Nav2's process, so its own share cannot be separated in this measurement.
- **Meaning for the thesis:** the two methods have opposite strengths. The EKF is more precise, AMCL is more robust when the robot does not know where it is. A practical system would combine them: AMCL (or a global search) to find the robot, the EKF for precise tracking, and a check that switches back to AMCL when the scan stops fitting the map.

![Position error over time, AMCL vs EKF](images/loc_compare_errors.png)
*Figure 4.46: position error during the tour, for each of the four tests. Blue: AMCL, orange: EKF. Thick line: run 1, thin line: run 2. Dashed: 0.30 m.*

---

### Step 4.49: Writing an interim research paper (12 December 2026)

**Task.** Write everything done so far as a research paper with Harvard-style references. All theory had to come only from the lecture folder `SLAM lectures.zip`: the CMU course 16-833 *Robot Localization and Mapping* (Fall 2023) and the book *Factor Graphs for Robot Perception* (Dellaert and Kaess, 2017).

**Challenges faced.**
1. Most formulas in the lecture slides are pictures, so the extracted text showed only the headings and part of the derivations.
2. The lectures write the Kalman filter with R for the *motion* noise and Q for the *measurement* noise. My log and code use the opposite letters.
3. Some theory I needed is not in the folder: the stereo depth formula z = fB/d and AMCL's "likelihood field" model.
4. In the PDF, 16 formulas showed only "¿". LibreOffice cannot read a formula when a bracket carries a superscript, as in (…)ᵀ or (…)⁻¹. It also fails on `\tag`, on `\underbrace`, on a superscript star and on an unbalanced interval like (−π, π].
5. Bullet lists were glued into the paragraph before them.

**How I resolved them.**
1. I read the factor-graph book (Chapters 1, 2, 5.3, 6.2 and 7.4) for the full derivations and used the slides for the overview.
2. The paper uses the lectures' letters everywhere, and says so once.
3. The stereo formula is labelled as coming from the camera set-up, not from the course. AMCL's sensor model is explained through the beam-mixture model from the particle-filter lecture.
4. I rewrote the formulas:
   - S_t for the bracket in the Kalman gain;
   - e = x − μ inside the Gaussian;
   - Δ̂ instead of Δ*;
   - equation numbers as plain text.
5. A blank line before every list.

**Result.**
- `docs/paper.md`, built into `docs/paper.docx` and `docs/paper.pdf` (23 pages).
- Structure: abstract, introduction, theory (Bayes filter, Gaussian and χ², Kalman filter, EKF, particle filter, occupancy and dense mapping, SLAM as least squares on a factor graph, SE(2), filtering versus smoothing, robust estimation, ORB-SLAM), system and method (including the full EKF-localizer math), results, discussion, conclusion, references.
- 18 references, all from the lecture folder, each one cited in the text.
- The discussion explains every main result with the theory. For example, the EKF passes its own χ² test even when it is lost (Section 5.2 of the paper).

![First page of the paper](images/paper_first_page.png)
*Figure 4.47: the first page of the interim research paper.*

### Step 4.50: Deepening the paper, adding explanatory figures, IEEEtran version (12 December 2026)

**Task.** Make the paper explain everything in depth, use pictures to explain the approach, add a high-level section about the challenges, and provide the paper in the IEEEtran format.

**Challenges faced.**
1. The first version explained the math, but not the *ideas* behind it, and it had no pictures of the method itself.
2. There is no LaTeX on this computer, and IEEEtran is a LaTeX format. My attempt to download the Tectonic LaTeX engine was blocked by the permission system.
3. In IEEEtran's two-column layout, pandoc's normal table type (`longtable`) does not work, and wide diagrams do not fit in one column.
4. Again, some bullet lists were glued to the line above them.

**How I resolved them.**
1. A new figure script, `scripts/make_paper_figures.py`, draws 8 diagrams:
   - the two-phase approach;
   - the software architecture;
   - a to-scale side view of the laser plane and the furniture;
   - the predict–correct cycle;
   - a pose graph with its sparse matrix;
   - the EKF localizer loop;
   - AMCL vs EKF on a wrong start;
   - the failure chain.

   The paper now has an intuition paragraph for each formula. It also has a new Section 4, *Challenges encountered*: 9 challenges with why they matter, how they were handled, and their status.
2. A converter, `docs/build_ieee/md2ieee.py`, turns `paper.md` into `docs/ieee/paper_ieee.tex` plus a `figures/` folder, and packs both into `docs/ieee.zip` for Overleaf. One source (the Markdown) stays the master.
3. The converter rewrites tables as `tabular`, with column widths sized by content. Wide figures and tables span both columns. Section, figure and table references become `\ref` links.
4. A blank line before every list.

**Result.**
- `docs/paper.pdf` / `docs/paper.docx`: 36 pages, 18 figures.
- `docs/ieee/paper_ieee.tex`: after I installed TeX Live, it compiled with pdfLaTeX into `docs/ieee/paper_ieee.pdf` (IEEEtran, two columns, 18 pages) with no errors. Later I switched it to a single column (`onecolumn` option), which needed smaller figures (65% of the text width, height capped at 42% of the page); the result is 22 pages, still with no errors. Fixes made at that point:
  - 8 equations were too wide for one column, so they are now split into one statement per line;
  - the appendix title was missing, so the converter now uses IEEEtran's `\appendices`;
  - captions start with a capital letter;
  - all references use the same small font.

![Overall approach diagram from the paper](images/paper_fig_approach.png)
*Figure 4.48: one of the new explanatory figures: the two-phase approach.*

---

### Step 4.51: A third localization method: the unscented Kalman filter (UKF) (12 December 2026)

**Task.** Of the concepts in the SLAM lectures that the project did not use yet, the UKF (lecture L08–L09) was the cheapest to add. I wanted to know whether the EKF's linearisation costs accuracy. So I wrote `scripts/ukf_localizer.py` and ran it through the same four tests as AMCL and the EKF.

How the UKF works, in short (all from the lecture):
- Instead of linearising the motion with a Jacobian, it takes 2n + 1 = 7 **sigma points** around the current estimate: the mean, and the mean ± each column of a matrix square root L, where L Lᵀ = (n + λ) Σ (I use the Cholesky factor).
- Each point is moved with the **exact** motion model. The new mean and covariance are the weighted mean and weighted spread of the moved points, plus the motion noise.
- Weights: λ = α²(n + κ) − n, w_m⁰ = λ/(n + λ), w_c⁰ = w_m⁰ + (1 − α² + β), all others 1/(2(n + λ)). I used the lecture's defaults α = 1, β = 2, κ = 0. So λ = 0, w_m⁰ = 0, w_c⁰ = 2 and all other weights are 1/6.
- The heading mean is taken on the unit circle (atan2 of the weighted sin and cos), and every angle difference is wrapped, as the lecture warns.
- Everything else is inherited from the EKF: scan matcher, search window, noise values and χ² gate. `LOCALIZER=ukf ./rosbot.sh nav` switches it on.
- One thing I knew in advance: the scan matcher measures the pose itself (h(x) = x, linear), so the UKF correction gives exactly the EKF correction. Only the prediction can differ. That's why the UKF also computes the EKF prediction at every step and logs the difference.

Before the robot tests I checked the code offline. The sigma points reproduce the mean and covariance exactly. For 1 m of driving with a heading uncertainty of 29°, the UKF predicts a mean of x = 0.88 m, the same as 200,000 random samples (0.88 m), while the EKF says 1.00 m (Figure 4.49).

**Challenges faced.**
1. In the first "unchanged" run, the error logger wrote only the header line, so the run had no error data (the tour itself went well: 3 of 3 goals, errors 0.03–0.06 m).
2. In one "new objects" run, the error jumped to 0.36 m for about 90 s. At first this looked like a UKF problem.

**How I resolved them.**
1. I renamed the run `INVALID_ukf_unchanged_1_empty_log` and repeated it (`LOCS=ukf TESTS=unchanged REPS=1 scripts/compare_localizers.sh ...`). The repeat logged normally. I could not find out why the logger stayed silent, because its output was not saved. The script now keeps that output in each run folder (F-39).
2. The localizer log showed that the robot was stuck next to one of the new objects. While it stood there, about 50 scan matches were rejected (too few points on walls), and the estimate did not change. When the robot got free, the error dropped back to 0.03 m. The UKF prediction in that run differed from the EKF's by at most 0.005 mm, so the filter was not the cause: it was the situation of that run.

The comparison script now takes `LOCS="ukf"`, and the report script can merge several result folders, so the old AMCL/EKF runs and the new UKF runs appear in one table.

**Result** (8 UKF runs on 12 December, next to the 16 AMCL/EKF runs of Step 4.48; `results/loc_compare_ukf_20261212/summary.md`):

| Test | AMCL | EKF | UKF | Goals reached (AMCL / EKF / UKF) |
|---|---|---|---|---|
| Room unchanged | 0.15 m | 0.07 m | 0.07 m | 5 / 6 / 6 of 6 |
| 6 new objects | 0.16 m | 0.07 m | 0.10 m (0.07 m in the run where the robot did not get stuck) | 5 / 6 / 5 of 6 |
| Walking person | 0.13 m | 0.06 m | 0.07 m | 6 / 3 / 6 of 6 |
| Wrong start (1.0 m) | 0.23 m | 1.42 m | 1.41 m | 4 / 0 / 0 of 6 |

- **The UKF gave the same results as the EKF.** Over 9,185 prediction steps, the UKF's predicted position differed from the EKF's by 0.001 mm on average and 0.043 mm at most, and the covariance by less than 0.005%.
- **Why so little difference:** the filter predicts at every laser scan, so each step covers only a few centimetres, and the corrections keep the heading uncertainty at about 1°. Under those conditions the motion is almost linear, and the lecture says the UKF then gives the same result as the EKF. The big difference (Figure 4.49, right) appears only when the heading is very uncertain, i.e. when the robot is already lost.
- **The UKF also does not recover from a wrong start** (1.41 m off, 0 of 6 goals). That's a useful result for the thesis. It shows that the EKF's failure comes from having **one Gaussian and a local search**, not from the linearisation. A better Gaussian filter doesn't help; only a method with several hypotheses (like AMCL's particles) or a global search does.
- **CPU:** UKF 0.76 of one core, EKF 0.73. Nearly all of it is the shared scan matcher; the 7 sigma points cost almost nothing.

The research paper has the UKF theory (Section 2.4), the method (Section 3.4), the new rows in Table 4, Figure 19 and the discussion (Section 6.2).

![EKF vs UKF prediction from an uncertain heading](images/ukf_vs_ekf_banana.png)
*Figure 4.49: predicting 1 m of driving. Grey: 3000 sampled outcomes. Orange: EKF; green dashed: UKF (crosses: sigma points). Left: heading σ = 3°, both agree. Right: heading σ = 29°, only the UKF follows the curved "banana".*

![Position error over time, AMCL vs EKF vs UKF](images/loc_compare_errors_ukf.png)
*Figure 4.50: position error during the tour. Blue: AMCL, orange: EKF, green: UKF. Thick line: run 1, thin line: run 2. The green plateau in "6 new objects" is the stuck robot.*

---

### Step 4.52: A hybrid localizer with an "am I lost?" check, and many more test runs (13 December 2026)

**Task.** The AMCL/EKF/UKF comparison (Steps 4.48 and 4.51) gave opposite strengths. The EKF is about twice as precise, but only AMCL finds itself again after a wrong start, and the EKF does not even notice that it is lost (F-36). So I built a **hybrid localizer**. It keeps the EKF for precise tracking, uses AMCL as a second opinion, and constantly checks whether the laser scan still fits the map. I also wanted the results on more solid ground, so every test now runs **4 times instead of 2**. I added new tests: objects at random places, two more wrong starts, and a "kidnapped robot".

How the hybrid works (`scripts/hybrid_localizer.py`, started with `LOCALIZER=hybrid ./rosbot.sh nav`), see Figure 4.51:
- It is the EKF of Step 4.48 with one extra check after every scan match. AMCL keeps running in Nav2 next to it, but only as a **second hypothesis**: its pose arrives on `/amcl_pose`, and the hybrid decides whether to use it.
- **Scan fit f:** the share of laser points that lie within 10 cm of a wall in the map, at a given pose. f = 1 means every point fits; f = 0.25 means only a quarter fits.
- **Check (every scan):** the hybrid moves the AMCL hypothesis to the present time with the wheel odometry, then improves it with a small local search (±0.3 m, ±0.2 rad, the same scan matcher as the EKF). Then it compares the two fits.
- **Switch rule:** if the two poses are more than 0.30 m apart (or 0.35 rad in heading), and the other hypothesis fits at least 0.15 better (f_other − f_ekf ≥ 0.15), **3 checks in a row**, the EKF is reset to the other pose with a small covariance (5 cm, 5 cm, 1.7°). The log then says `RELOCALIZED by AMCL`.
  - In terms of the lectures, this is a simple test between two hypotheses: the pose that explains more of the measurement wins, and asking for 3 wins in a row makes a single unlucky scan harmless.
- **Health signal:** the hybrid publishes `/localization_health` (OK if f ≥ 0.60, SUSPECT below that, LOST if f < 0.45 for 10 checks in a row). This is the "am I lost?" monitor from the list of open ideas. Today nobody reacts to it yet; Nav2 could stop driving when it says LOST.
- The new tests (all in `scripts/compare_localizers.sh`):
  - **randobj:** 6 objects (chairs, box, bin, low box, table) at random free places; `obstacles.py add-random --seed N` picks places at least 1 m from the start, the goals and each other, so run N is the same scene for every method.
  - **wrongstartB:** 1 m wrong, on the other side; **wrongstartC:** 1.5 m wrong.
  - **kidnap:** 60 s into the tour the robot is carried back to the start (Gazebo `set_pose`) without telling anybody.

Batch A ran AMCL, EKF and the hybrid in the plain office: 3 methods × 7 tests × 4 runs = 84 runs. The batch took 7 hours.

**Challenges faced.**
1. **10 of 118 stack starts timed out.** Gazebo's clock or AMCL/Nav2 activation did not come up in time.
2. **The robot often missed goals although it knew where it was.** In the three "changing room" tests, 24–29 % of the goals were missed while the localization error was below 0.30 m.
3. **One EKF run drifted 9.4 m.** In the random-objects test, scene 2, the robot drove against the new table and got stuck (Figure 4.52, orange line going up).
4. **The hybrid also switched in the unchanged room, where there is nothing to fix.** It did this 7 times in 4 runs, always in the small meeting room or the manager's office.
5. **Nobody recovered from the kidnap.** Not AMCL, not the EKF, not the hybrid.

**How I resolved them.**
1. The batch script already tries every run twice. 9 runs succeeded on the second try; one AMCL wrong-start run failed twice and is missing, so that row has 3 runs instead of 4 (F-41).
2. I separated the missed goals into "lost" (error ≥ 0.30 m) and "localized but not arrived". The second kind are Nav2 failures (timeouts, aborts, "plan has 0 poses"), and they happen with all three methods: AMCL 10, EKF 8, hybrid 6 of 36 goals. So they don't change the comparison, but they make "goals reached" a weak measure. I did not find the exact cause, because Nav2's log is not kept per run (F-40).
3. The log showed what happened. While the robot was stuck, its wheels kept turning, so the wheel odometry said "driving west at 10 cm/s". The scan matcher kept finding matches **close to the drifting guess**, so the χ² test accepted them (42 more corrections, while 105 were rejected). This is F-36 again in a new form: the EKF only checks agreement with itself. **The hybrid in the same scene stayed at 0.07 m**: when the scan fit dropped, AMCL's pose won 3 times. This is exactly the wheel-slip failure (F-43).
4. I looked at every one of these switches. They are not false alarms. When the robot turns on the spot in the small rooms, the EKF's heading falls behind by 45–70°, and its scan fit drops to 0.22–0.35. AMCL's pose at nearly the same place but with the right heading fits at 0.98–1.00, so the switch fixes the heading (the logged positions change only by a few centimetres, because the change is in the heading). One switch went wrong. In the textured office (Step 4.53), the last switch in a run set the heading 69° wrong while the robot stood still. Because AMCL only updates when the robot moves, no second opinion came, and the hybrid stayed LOST for 4 minutes until the run ended. The health monitor reported it correctly, but nothing reacted (F-42).
5. AMCL has no way to find itself after a kidnap with our settings: `recovery_alpha_fast` and `recovery_alpha_slow` are 0, so it never spreads new random particles over the map. All its particles stay near the old position. Since the hybrid only knows AMCL and its own EKF, it can't recover either (F-44). The fix is a **global** method that does not depend on the old position. That is the camera relocalization of Step 4.53.

**Result** (`results/loc_batch_A_20261213/summary.md`, 83 runs; mean position error, and goals really reached):

| Test | AMCL | EKF | Hybrid |
|---|---|---|---|
| Room unchanged | 0.12 m, 7/12 | 0.06 m, 6/12 | 0.07 m, 9/12 |
| 6 objects, random places | 0.16 m, 7/12 | 1.40 m (0.07 m without the stuck run), 9/12 | **0.07 m, 10/12** |
| Walking person | 0.13 m, 10/12 | 0.06 m, 9/12 | 0.06 m, 10/12 |
| Wrong start (1.0 m) | 0.18 m, 5/9 | 1.41 m, 0/12 | **0.22 m, 12/12** |
| Wrong start B (1.0 m, other side) | 0.25 m, 11/12 | 1.37 m, 2/12 | **0.21 m, 9/12** |
| Wrong start C (1.5 m) | 0.86 m, 8/12 | 1.41 m, 0/12 | **0.38 m, 9/12** |
| Kidnapped | 5.4 m, 0/12 | 4.7 m, 3/12 | 4.0 m, 3/12 |

Time until the error is below 0.30 m after a wrong start (per run):

| Wrong start | AMCL | Hybrid |
|---|---|---|
| 1.0 m | 32, 38, 43 s | 16, 32, 32, 37 s |
| 1.0 m, other side | 36, 36, 42, 45 s | 28, 29, 33, 38 s |
| 1.5 m | 42, 53, 97 s, one never | 32, 46, 58, 74 s |

- **The hybrid gets both strengths.** In the changing room it is as precise as the EKF (0.06–0.07 m against AMCL's 0.12–0.16 m), and after a wrong start it recovers like AMCL, a bit faster, and in every run. With 1.5 m wrong, one AMCL run never recovered; the hybrid recovered in all 4.
- **It also protects against wheel slip.** In the random-objects scene where the EKF drifted 9.4 m, the hybrid stayed at 0.07 m.
- **It reaches the most goals** in the changing-room tests: 29 of 36, against 24 for AMCL and 24 for the EKF.
- **The kidnap is not solved** by any of the three. All of them search only near their old position.
- **CPU:** the hybrid localizer uses 0.52 of one core, the plain EKF 0.50. The extra check costs almost nothing.

![Hybrid localizer design](images/paper_fig_hybrid.png)
*Figure 4.51: the hybrid localizer. The EKF tracks; AMCL and (Step 4.53) the camera supply second hypotheses; the scan-fit check decides whether to switch, and the health signal says OK / SUSPECT / LOST.*

![Position error over time, batch A](images/loc_batch_A_errors.png)
*Figure 4.52: position error in batch A. Blue: AMCL, orange: EKF, purple: hybrid; thick line run 1, thin lines runs 2–4. Dashed line: 0.30 m.*

---

### Step 4.53: Camera relocalization with ORB features, and a textured office (13 December 2026)

**Task.** No laser method found the robot after the kidnap, because they all search only near their old guess. The SLAM lectures (L17, ORB-SLAM) describe the standard fix: **recognise the place from a camera image**, independently of where the robot thinks it is. I built a small version of ORB-SLAM's relocalization (`scripts/orb_relocalizer.py`) and connected it to the hybrid as a third hypothesis.

How it works:
- **Recording (once, after mapping).** While the robot drives the tour with a good localization, the program keeps a **keyframe** every 0.4 m or 20° of turning. For each keyframe it stores up to 1000 ORB features (corners with a 256-bit binary description). For every feature that has a depth value it also stores its 3D position **in the map**, computed from the depth image and the robot's pose. The result is `maps/xl/office_map_orb.npz`: 53 keyframes with 13,072 map points.
- **Relocalizing (at most once per second).**
  1. Find ORB features in the current colour image.
  2. **Which place is this?** Every feature votes for the keyframes that contain a very similar feature (Hamming distance < 50). The 3 keyframes with the most votes (at least 15) are the candidates. ORB-SLAM uses a "bag of words" vocabulary for this step; with 53 keyframes, comparing all of them directly is fast enough.
  3. **Match** the features to that keyframe's 3D points, keeping only clear matches (ratio test 0.8: the best match must be clearly better than the second best).
  4. **Camera pose from 2D–3D matches (PnP).** OpenCV's `solvePnPRansac` finds the camera pose that projects the 3D points onto the matched pixels. RANSAC tries many random subsets of 4 matches and keeps the pose that most matches agree with (within 4 pixels). At least 30 such inliers are required.
  5. **Sanity check:** the camera must be at its real mounting height (±0.15 m) and almost level (roll/pitch < 10°), otherwise the pose is thrown away.
  6. Publish the robot pose on `/orb_pose`. The hybrid treats it like the AMCL hypothesis (same scan-fit check and switch rule), so a wrong camera pose can't take over unless the laser agrees.

The simulated office has plain one-colour walls and floor, and ORB finds nothing to recognise on those. So I made a **textured office** (`scripts/make_textured_world.py` → `worlds/office_textured.sdf`, switched on with `TEXTURED=1`). It has 42 different "posters" on the walls and one large patterned floor texture (Figure 4.53). The posters are only images, with no collision, so the laser sees exactly the same walls as before.

Batch B ran in the textured office: the hybrid with and without the camera, × 3 tests (unchanged, 1.5 m wrong start, kidnap) × 4 runs = 24 runs.

**Challenges faced.**
1. **The recorder killed itself twice.** The first two recording runs stopped after a few seconds without an error.
2. **No camera calibration arrived.** PnP needs the colour camera's focal length and centre, but `/camera/rgb/camera_info` never came.
3. **The robot pose at the image time could not be looked up.** Every TF lookup at the image's exact time stamp failed.
4. **Too few features.** At first ORB found only about 23 useful features per image, and only 2 keyframes were saved in a whole tour.

**How I resolved them.**
1. `rosbot.sh stop_all` stops old programs with `pkill -f` on a pattern that includes `orb_relocalizer.py`. My recording command line contained that text, so the stop at the start of each run also killed my own command. I now run the recording from a saved script file whose command line does not contain the pattern (F-45).
2. Gazebo publishes the calibration on `rgb/camera_info`, but the bridge only translated `camera/camera_info`. I added the missing topic to the bridge settings (`gz_luxonis_depthai_remappings.yaml`). As a fallback the program computes the calibration from the camera's 69° field of view after 5 s (F-46).
3. I gave the TF listener its own thread, and when the exact time still fails, the program uses the newest available pose. This makes a keyframe pose slightly wrong while the robot turns; since keyframes are recorded while driving slowly, and the hybrid double-checks every camera pose with the laser, this was good enough. It is a limitation, though (see below).
4. Two causes. The camera is tilted 12° down, so the lower half of the image is floor, and that floor was plain grey. And my first posters hung at 0.5–1.2 m, mostly above the image. I lowered the posters to 0.25–0.95 m and gave the floor a texture. After that: about 266 features per image, 128 with depth, and 53 keyframes (F-47).

**Result** (`results/loc_batch_B_textured_20261213/summary.md`, 24 runs):

| Test | Hybrid | Hybrid + ORB camera |
|---|---|---|
| Room unchanged | 0.08 m, 9/12 goals | 0.06 m, 11/12 goals |
| Wrong start C (1.5 m) | 0.44 m, 8/12 goals; recovered after 48–89 s | **0.12 m, 11/12 goals; recovered after 6–18 s** |
| Kidnapped | 5.6 m, 2/12 goals; never recovered | **0.17 m, 9/12 goals; recovered after 8–9 s** (in the 4th run within one error sample, < 10 s) |

- **The camera solves the kidnapped robot.** In all 4 runs the hybrid found the robot again within about 10 s after it was carried 6.5 m. Without the camera it never did.
- **The camera also makes wrong starts much shorter.** Recovery took 6–18 s instead of 48–89 s, because the camera doesn't need the robot to drive around first.
- **No harm in the normal case.** In the unchanged room the camera version was as precise (0.06 m) and reached the most goals (11 of 12).
- In one unchanged run there were two camera switches 1 s apart near the manager's office door. The error samples stayed below 0.13 m, but they are taken only about every 7 s, so I can't tell whether the brief jump was real.
- **CPU:** the ORB relocalizer uses 0.88 of one core (peak 1.14) and 296 MB. That is the most expensive part of the localizer. On the real robot it could run less often than once per second.

**Limitations to keep in mind:**
- The posters are artificial texture. A real office has some texture (doors, shelves, pictures), but how much ORB finds there has to be checked on the real robot.
- Keyframe poses come from the EKF with the newest TF, not the exact image time.
- Comparing against all keyframes stands in for ORB-SLAM's bag-of-words search. For a large building with thousands of keyframes, that search would be needed.

![ORB features in the textured office](images/orb_camera_view.png)
*Figure 4.53: one camera frame in the textured office. Top: the colour image (shown in grey) with the ORB features (red circles); bottom: the depth image of the same view (blue near, yellow and red far). Most features sit on the posters; the floor pattern gives fewer.*

![Position error over time, batch B](images/loc_batch_B_errors.png)
*Figure 4.54: position error in batch B (textured office). Purple: hybrid, red: hybrid + ORB camera. In the kidnap test, the red lines drop back below 0.30 m within about 10 s; the purple lines stay far off.*

The research paper now has the method (Sections 3.5 and 3.6, Figures 8 and 9), the results (Section 5.6, Tables 5–7, Figures 20 and 21), the discussion (Section 6.4), sub-question Q7, two new challenges (C10, C11) and the new limitations. The IEEEtran PDF has 30 pages and compiles with no errors; the Word/PDF version has 48 pages.

---

### Step 4.54: First map on the real robot, and cleaning up the real camera's noise (14 December 2026)

**What I wanted:** draw a map of the lab with the real ROSbot XL and get the furniture map from the RealSense camera as well, as in the simulation.

**What I changed first:**

- **Camera:** the robot's own Husarion stack now runs the RealSense D435 driver. Our camera container only runs `depth_obstacles.py` on its depth image (`/realsense/d435/depth/...`).
- **No screen:** I start everything over SSH on the Jetson, where no windows can open. So I added a `DISPLAY_OFF` switch to `rosbot.sh`. It switches on by itself without a screen: RViz is skipped, and every other program runs in the background with its output in `results/logs/<name>.log`.

**What happened:** the laser map came out fine, but the furniture map stayed empty (F-48). The furniture mapper needs to know where the camera sits on the robot. It looked the camera up under the fixed name `camera_depth_optical_frame`, which came from our old camera launch file. The Husarion driver uses a different name, so the lookup failed and the mapper silently skipped every picture. I made it search for any frame whose name ends in `depth_optical_frame` and print which one it uses. After that, saving gave a laser map of 5.7 m × 9.7 m and a furniture map built from 340 camera pictures.

**The next problem: noise.** The camera added 7.95 m² of obstacles, five times what the laser saw, and much of it was speckle (F-49). The simulated camera has perfect depth. The real D435 has two kinds of noise the simulation never showed:

- **"Flying pixels":** at the edge of an object, the camera returns depths between the object and the wall behind it. Those points float in the air and become black dots in the map.
- **Single scattered points:** a lone point is drawn as a small obstacle.

**What I built:**

1. **Flying-pixel filter** in `depth_obstacles.py`. Let $d$ be a pixel's depth and $t = \max(0.08\,d,\ 5\text{ cm})$. A pixel is dropped when its depth differs by more than $t$ from **both** its left and right neighbour, or from **both** its upper and lower neighbour. A real edge pixel jumps on one side only (object on one side, wall on the other), so it survives. A floating in-between pixel jumps on both sides. The threshold grows with depth because the camera's error does. A sloping floor seen from 30 cm height changes by at most about 5% of its depth between neighbouring pixels, so 8% leaves the floor alone. A pixel with no valid neighbours on one side counts as a jump, so single points inside holes are removed too.
2. **Blob cleanup** in `furniture_mapper.py`. After the 3D voxels are flattened to the 2D map, groups of fewer than 4 touching occupied cells (0.01 m²) are left out. Real furniture covers more, and thin legs are already in the laser map. The 3D evidence itself is kept, so a removed dot comes back if it grows into a real object.

**How I tested it:**

| Test | Result |
|---|---|
| Synthetic depth image (box at 1 m, wall at 2.5 m, sloping floor, flying pixels on both box edges, one lonely point) | 230 of 241 flying pixels removed, 0 good pixels removed, both box edges kept |
| The same image with D435-like noise (σ = 1 cm × depth²) | 231 of 241 removed; 0.38% of good pixels dropped (random noisy pixels, harmless) |
| Speed | 1.3 ms per depth image |
| Blob cleanup on the saved simulation furniture maps | office: 109 of 6152 cells removed (1.8%); lab: 19 of 5829 (0.3%). The clean simulated maps barely change, so real furniture is not removed |

**The first real furniture map looked nothing like the simulation's.** Instead of scattered dots, it had walls drawn as bands 30–60 cm thick and large solid blobs on open floor. That pattern points to a wrong camera **position or tilt** in the robot model, not to pixel noise:

- **Tilt:** if the model thinks the camera points less steeply down than it really does, the floor ahead "rises" above the 5 cm cut-off and becomes obstacles.
- **Position:** if the camera's place or turn is slightly off, every wall is drawn again a little shifted from each new viewpoint.

In Gazebo the model and the camera are the same thing, so this error cannot appear there.

**A check for the camera's position: `scripts/camera_check.py`.** It needs only things that are always there:

1. **Floor:** it fits a plane $z = a x + b y + c$ to the floor points seen by the camera, in the robot's frame. Points far from the plane are dropped and the fit is repeated. The real floor is flat at height 0, so:
   - $\arctan a$ is the forward tilt error;
   - $\arctan b$ is the sideways tilt error;
   - $c$ is the height error.
2. **Walls:** it compares the camera's points at the laser's height with the laser scan, as the median distance from each camera point to the nearest laser point. It then turns the camera points by −10° to +10° and reports the turn that fits best. That turn is the camera's yaw error.

On synthetic points with a known error (2° tilt, 1 cm high), it measured 2.01° and 1.01 cm. In the simulation it reported 0.1° slope, 0.0 cm height and a 0.9 cm wall gap, so "OK", as expected. On the real robot it still has to be run.

**The flying-pixel filter, made safer.** In the simulation the first version dropped about 1,300 pixels per picture of perfect depth. The simulated camera sits only 11 cm high, so the floor 2–3 m ahead is seen at a very flat angle. Its depth changes by more than 8% from one pixel to the next, which the filter took for an edge. The new rule adds one condition: on at least one side, the neighbour must continue **flat** (its own step must be less than a third of the jump). That is true for a pixel hanging between a surface and the wall behind it, but not for a smooth, steep floor. On synthetic images it catches every planted flying pixel and drops 0.04% (camera at 30 cm) to 0.36% (camera at 11 cm) of good pixels within the 3 m working range. In the simulation it now drops 464 pixels per picture, and 70% of those are beyond 3 m, where they are not used anyway. One limit remains: a very thin object far away (a chair leg 1 pixel wide at 3 m) looks like a flying pixel and is dropped. The laser sees legs anyway.

**A bug found on the way (F-50):** the simulation still built the robot with the OAK-D model, because `rosbot.sh` did not pass its camera choice to `make_sim_config.py`. So the simulated camera published on the OAK-D topics, which the RealSense setting does not read. It is fixed, and the test also showed the new `DISPLAY_OFF` mode starting the whole simulation without any window.

The real test, re-mapping the lab after running `camera_check.py`, is still to be done.

**Colouring the map by height.** The black-and-white furniture map shows *where* something is, but not *how high* it is, so a 10 cm box and a desk look the same. Every full save now also writes `<map>_furniture_height.png` (`scripts/height_map.py`). It colours each occupied cell by the top of the highest thing the camera saw there, on one blue scale from light (low) to dark (high), in four bands:

| Height | What it usually is |
|---|---|
| 3–15 cm | below the laser: only the camera sees it |
| 15–40 cm | the robot's own height: it would hit it |
| 40–75 cm | chair seats, low tables |
| 75–100 cm | desks, table tops, walls |

The Nav2 map itself stays black and white. In RViz, the live camera points ("RealSense obstacles") are now coloured the same way, by height. On the simulated office the picture shows what was expected: walls and desks dark, chairs mid-blue, round chair bases light.

## 5. What I found out, and what is still open

### Findings
1. **The laser-only map misses most furniture.** It contains only 26% of the furniture outlines (chairs 0%, meeting table 1%), even though it looks 99.8% correct when judged by what a laser can see. (Steps 4.1, 4.17)
2. **Adding the 3D camera raises this to 73%** (chairs 69%, table 87%, desks 83%), without adding wrong obstacles. (Step 4.17)
3. **An object the laser can't see can make the robot lose track of where it is.** Stuck on a 10 cm box, the robot's wheels slipped and its position estimate drifted 4.5 m. With the camera on, the same scene kept the error under 0.1 m. (Steps 4.20, 4.21)
4. **The camera lets the robot find new objects the laser can't see** (like the low box) and track walking people, once floor noise is filtered out. (Steps 4.18, 4.21)
5. **Nav2's "success" message cannot be trusted on its own.** Every test has to check the robot's true position. (Steps 4.14, 4.19)
6. **The OAK-D stereo camera works as a replacement for the RealSense.** It found 6 of 6 new objects with no false alarms in the office, and the demo video shows the full chain: learn the map, then find the new objects. (Steps 4.46, 4.47)
7. **My EKF localizer is about twice as precise as AMCL (≈0.06–0.07 m against 0.12–0.15 m) when the room changes, but it cannot recover from a wrong start**, because it keeps one guess and searches only ±0.5 m around it. The UKF behaves exactly like the EKF, so the cause is the single guess, not the linearisation. (Steps 4.48, 4.51)
8. **The hybrid localizer combines both strengths.** It keeps the EKF's precision, recovered from all 12 wrong starts (16–74 s, AMCL 32–97 s with one failure), stayed at 0.07 m in the run where the plain EKF drifted 9.4 m, and really reached the most goals (29 of 36, against 24 for AMCL and for the EKF). (Step 4.52)
9. **No laser-only method recovers from a kidnapped robot.** AMCL has random-particle injection switched off, so all its guesses stay near the old place. Camera relocalization with ORB features recovered in 4 of 4 kidnap runs within about 10 s, and cut the 1.5 m wrong-start recovery from 48–89 s to 6–18 s. It needs texture in the room and costs 0.88 of a CPU core. (Step 4.53)

### Still open
- **F-06:** with the camera in the obstacle avoidance, Nav2's driving part sometimes stops receiving position updates in the simulation. The exact cause isn't known yet. The workaround is laser-only obstacle avoidance during mapping, which means the robot can bump into low objects while mapping.
- **F-16:** the blocked aisle is not yet confirmed. **F-17:** objects get new numbers after being out of view. **F-14:** the cause of the 9 m error isn't confirmed.
- **Simulation only.** The simulated camera has very simple noise. A real camera has typical errors: stray points at edges, and holes on black or shiny surfaces. The slow simulation (about 0.6 × real time) probably makes timing problems worse than on a real robot.
- The camera results come from one office and one mapping run. The localizer comparisons use 4 runs per test, also only in the office.
- **F-40:** with every method, 6–10 of 36 goals were missed while the robot knew where it was. Nav2's log is not saved per run yet, so the cause is unknown.
- **F-42:** in on-the-spot turns the EKF's heading falls 45–70° behind; once the hybrid switched to a wrong pose and stayed "lost" for 4 minutes. The health signal ("OK / SUSPECT / LOST") exists, but nothing acts on it yet.
- **ORB relocalization** was only tested with 42 posters I added to the simulated walls. How much texture a real office offers is untested.
- **Real robot:** the robot setup is ready but not yet tested on the robot (Steps 4.24–4.29). This now also covers the network fix (Step 4.45), the OAK-D camera, the hybrid localizer and the ORB relocalizer. The positions and directions of the laser and the camera still have to be measured (Step 4.30).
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
| F-26 | 4.35 | Tour reported ~6.5 m localization error at every goal | Tour started by hand without the room's placement point, so Gazebo's "true" position was shifted | Tour now looks up the placement point itself | Fixed |
| F-27 | 4.36 | One walking person reported as 4 moving objects | Each time the person leaves the view and comes back, the detector starts a new track; old tracks stay listed | Not yet: match a returning track to the old one (same path, recent) | Open |
| F-28 | 4.36 | RViz windows stayed open after "stop" | The windows wait for Enter after their program ends; stop did not close them | Stop now closes these windows too | Fixed |
| F-29 | 4.38 | Second office map came out bent (top part turned, walls doubled); 74% vs 87% of walls within 5 cm | Probably the map program lost track of the robot's turning and did not correct it when coming back to a known place | Redo gave a straight map again (86% within 5 cm); cause still unknown (1 bent map in 4 runs). Every map is now scored before use | Open |
| F-30 | 4.41 | 5 false "new object" reports with the best-scoring office map | Parts of real furniture (plant, chair, fridge, desk) were not in the map's camera layer, so they look new | Not yet: check the furniture layer of each map too; count a report only when seen often enough | Open |
| F-31 | 4.44 | Real robot: lidar spinning, but no data outside the containers | Fast DDS used shared memory inside each container; the old stack has no `ipc: host` and no UDP-only profile | Both added to all robot containers via our add-on files (same as Husarion's own set-up); same `ROS_DOMAIN_ID` on robot and laptop; 29 Nov 2026 (4.45): laptop also UDP only, as in my working robot settings | Fixed, not yet tested on the robot |
| F-32 | 4.46 | OAK-D run: the robot wedged itself between a plant pot and a wall; no path or escape move worked | Unclear; maybe the narrower camera view (72°, nothing closer than 0.35 m) | Repeated from a fresh start (worked); needs more runs | Open |
| F-33 | 4.47 | About 25 false "new object" reports in one tour, mostly along walls | The position estimate was off by up to 0.31 m, close to the detector's 0.40 m limit, so real walls looked new | Not yet: ignore reports while the position is uncertain, or use a larger limit next to walls | Open |
| F-34 | 4.46 | Tour drove the lab goals in the office | `goal_tour.py` read only `ROSBOT_WORLD_NAME`, not `WORLD` | Reads `WORLD` too | Fixed |
| F-35 | 4.48 | "Wrong start" test told the robot it was 5 cm from a desk; Nav2 refused to plan and the robot never moved | My choice of test position | Moved to (1.0, 0.0), in free space; the two runs are marked INVALID | Fixed |
| F-36 | 4.48 | EKF after a 1 m wrong start: stays 1.4 m off; Nav2 even reports goals as reached | The EKF searches only ±0.5 m around its own guess (a local method) | The hybrid localizer (Step 4.52) switches to AMCL when the scan stops fitting: recovered from all 12 wrong starts | Fixed (Step 4.52) |
| F-37 | 4.49 | 16 formulas show "¿" in the PDF | LibreOffice cannot convert brackets with superscripts, `\tag`, `\underbrace`, a superscript star or unbalanced brackets | Rewrote those formulas (S_t, e = x − μ, Δ̂, plain equation numbers) | Fixed |
| F-38 | 4.50 | IEEEtran version cannot be compiled here | No LaTeX installed; no sudo; downloading Tectonic was blocked | I installed TeX Live (`texlive-latex-extra`, `texlive-publishers`); now compiles with pdfLaTeX, 0 errors | Fixed |
| F-39 | 4.51 | First UKF "unchanged" run: the error logger wrote only the header, so the run had no error data | Unknown: the logger's own output was not saved | Run marked INVALID and repeated; the repeat was fine. The comparison script now saves the logger's output (`loc_error_logger.log`) in each run folder, so the next time the cause will be visible | Open (to watch) |
| F-40 | 4.52 | In the changing-room tests, 6–10 of 36 goals per method were missed although the robot knew where it was (error < 0.30 m) | Nav2 itself: timeouts, aborts, once "Resulting plan has 0 poses"; exact cause unknown because Nav2's log is not kept per run | Counted separately, so the localization comparison is not affected; Nav2's log should be saved per run | Open |
| F-41 | 4.52 | 10 of 118 stack starts timed out (Gazebo clock, AMCL or Nav2 activation) | Machine busy at start-up; not investigated further | Automatic second try; 9 succeeded, one AMCL wrong-start run is missing (3 runs instead of 4) | Worked around |
| F-42 | 4.52, 4.53 | EKF heading falls 45–70° behind while the robot turns on the spot in small rooms; once the hybrid then switched to a wrong heading and stayed LOST for 4 min | Turning in place: odometry heading and the ±search window of the scan matcher; AMCL sends no update while the robot stands still | The hybrid's switches fix the heading in nearly all cases; the LOST state is reported but nothing reacts yet (Nav2 should stop or rotate) | Open |
| F-43 | 4.52 | EKF drifted 9.4 m while the robot was stuck against a new table (random scene 2) | Wheels kept turning (wheel slip); matches near the drifting guess passed the χ² test | The hybrid in the same scene stayed at 0.07 m; for the pure EKF an IMU or slip check would be needed | Fixed by the hybrid |
| F-44 | 4.52 | After the kidnap, AMCL, EKF and hybrid all stayed lost | All are local: AMCL's `recovery_alpha_*` are 0, so it never spreads new particles | Camera relocalization (Step 4.53): recovered in 4 of 4 runs within about 10 s | Fixed with ORB |
| F-45 | 4.53 | ORB recording stopped itself after a few seconds, twice | `rosbot.sh stop_all` runs `pkill -f` with a pattern containing `orb_relocalizer.py`, which matched my own command line | Run the recording from a saved script file | Fixed |
| F-46 | 4.53 | No colour camera calibration (`camera_info`) arrived | The bridge translated `camera/camera_info`, but Gazebo publishes `rgb/camera_info` | Added the topic to the bridge; fallback calibration from the 69° field of view | Fixed |
| F-47 | 4.53 | Only ~23 ORB features per image and 2 keyframes per tour | Plain grey floor in the lower half of the tilted camera image; posters hung too high | Posters lowered to 0.25–0.95 m, floor texture added: ~266 features, 53 keyframes | Fixed |
| F-48 | 4.54 | Real robot: laser map fine, furniture map empty | The mapper looked for the camera under a fixed name from our old launch file; the Husarion RealSense driver uses another, so every picture was silently skipped | The mapper finds any `*depth_optical_frame` and logs which; warns every 10 s if none | Fixed (340 frames mapped) |
| F-49 | 4.54 | Real camera map full of speckles (7.95 m² of obstacles, 5× the laser's) | Real D435 noise the simulation lacks: flying pixels at object edges, scattered single points; the camera's own smoothing filters are probably off in the Husarion driver | Flying-pixel filter in `depth_obstacles.py`, blob cleanup (< 4 cells) in `furniture_mapper.py`; the thick walls point to a wrong camera pose in the robot model, so `camera_check.py` measures it | Built and tested in simulation; camera check and re-mapping on the robot open |
| F-50 | 4.54 | Simulation started with the OAK-D model although CAMERA=realsense; no camera clouds | `rosbot.sh` did not pass CAMERA to `make_sim_config.py`, whose default was still oakd | CAMERA passed on; default changed to realsense | Fixed |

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
| `robot_config/`, `overlay/` | Puts the camera (OAK-D or D435) on the robot, at the lower resolution |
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
| `launch/oakd.launch.py`, `config/oakd.yaml` | Start and settings of the real OAK-D camera (Step 4.46) |
| `scripts/record_video.py`, `config/video.rviz` | Records the demo video (Step 4.47) |
| `scripts/ekf_localizer.py` | EKF localizer with scan matching, the alternative to AMCL (`LOCALIZER=ekf`, Step 4.48) |
| `scripts/compare_localizers.sh`, `scripts/compare_localizers_report.py` | AMCL vs EKF comparison runs and their summary (Step 4.48) |
| `scripts/loc_error_logger.py` | Logs estimate vs true position during a run (Step 4.48) |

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
