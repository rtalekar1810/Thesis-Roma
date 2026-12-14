# My coding work, day by day

15 October – 11 December 2026 · 41 working days

## What the project is about

A robot first drives through a room and draws a map. Later the room changes: chairs move, boxes appear, people walk by. My thesis asks whether the robot still knows **where it is** on its map when the room no longer matches it, and how to make that more reliable.

All tests ran in a **simulator**, where the robot's true position is always known. The real robot is a Husarion ROSbot XL.

## Words used below

| Word | Meaning |
|---|---|
| **Simulator (Gazebo)** | A 3D computer program with a virtual robot in a virtual room. The robot's true position is always known, so errors can be measured exactly. |
| **Viewer (RViz)** | Shows what the robot believes: its map, what its sensors see, and where it thinks it is. |
| **Navigation software (Nav2)** | Give it a goal and it plans a path and drives the robot there. |
| **Map drawing (slam_toolbox)** | Draws the map of a room while the robot drives through it. |
| **Laser scanner** | A spinning sensor that measures distances in one flat slice around the robot, about 16 cm above the floor. |
| **Depth camera** | A camera that also measures how far away everything is, so it sees in 3D. |
| **Localization** | Working out where the robot is on its map. This is the topic of the thesis. |
| **AMCL** | The standard localization method. It keeps hundreds of guesses and keeps the ones that fit the laser best. Robust, but not very precise. |
| **EKF / UKF** | Localization methods I wrote myself. They keep one best guess and are more precise, but can't recover once they are wrong. |
| **Hybrid** | My combination of both that switches when the robot seems lost. |
| **Wrong start** | The robot is told it starts somewhere it is not, as if someone gave it the wrong position. |
| **Kidnapped robot** | The robot is picked up and carried somewhere else while it is running. Everything it believed is suddenly wrong. |
| **ORB features / ORB-SLAM** | ORB features are small recognisable corners in a camera picture. ORB-SLAM is a well-known method that uses them to recognise places. |
| **Error** | The distance between where the robot thinks it is and where it really is. |

## 15 Oct – 16 Oct

### Thursday 15 October: Installing the robot software

Before anything else I needed the basic robot software on my laptop. I installed ROS 2, the standard robot framework, and tested it with two small demo programs that send messages to each other. They worked, so the base was ready.

- 3 h: Install ROS 2 (version Humble) on the laptop
- 2 h: Test it with two demo programs that talk to each other
- 2 h: Install the Python maths and plotting libraries
- 1 h: Set up the project folder and my work log

### Friday 16 October: Installing the simulator and the navigation software

Next I needed a virtual world and the software that lets a robot find its way. I installed the Gazebo simulator, the navigation software Nav2 and the map-drawing program slam_toolbox. An empty virtual world opened without problems.

- 3 h: Install the Gazebo simulator and its link to ROS 2
- 3 h: Install Nav2 (navigation) and slam_toolbox (map drawing)
- 2 h: Test: open an empty virtual world and the RViz viewer


## 19 Oct – 23 Oct

### Monday 19 October: Getting the virtual robot

Instead of building a robot model myself, I used the robot maker Husarion's own software. I downloaded and compiled it, and the virtual ROSbot appeared in the simulator.

- 2 h: Prepare a workspace for the robot software
- 3 h: Download Husarion's robot packages and their dependencies
- 2 h: Compile them
- 1 h: Test: the virtual robot appears in the simulator

### Tuesday 20 October: First drive in the simulator

I followed Husarion's guide to make the robot drive by itself. It failed in four places: a missing start file, a wrongly named robot part, a crashing viewer, and the robot not knowing where it started. After fixing each one, the robot drove and the viewer showed what it saw.

- 2 h: Start the robot, the navigation software and the viewer
- 2 h: Fix a wrongly named robot part in the navigation settings
- 2 h: Fix the viewer crashing when started from my code editor
- 2 h: Tell the robot its starting position so it knows where it is

### Wednesday 21 October: One command to start everything

Starting four programs by hand every time was slow, and the laptop kept freezing. I found the simulator was using almost four processor cores, so I started it differently and wrote one script that starts everything in the right order.

- 2 h: Find out why the laptop froze (the simulator used about 4 processor cores)
- 4 h: Write one start script that starts every program in order and waits for each
- 1 h: Fix a script setting that clashed with the robot software
- 1 h: Write it up in my log with a screenshot

### Thursday 22 October: Understanding how the robot knows where it is

Before testing how robust localization is, I wanted to understand how it works. I watched the robot's position guesses in the viewer, then fixed three navigation settings that were wrong. After that the robot drove to any point I gave it.

- 2 h: Watch the robot's position guesses in the viewer
- 2 h: Add a command that sends the robot to a point
- 3 h: Fix three navigation settings (wrong sensor names, too small an obstacle area)
- 1 h: Test several goals and write it up

### Friday 23 October: Letting the robot explore by itself

A real robot in a new building has to explore on its own, so I wrote a program that sends it towards the edges of the unknown area. It explored the whole test room and drew a map.

- 5 h: Write an exploration program: drive to the edge of what is known, repeat
- 2 h: Set up the map-drawing program and commands to draw and save a map
- 1 h: Test it in the first test room


## 26 Oct – 30 Oct

### Monday 26 October: Noticing new objects

To test a changing room, I needed objects that are not on the map and a way for the robot to notice them. I wrote a detector that compares what the laser sees with the map, and a script that places chairs, a cabinet, a bin and a walking person. At first the detector found nothing, because the robot's position arrived too late; a short wait fixed it.

- 4 h: Write a detector: laser points that are not on the map become 'new objects', moving ones are marked 'moving'
- 1 h: Fix: the detector threw away every scan because the position arrived late
- 3 h: Write a script that places test objects and a walking person in the simulator

### Tuesday 27 October: First full test: learn the map, then change the room

This was my first full test in two phases: first the robot learns the map, then the room is changed and the robot drives through it. It mapped the room in about 6 minutes, reached its goal and found all 4 objects. The ready-made map from Husarion was 2 m off, so I decided the robot always learns its own map.

- 2 h: Phase 1: the robot maps the room by itself (about 6 minutes)
- 1 h: Notice the ready-made map is 2 m off; always use the robot's own map
- 3 h: Phase 2: add objects and a person, drive to a goal and back, check what was found
- 2 h: Write it up with pictures of the map and the room

### Wednesday 28 October: Building a realistic office

The first room was too simple, so I built a realistic office with desks, chairs, a meeting room and a kitchen. I also wrote a program that scores a learned map against the true room, so I could measure map quality instead of judging by eye.

- 5 h: Build a virtual office: open-plan desks, chairs, meeting room, manager's office, kitchen
- 3 h: Write a program that compares the robot's map with the true room and gives a score

### Thursday 29 October: Testing in the office

I repeated the two-phase test in the office. The detector made several mistakes, such as reporting old furniture as new, so I tuned it. Afterwards the robot made 8 of 8 trips, but I noticed that desk tops and chair seats were missing from its map.

- 2 h: Map the office (6.6 minutes); 99% of walls correct
- 3 h: Fix detector mistakes: old furniture reported as new, one chair reported many times
- 2 h: Make the robot update its position more often
- 1 h: Result: 8 of 8 trips; write it up

### Friday 30 October: How much furniture does the laser miss?

I suspected the laser misses most furniture, because it only sees one flat slice about 16 cm above the floor. I changed the scoring to check everything the robot could bump into. Only 26% of the furniture was in the map, so I decided to add a 3D camera.

- 4 h: Change the scoring to check everything from 3 cm to 1 m high
- 2 h: Result: only 26% of the furniture is in the laser map; chairs almost 0%
- 2 h: Plan how a depth camera could fill the gaps


## 02 Nov – 06 Nov

### Monday 02 November: Adding a 3D camera

To see what the laser misses, I put a depth camera on the virtual robot. I wrote a program that turns the camera picture into 3D points and removes the floor. The points looked right in the viewer.

- 3 h: Put a depth camera on the virtual robot
- 4 h: Write a program that turns the depth picture into 3D points and removes the floor
- 1 h: Check the 3D points in the viewer

### Tuesday 03 November: A second map from the camera

I wanted a map of what the camera sees, so I wrote a furniture mapper and a script that merges it with the laser map. I also let the navigation avoid what the camera sees.

- 4 h: Write a furniture mapper: camera points become a furniture map
- 2 h: Merge the laser map and the furniture map
- 2 h: Let the navigation avoid what the camera sees

### Wednesday 04 November: Mapping with the camera, first runs

I tried mapping the office with the camera on. The first run crashed, the second never started because old programs were still running, and the third overloaded the processor. I fixed each one and brought the camera program down to 69% of one processor core.

- 2 h: Fix a crash in the furniture mapper
- 3 h: Fix: old programs from earlier tests disturbed new ones; 'stop' now closes everything
- 2 h: Make the camera program much cheaper (from 4 cores to 0.7 of one core)
- 1 h: Write up the runs

### Thursday 05 November: Mapping with the camera, more runs

The runs still failed, so I tested whether the camera simply sent too much data. Lowering it helped but did not solve it. A run without the camera showed that some delay is normal in the slow simulation, so I made the navigation more patient.

- 2 h: Reduce the camera picture size and rate to what the real camera will use
- 2 h: Compare with a run without the camera
- 3 h: Make the navigation and map drawing more patient with late data
- 1 h: Check the camera's obstacles one by one: they were real chair bases

### Friday 06 November: Finding the pattern

After more runs I found the pattern: the navigation stopped getting position updates, but only when camera points were in its obstacle map. I also saw the navigation report 'arrived' while the robot stood still, so I decided to always check against the true position. With a workaround, the whole office was mapped in 6.5 minutes.

- 2 h: Fix: a second simulator was still running in the background
- 2 h: Decide: every trip is checked against the robot's true position, not the software's 'arrived'
- 2 h: Find the pattern behind the failures and use a workaround while mapping
- 2 h: Successful run: the whole office mapped in 6.5 minutes


## 09 Nov – 13 Nov

### Monday 09 November: Does the camera make the map better?

Now I could measure the effect of the camera. With the camera, the furniture in the map rose from 26% to 73%. In the first driving test the camera found a low box the laser cannot see, but it also reported 55 'objects' that were really just the floor. When the robot brakes it tips forward slightly, so the camera sees the floor a few centimetres higher than it is and mistakes it for small objects. I fixed this by ignoring anything lower than 6 cm or further than 2 m away, and anything seen in only one camera picture.

- 3 h: Score the combined map: furniture rises from 26% to 73%
- 3 h: Driving test with 6 new objects and a walking person
- 2 h: Stop the floor being reported as objects (55 false reports): ignore anything lower than 6 cm or further than 2 m

### Tuesday 10 November: When the robot gets lost

I wanted to see what happens when the robot meets something it cannot see. With the laser only, it got stuck on a 10 cm box, its wheels kept spinning, and it believed it had moved 4.5 m. With the camera on, its error stayed under 10 cm. This is the core problem of my thesis.

- 2 h: Test with the camera: the robot was once 9.3 m off after getting stuck
- 2 h: Test with the laser only: stuck on a low box, its position estimate drifts 4.5 m
- 2 h: Same test with the camera: error stays under 10 cm
- 2 h: Write up the day and take the missing screenshots

### Wednesday 11 November: Preparing for the real robot

I wanted to test on the real robot too, so I checked an older project that already used it. The real robot is a bigger model with a different laser. I added one switch so the same scripts can run in the simulator or on the real robot.

- 1 h: Take pictures of the virtual test rooms
- 3 h: Study the older real-robot project: which robot, computer and laser it uses
- 2 h: Make my programs work with the real robot's clock
- 2 h: One switch: simulator or real robot

### Thursday 12 November: Files for the real robot

A real robot needs extra care: limited Wi-Fi and safety. I set it up so the camera is processed on the robot and only small data goes over Wi-Fi, and the robot is driven by hand at walking speed while mapping. Every robot command first checks the connection.

- 3 h: Prepare the camera software that runs on the robot itself
- 1 h: Only small amounts of data go over Wi-Fi
- 3 h: Robot commands: drive by hand while mapping, 'stop' stops the motors
- 1 h: Clear message when the robot cannot be reached

### Friday 13 November: A check before every robot test

The robot was not available, so I wanted to catch problems in advance. I wrote a pre-flight check that shows PASS, WARN or FAIL for every sensor and checks the two computers' clocks. I also made the virtual robot identical to the real one.

- 3 h: Write a pre-flight check: PASS / WARN / FAIL for each sensor and the clocks
- 3 h: Make the virtual robot match the real one (model, wheels, laser)
- 2 h: Note where the sensors sit on the real robot (still to be measured)


## 16 Nov – 20 Nov

### Monday 16 November: One command for the whole test

Every test step was still started by hand. I wrote one script that runs the whole test: draw the map, score it, add objects and a person, drive a tour and write a report. I also built a second room, a lab.

- 2 h: Write a 'how to run' guide
- 2 h: Build a second virtual room: a lab
- 3 h: One script for the whole test, ending with a report
- 1 h: The tour now checks the robot's true position after every goal

### Tuesday 17 November: First full test in the lab

The first full test in the lab showed what still breaks. Small bugs stopped it (wrong picture format, wrong room in the scoring, a bad position reading), and I fixed them. In the third run the robot got lost next to the lab stools.

- 2 h: Fix: the test stopped because of a picture format
- 2 h: Fix: the map was scored against the wrong room
- 2 h: Fix: the tour read the robot's position wrongly
- 2 h: Third run: robot lost next to the stools; noted as an open problem

### Wednesday 18 November: Real-robot tools, new objects and a walking person

A real robot has no simulator to tell its true position, so I designed tape crosses on the floor as reference points. In the simulator I then tested a new office map: all 6 objects were found, and the walking person was recognised as moving. One person sometimes shows up as several people, which is still open.

- 2 h: Tape crosses on the floor as true positions for the real robot; a guided test script
- 2 h: New office map: all 6 new objects found
- 2 h: Walking person, robot standing and driving: recognised as moving
- 2 h: Save the code in version control; write a guide for the real robot

### Thursday 19 November: A bent map, computing power, and a network problem

I drew the office map again and it came out bent, so I learned that every map must be checked before use. The fourth map was the best so far (93% of walls within 5 cm). I measured how much computing power the system needs. On the real robot no data reached the laptop, because of a network setting inside the robot's software containers.

- New map came out bent; keep the good one; fourth map is the best
- Object and person tests with the best map
- Measure processor and memory use of every program
- Real robot: find why no data reaches the laptop
- Worked in the lab with Emma

### Friday 20 November: Fixing the robot's network

I wanted the network fix to reach every part of the robot's software. I applied it to all parts and tested the start, map and check commands from the laptop.

- 3 h: Apply the network setting to every part of the robot software
- 3 h: Test the robot commands from the laptop
- 2 h: Write the steps into the robot guide


## 23 Nov – 26 Nov

### Monday 23 November: Organising the maps and making pictures as proof

I had several office maps and wanted every test to use the same checked one, so I saved each in its own folder. My results also needed pictures to be convincing, so I made maps of the detected objects, plots of the tracked person and a chart of computing power.

- Save each map in its own folder; all tests use the same checked map
- Pictures comparing the bent and the good map
- Maps and screenshots of the detected objects
- Plots of the walking person and a chart of computing power
- Worked in the lab with Emma

### Tuesday 24 November: Comparing the robot's network with mine

The robot's network still didn't match my laptop, so I collected the robot's real setup and compared it with mine. Only one network setting differed. I tested it on the laptop with two small programs, and the messages arrived.

- 3 h: Collect the robot's real software setup and compare it line by line
- 1 h: Find the one network setting that differs
- 3 h: Test the setting on the laptop with two small programs
- 1 h: Check that no older setting overrides it

### Wednesday 25 November: Network fix finished

I finished the network fix, removed two old settings that could override it, and checked the robot side and the pre-flight check. It is ready for the next day with the real robot.

- 3 h: Final network setting on the laptop; remove two old conflicting settings
- 2 h: Check the robot's own settings and the pre-flight check
- 2 h: Update the robot guide
- 1 h: Save everything in version control

### Thursday 26 November: The camera on the real robot

I spent most of the day in the lab with Emma. The robot's camera gave us trouble, so I prepared a backup plan with a different camera. In the end the original camera worked, so the robot keeps the Intel RealSense.

- Tried the Intel RealSense camera on the real robot: it was not working
- Wrote code for a Luxonis OAK-D camera as a replacement and tested it in the simulator
- Before installing the OAK-D, tried the RealSense once more: it worked


## 30 Nov – 04 Dec

### Monday 30 November: Testing the backup camera in the simulator

I tested the OAK-D backup code in the simulator, so it is ready if the RealSense fails again. All 6 objects were found with no false alarms, but once the robot got wedged between a plant pot and a wall.

- Test the OAK-D backup code in the simulator: 6 of 6 objects found, no false alarms
- Fix: the test drove to the lab's goals inside the office
- The robot got wedged next to a plant; repeat the test from a fresh start
- Save everything in version control
- Worked in the lab with Emma

### Tuesday 01 December: Clearer error messages

Long test runs sometimes failed silently when one program didn't start. I added clear error messages and checks, and tested them with deliberate failures.

- 4 h: Clear error messages and checks when a program fails to start
- 2 h: Test with deliberate failures (missing map, simulator not starting)
- 2 h: Automatic restart when a test drive does not start properly

### Wednesday 02 December: My own localization method (EKF)

The standard method (AMCL) is robust but not very precise, so I thought a Kalman filter that matches the laser to the map could do better. I wrote one: it predicts the movement from the wheels, corrects it with the laser, and ignores laser matches that are implausible.

- 3 h: Prediction: move the position estimate with the wheel movement
- 3 h: Correction: shift the laser scan around until it fits the map best
- 2 h: Ignore implausible matches; give the result to the navigation

### Thursday 03 December: Measuring the error during a drive

To compare methods fairly I needed the error over the whole drive, not only at the goals. I wrote a logger that records where the robot thinks it is and where it really is, and made my method selectable with one setting.

- Logger: estimated position against true position, during the whole drive
- One setting chooses the localization method
- Test drives in the office; tune my method
- Worked in the lab with Emma

### Friday 04 December: Standard method against my method

I compared AMCL with my EKF in four situations: an unchanged room, 6 new objects, a walking person, and a **wrong start**, where the robot is told it starts 1 m from where it really is. My method was about twice as precise (7 cm against 15 cm). But with the wrong start, only AMCL found its true position again; my method stayed 1.4 m off and didn't notice.

- 2 h: A script that runs many test drives automatically
- 2 h: A script that turns the results into tables and plots
- 4 h: 16 test drives: AMCL against my EKF in four situations


## 07 Dec – 11 Dec

### Monday 07 December: Why does my method fail? A third method

I wondered whether my method fails because of a mathematical simplification, so I built a version without it (UKF). It gave the same results, including the failed wrong start. So the real problem is that my method keeps only one guess and only searches close to it. I also wrote the scripts that make the figures for my paper.

- Build the UKF version of my method
- 8 test drives and the comparison
- Scripts that make the paper's figures
- Worked in the lab with Emma

### Tuesday 08 December: The lost and the kidnapped robot

A robot can be lost in two ways. With a **wrong start** it is told the wrong starting position. A **kidnapped robot** is picked up and carried somewhere else while it is running, so everything it believed suddenly becomes wrong. I added both tests, two harder wrong starts (up to 1.5 m off), and a test with new objects placed at random spots, so the results don't depend on one lucky layout.

- 2 h: Kidnap test: move the robot to another room while it is running
- 2 h: Two harder wrong-start tests
- 2 h: Place test objects at random free spots, repeatable with a seed
- 2 h: Measure how long it takes to find the true position again

### Wednesday 09 December: A hybrid: precise, and notices when it is lost

Since AMCL is robust and my EKF is precise, I combined them. My EKF drives; AMCL runs alongside as a second opinion. An 'am I lost?' check measures how well the laser fits the map. If AMCL's position clearly fits better, three checks in a row, the hybrid switches to it. In a first test it recovered from a 1 m wrong start in about 28 seconds.

- 3 h: Run both methods side by side
- 3 h: 'Am I lost?' check: how many laser points land on a wall of the map
- 1 h: Switch rule: change to AMCL only if it clearly fits better several times
- 1 h: First test: recovered from a wrong start in about 28 s

### Thursday 10 December: Testing the hybrid: 84 drives

I tested AMCL, my EKF and the hybrid in 7 situations, 4 times each. The hybrid kept the precision (about 7 cm), recovered from all 12 wrong starts, and in one run where the robot got stuck and the EKF drifted 9.4 m, it stayed at 7 cm. It also reached the most goals (29 of 36). But no method recovered from the kidnap, because they only look near where they last were.

- 84 test drives: three methods, seven situations, four runs each
- Analysis: error, recovery time, goals really reached
- Note what still fails: the kidnap, and turning on the spot
- Worked in the lab with Emma

### Friday 11 December: Recognising places with the camera (ORB-SLAM idea)

To solve the kidnap, the robot must recognise where it is from what it sees, like the well-known ORB-SLAM method does. My plain virtual office had too little to recognise, so I added posters and a patterned floor and stored snapshots of places with their map positions. When lost, the robot now compares its current picture with the snapshots and computes its position. It recovered from 4 of 4 kidnaps within about 10 seconds, and from a wrong start in 6–18 seconds instead of 48–89.

- 2 h: Office version with posters on the walls and a patterned floor
- 2 h: Drive once and store snapshots of places with their map positions
- 2 h: Compare the current picture with the snapshots and compute the position
- 2 h: 24 test drives, with and without the camera, and analysis
