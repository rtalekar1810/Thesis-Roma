# Work schedule: 15 October – 14 December 2026

43 working days (Monday–Friday), 8 hours a day, 40 hours a week: 344 hours in total. Theory and computer days alternate: 22 theory days (176 h) and 21 computer days (168 h). Theory follows the CMU 16-833 lectures in 'SLAM lectures.zip'; computer days follow the steps in the thesis log.

## Topics

| Topic | Hours | Days |
|---|---|---|
| A. Setup: ROS 2, Nav2, simulator | 24 | 3 |
| B. Probability and the Bayes filter | 16 | 2 |
| C. Particle filter and AMCL | 8 | 1 |
| D. Gaussians, Kalman filter, EKF, UKF | 40 | 5 |
| E. Mapping and SLAM (least squares, pose graphs) | 88 | 11 |
| F. 3D camera, depth mapping, change detection | 40 | 5 |
| G. Real robot preparation | 16 | 2 |
| H. Experiments in changing rooms | 48 | 6 |
| I. Own localizers: EKF, UKF, hybrid | 24 | 3 |
| J. Visual SLAM and camera relocalization | 16 | 2 |
| K. Writing: thesis log and paper | 24 | 3 |
| **Total** | **344** | **43** |

## Week 42: 12 Oct – 16 Oct (16 h)

**Thu 15 Oct · Theory · Thesis kick-off and ROS 2 basics** (topic A)
- 2 h: Define the thesis topic and the research question with the supervisor's notes
- 3 h: ROS 2 basics: nodes, topics, messages, launch files, the tf tree
- 2 h: Nav2 architecture: map server, AMCL, planner, controller, behaviour tree
- 1 h: Set up the thesis log and the folder structure

**Fri 16 Oct · Computer · First robot in the simulator (Steps 3.1–3.3)** (topic A)
- 3 h: Install the Husarion ROSbot XL Docker stack and start Gazebo with Nav2
- 2 h: Fix the overloaded computer: lower simulation load, close unused GUIs
- 2 h: Write one start script instead of four terminal windows (rosbot.sh)
- 1 h: Log Steps 3.1–3.3 with screenshots


## Week 43: 19 Oct – 23 Oct (40 h)

**Mon 19 Oct · Theory · Probability review (L02, L02b)** (topic B)
- 3 h: L02: random variables, joint and conditional probability, Bayes' rule
- 3 h: L02b: expectation, covariance, covariance of a linear transform
- 1 h: Work through the lecture examples by hand
- 1 h: Notes: how probability describes a robot's position

**Tue 20 Oct · Computer · Sending goals and tuning Nav2 (Steps 3.4–3.5)** (topic A)
- 2 h: Trace how the robot knows where it is: odom → map transforms in RViz
- 3 h: Send navigation goals and tune Nav2 (tolerances, speeds, inflation)
- 2 h: Repeat goals until the robot arrives reliably
- 1 h: Log Steps 3.4–3.5

**Wed 21 Oct · Theory · The Bayes filter (L03)** (topic B)
- 3 h: L03: belief, prediction step, correction step, Markov assumption
- 2 h: Motion model and measurement model, worked example of a 1D robot
- 2 h: Map the Bayes filter onto Nav2: which node predicts, which corrects
- 1 h: Summary notes for the theory chapter

**Thu 22 Oct · Computer · Two-phase test: map, then localize (Step 3.6)** (topic E)
- 3 h: Learn a map of the Husarion room with slam_toolbox
- 2 h: Save the map and restart in localization mode with AMCL
- 2 h: Drive a goal tour and compare estimate with Gazebo's true pose
- 1 h: Log Step 3.6

**Fri 23 Oct · Theory · Particle filters and Monte Carlo localization (L04–L05)** (topic C)
- 3 h: Particles, importance weights, resampling
- 2 h: Range sensor model: hit, short, max, random mixture
- 2 h: Read the AMCL parameters and connect each one to the theory
- 1 h: Notes: why particles can hold several guesses at once


## Week 44: 26 Oct – 30 Oct (40 h)

**Mon 26 Oct · Computer · Realistic office world (Step 3.7)** (topic E)
- 3 h: Build and load the office world in Gazebo
- 3 h: Map the office and run the two-phase test there
- 1 h: Compare map against the true room layout
- 1 h: Log Step 3.7

**Tue 27 Oct · Theory · The normal distribution (L06)** (topic D)
- 2 h: Multivariate Gaussian, marginals and conditionals
- 2 h: Mahalanobis distance and the χ² test for outliers
- 2 h: Uncertainty ellipses: how to read AMCL's covariance in RViz
- 2 h: Exercises and notes

**Wed 28 Oct · Computer · How much furniture does the laser miss? (Steps 4.1–4.2)** (topic F)
- 3 h: Script to compare the laser map with true furniture outlines
- 2 h: Result: only 26% of furniture in the laser map (chairs 0%)
- 2 h: Plan how a 3D camera could fill the gap
- 1 h: Log Steps 4.1–4.2 with figures

**Thu 29 Oct · Theory · Occupancy mapping and depth cameras** (topic E)
- 3 h: Occupancy grids and log-odds updates
- 2 h: Pinhole camera model: turning a depth pixel into a 3D point
- 2 h: How slam_toolbox builds and stores its map
- 1 h: Notes for the mapping section

**Fri 30 Oct · Computer · Camera on the simulated robot (Steps 4.3–4.4)** (topic F)
- 3 h: Add the depth camera to the simulated ROSbot XL
- 3 h: Write the camera programs: depth to points, floor filter, obstacle layer
- 1 h: Check point clouds in RViz
- 1 h: Log Steps 4.3–4.4


## Week 45: 02 Nov – 06 Nov (40 h)

**Mon 02 Nov · Theory · The Kalman filter (L07)** (topic D)
- 3 h: Linear Gaussian systems, prediction and update equations
- 2 h: Kalman gain: how much to trust sensor versus prediction
- 2 h: Derive the update for a 1D example by hand
- 1 h: Notes

**Tue 03 Nov · Computer · Camera mapping runs, part 1 (Steps 4.5–4.10)** (topic F)
- 6 h: Mapping runs with the camera: fix floor noise, timing, frame errors
- 1 h: Record each failure in the problem list
- 1 h: Log the runs

**Wed 04 Nov · Theory · The extended Kalman filter (L08–L09, EKF part)** (topic D)
- 3 h: Linearisation with Jacobians, EKF prediction and update
- 2 h: Jacobians of the robot motion model on SE(2)
- 2 h: How robot_localization fuses wheels and IMU on the real robot
- 1 h: Notes

**Thu 05 Nov · Computer · Camera mapping, part 2, and test E1 (Steps 4.11–4.17)** (topic F)
- 4 h: Remaining mapping runs until the camera furniture map works
- 2 h: Test E1: furniture coverage rises from 26% to 73%
- 1 h: Figures for the result
- 1 h: Log Steps 4.11–4.17

**Fri 06 Nov · Theory · SLAM as least squares (L10)** (topic E)
- 3 h: SLAM as MAP inference, factor graphs
- 3 h: From probabilities to a least-squares problem
- 2 h: Notes: how a pose graph represents a robot's path


## Week 46: 09 Nov – 13 Nov (40 h)

**Mon 09 Nov · Computer · Navigation tests N1–N4 (Steps 4.18–4.22)** (topic H)
- 2 h: N1, N2: navigation with new objects
- 2 h: N3: laser only, robot stuck on the low box, 4.5 m drift
- 2 h: N4: same scene with the camera on
- 2 h: Log Steps 4.18–4.22, take the missing pictures

**Tue 10 Nov · Theory · Sparse least squares (L11–L12)** (topic E)
- 3 h: Normal equations, Cholesky and QR factorisation
- 2 h: Sparsity, fill-in, variable ordering
- 2 h: Why pose graphs are sparse: the information matrix
- 1 h: Notes

**Wed 11 Nov · Computer · Real robot preparation (Steps 4.23–4.30)** (topic G)
- 2 h: Pictures of the test rooms; check the old robot project for reuse
- 2 h: One switch for simulation or real robot; robot-side files and commands
- 2 h: Pre-flight check; make the simulated robot match the real one
- 2 h: Find the sensor positions on the real robot; log Steps 4.23–4.30

**Thu 12 Nov · Theory · Nonlinear least squares (L13)** (topic E)
- 3 h: Gauss–Newton and Levenberg–Marquardt
- 2 h: Link: slam_toolbox's solver is LM with sparse Cholesky
- 2 h: Small worked example of one GN iteration
- 1 h: Notes

**Fri 13 Nov · Computer · How-to guide and the lab test (Steps 4.31–4.33)** (topic H)
- 2 h: Write the 'how to run' guide
- 3 h: Add the lab room and one script for the whole test
- 2 h: First full test in the lab
- 1 h: Log Steps 4.31–4.33


## Week 47: 16 Nov – 20 Nov (40 h)

**Mon 16 Nov · Theory · Rotations and manifolds (L14)** (topic E)
- 3 h: SO(2), SE(2), SO(3), SE(3); composing poses with ⊕
- 3 h: Optimising on manifolds: local updates and the exponential map
- 2 h: Notes: why angles need special care in filters

**Tue 17 Nov · Computer · New office map, objects and a walking person (Steps 4.34–4.37)** (topic H)
- 2 h: Prepare the full test for the real robot
- 2 h: New office map; do new objects get detected?
- 3 h: Walking person: robot standing, then robot driving
- 1 h: Log Steps 4.34–4.37

**Wed 18 Nov · Theory · Inertial navigation (L15)** (topic D)
- 3 h: IMU measurements, integration, bias
- 2 h: Preintegration idea
- 2 h: What the IMU can and cannot tell about wheel slip
- 1 h: Notes

**Thu 19 Nov · Computer · Office map reruns and CPU load (Steps 4.38–4.44)** (topic H)
- 3 h: Re-learn the office map (bent map, then fourth run: 93% of walls within 5 cm)
- 2 h: Object detection and walking person with the fourth map
- 2 h: Measure CPU and memory of the whole system; first real-robot network test
- 1 h: Log Steps 4.38–4.44

**Fri 20 Nov · Theory · Factor graphs book and robust estimation** (topic E)
- 4 h: Dellaert & Kaess: factor graphs, MAP inference
- 2 h: Robust error functions (Huber) and outliers
- 2 h: Notes


## Week 48: 23 Nov – 27 Nov (40 h)

**Mon 23 Nov · Computer · Problem list and code clean-up** (topic K)
- 3 h: Go through all failures, complete the problem list F-01 to F-34
- 3 h: Error handling in the start and test scripts
- 2 h: Put the code into git, write commit notes

**Tue 24 Nov · Theory · Experiment design for localization** (topic H)
- 3 h: Define scenarios: unchanged, new objects, walking person, wrong start
- 2 h: Metrics: mean, 95th percentile, max error, time above 0.30 m, goals really reached
- 2 h: Design my own scan-matching EKF localizer on paper
- 1 h: Notes

**Wed 25 Nov · Computer · Real robot network fix (Step 4.45)** (topic G)
- 4 h: Debug: no data outside the robot's containers
- 3 h: UDP-only Fast DDS settings on the laptop, matching the robot
- 1 h: Log Step 4.45

**Thu 26 Nov · Theory · Sequential estimation (L16)** (topic E)
- 3 h: Filtering versus smoothing
- 3 h: Marginalization and the Schur complement, fixed-lag smoothing
- 2 h: Notes: where my EKF sits between filtering and smoothing

**Fri 27 Nov · Computer · My own EKF localizer** (topic I)
- 4 h: Write the EKF: prediction from odometry, scan matcher as measurement
- 2 h: Add the χ² gate for matches
- 2 h: First test drives and debugging


## Week 49: 30 Nov – 04 Dec (40 h)

**Mon 30 Nov · Theory · Inference in graphical models (L19–L20)** (topic E)
- 3 h: Variable elimination, Bayes nets
- 3 h: The Bayes tree
- 2 h: Notes

**Tue 01 Dec · Computer · Comparison scripts, first AMCL vs EKF runs** (topic I)
- 4 h: Automatic run script: start stack, drive tour, log true and estimated pose
- 2 h: Report script: tables and error plots
- 2 h: First comparison runs

**Wed 02 Dec · Theory · Incremental SLAM (L21–L22) and stereo depth** (topic E)
- 3 h: iSAM and iSAM2: updating instead of re-solving
- 3 h: Stereo cameras: disparity and z = f·B/d, error growing with distance²
- 2 h: Notes for the OAK-D change

**Thu 03 Dec · Computer · Switch to the OAK-D camera (Step 4.46)** (topic F)
- 4 h: Replace the RealSense with the OAK-D in simulation and the robot setup
- 3 h: Re-test object detection: 6 of 6, no false alarms
- 1 h: Log Step 4.46

**Fri 04 Dec · Theory · UKF (L08–L09, UKF part) and first results** (topic D)
- 3 h: Sigma points and the unscented transform
- 3 h: Analyse AMCL vs EKF: why the EKF cannot recover from a wrong start
- 2 h: Notes


## Week 50: 07 Dec – 11 Dec (40 h)

**Mon 07 Dec · Computer · Demo video and the full AMCL vs EKF test (Steps 4.47–4.48)** (topic H)
- 3 h: Demo video: learn the map, then find 6 new objects (three takes)
- 4 h: 16 comparison runs, invalid runs repeated
- 1 h: Log Steps 4.47–4.48

**Tue 08 Dec · Theory · ORB-SLAM and VLOAM (L17)** (topic J)
- 3 h: ORB features, bag of words, relocalization
- 2 h: VLOAM: visual plus laser odometry
- 3 h: Design the hybrid localizer and its integrity monitor

**Wed 09 Dec · Computer · UKF, hybrid localizer and batch A (Steps 4.51–4.52)** (topic I)
- 2 h: UKF localizer and its comparison runs
- 3 h: Hybrid localizer: EKF + AMCL + scan-fit health check
- 3 h: Start batch A: 7 tests × 4 runs × 3 methods, analyse

**Thu 10 Dec · Theory · KinectFusion/NeRF overview and paper writing** (topic K)
- 2 h: L18: KinectFusion and NeRF (overview only)
- 6 h: Write the paper: introduction and theory chapter (Steps 4.49–4.50)

**Fri 11 Dec · Computer · ORB relocalization and batch B (Step 4.53)** (topic J)
- 3 h: Textured office world and the keyframe database
- 3 h: ORB relocalizer: matching, PnP, plausibility checks
- 2 h: Batch B runs in the textured office, analyse


## Week 51: 14 Dec – 18 Dec (8 h)

**Mon 14 Dec · Theory · Paper results, IEEEtran, and next steps** (topic K)
- 4 h: Paper: results, discussion, figures; IEEEtran single-column build
- 2 h: Update thesis log Steps 4.51–4.53 and section 5
- 2 h: Plan next steps: real robot, F-40, F-42
