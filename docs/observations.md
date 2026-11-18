# Observations

**Thesis:** *Improving ROS 2/Nav2 Localization Robustness in Dynamic and Changing Indoor Environments*

**Research question:** How can the localization and SLAM performance of a ROS 2/Nav2 mobile robot be improved when the current LiDAR observations differ significantly from the reference map due to dynamic or changed environments?

This document collects what I observed in my experiments so far. For each observation, I describe the concept I used, the result, and what it means for the research question. The detailed work steps, problems and fixes are in the work log (`thesis_log.md`).

*All results so far come from simulation (Gazebo). Real-robot experiments are being prepared (Section 9).*

---

## 1. Experimental setup

**Robot and sensors.** A Husarion ROSbot, a small four-wheeled robot, carries a 2D laser scanner (LiDAR) that measures distances all around the robot in one horizontal plane. In the second part of the work, it also carries an Intel RealSense D435 depth camera, which measures the distance of every pixel in front of the robot. In the latest stage (Section 9), the simulated robot was replaced by the exact model used in the lab, a ROSbot XL with an RPLIDAR A2M12.

**Software.** Navigation uses the standard ROS 2 navigation framework Nav2. Maps are built with slam_toolbox, a graph-based SLAM method. The robot localizes on a finished map with AMCL, a particle filter.

**Test environments.** Two simulated rooms were used (Figures 1 and 2):
- A **simple room** of about 20 × 20 m with tall, solid walls and pillars. Everything in it is fully visible to the laser.
- A **14 × 10 m office** that I designed to be realistic and difficult. It has desks and tables on thin legs, office chairs on a single post with a flat base, a kitchenette, a meeting room, a print room and a manager's office.

**Changing the environment.** After the robot had learned the map, I added objects that were not in it: two chairs, a cabinet, a bin, a side table on thin legs, a **10 cm low box**, and a person walking up and down (Figure 3).

![The office from above](images/env_office_topdown.png)
*Figure 1: the simulated office from above: open-plan area (left), meeting room, print room and manager's office (right).*

![The office open-plan area](images/env_office_openplan.png)
*Figure 2: furniture as the robot meets it. Desks stand on side panels, and chairs on a thin post with a flat base.*

![The office with test objects](images/env_office_topdown_test_objects.png)
*Figure 3: the "changed" office: objects that are not in the robot's map, including the low box and a walking person (red circle).*

---

## 2. Observation 1: in an unchanged room, laser-based mapping and localization work very well

**Concept.** The robot builds its map with **graph-based SLAM**:
- Each new laser scan is aligned to the map built so far (**scan matching**). This corrects the position estimate from the wheels (odometry).
- When the robot returns to a known place, the accumulated drift is corrected for the whole map at once (**loop closure**).
- The robot explored autonomously by repeatedly driving to the border between known and unknown space (**frontier exploration**).

On the finished map, the robot localizes with **AMCL**, a particle filter. Many position hypotheses are moved with the odometry and weighted by how well the laser scan matches the map at each hypothesis.

**Result.**
- In the simple room, 98% of the mapped walls were within 15 cm of their true position.
- In the office, judged by what a laser at its height can see, 99.4% of the walls were within 10 cm, and 97.5% of everything was found.
- All 8 navigation trips in the office succeeded.

**Meaning.** When the environment matches what the laser expects, standard laser SLAM and AMCL are accurate and reliable. This is the baseline for all further observations.

![Map learned in the office](images/s1_office_lidar_map.png)
*Figure 4: the office map learned with the laser only.*

---

## 3. Observation 2: a 2D laser misses most of the furniture

**Concept.** A 2D laser measures only **one horizontal plane**, here 13 cm above the floor. To measure what this means, I compared the map not only with what the laser can see, but with **everything between 3 cm and 1 m above the floor**, which is everything the robot can actually collide with. For each piece of furniture, I measured how much of its outline appears in the map.

**Result.** The same map that looked almost perfect contained only **26% of the furniture outlines**:

| Furniture | Share of outline in the laser map |
|---|---|
| Chairs (21) | 0.9% |
| Meeting table | 5.4% |
| Desks (14) | 44.1% |
| All furniture (48) | 26.0% |

Office chairs show the reason (Figure 6). Their bases are below the laser and their seats are above it, so the laser sees only the thin post.

**Meaning.** A laser map can look complete and still miss most of what a robot can hit. It also means that **the laser's view of a room depends strongly on the height of its plane**. When furniture is moved, only a few points in the scan change, and that change is hard to detect.

![Laser map vs. full footprint](images/e0_lidar_map_vs_full_footprint.png)
*Figure 5: the laser map compared with everything the robot can collide with. Blue areas are real furniture that is missing from the map.*

![Office chairs](images/office_chair_bases_closeup.png)
*Figure 6: office chairs. The bases are below the laser plane and the seats above it.*

---

## 4. Observation 3: a depth camera fills most of the gap

**Concept.** I built a separate **3D furniture map** from the depth camera, using five ideas:
1. **Back-projection with the pinhole camera model:** each depth pixel is turned into a 3D point, using the camera's focal length and image centre.
2. **Coordinate transformation:** each point is placed in the room, using where the camera is mounted on the robot and where SLAM says the robot is.
3. **Voxel grid:** the space from 3 cm to 1 m above the floor is divided into 5 cm cubes.
4. **Probabilistic occupancy mapping with log-odds:** a cube where a point lands collects evidence for "occupied". Every cube the camera's line of sight passes through collects evidence for "free" (**ray casting**). The evidence is limited, so the map can change again when furniture moves. Working in 3D means that looking *under* a table clears the floor but keeps the table top.
5. **Projection:** the 3D map is flattened onto the floor plan (a spot is an obstacle if any cube above it is occupied) and combined with the laser map.

The laser continued to be used alone for localization. The camera's narrow 87° view would have made scan matching less reliable.

**Result.**

| | Laser map | **Laser + camera map** |
|---|---|---|
| Chairs | 0.0% | **68.8%** |
| Meeting table | 1.2% | **86.9%** |
| Desks | 42.8% | **82.9%** |
| All furniture | 26.3% | **72.9%** |
| Correct (map points within 10 cm of a real object) | 99.9% | **99.9%** |

**Meaning.** The camera almost **triples** the furniture in the map without adding wrong obstacles. Each sensor has a clear role: the laser for localization (360°, long range), and the camera for the 3D shape of obstacles.

![Furniture coverage](images/e1_furniture_coverage_chart.png)
*Figure 7: share of each furniture type in the map: laser only vs. laser + camera.*

![Merged map vs. truth](images/e1_merged_map_vs_full_footprint.png)
*Figure 8: the combined map compared with the real room. Purple = correctly mapped. Desks, chairs and the meeting table are now filled in.*

---

## 5. Observation 4: changes in the room can be detected, but camera noise must be filtered

**Concept.** To detect changes, I compared each new measurement with the saved map. Points far from anything in the map are new:
- Nearby points are grouped into objects (**clustering**).
- Each object is followed over time (**tracking**) and labelled "static" or "moving" by how far and how fast it moves.

**Result.**
- **Laser only:** all placed chairs, cabinets and bins were found, each within about 25 cm, and the walking person was labelled "moving".
- **With the camera:** the detector also found the **10 cm low box, which the laser cannot see**. At first, however, it produced 61 reports, about 55 of them false. When the robot brakes, it tips very slightly, and the floor 2–3 m ahead appears a few centimetres high.
- **After filtering:** using only camera points at least 6 cm high, at most 2 m away, and seen in 2 of 3 pictures, the detector made 21 reports. All of them were real objects or the walking person.
- **Remaining weakness:** an object that leaves the field of view and comes back is sometimes counted as a new object.

**Meaning.** Detecting changes in the environment works, and a camera extends it to objects below the laser plane. Depth data needs filtering that takes the robot's own motion into account.

![Detections before and after filtering](images/n1_vs_n4_detections_map.png)
*Figure 9: detected new objects. Left: without filtering, 61 reports, mostly false. Right: with filtering, 21 reports, all near real objects or on the person's path (green line).*

---

## 6. Observation 5: an obstacle the laser cannot see breaks localization

**Concept.** AMCL relies on two things:
- **Odometry**, to predict the motion.
- **Scan matching against the map**, to correct that prediction.

**Result.** With obstacle avoidance based on the laser only, the robot drove into the 10 cm box, which the laser cannot see, and got stuck. Its wheels kept turning, so the odometry reported motion that did not happen. The particle filter followed the odometry, and the position estimate drifted **4.5 m** from the true position. In a repeated run, it drifted from 1.5 m to **3 m within 36 seconds**. At that point the laser scan no longer matched the map (Figure 11).

**Meaning.** This is the failure described in the research question, observed directly. A change in the environment affected localization **indirectly**, through wheel slip, not only through a changed laser scan. Once the estimate is wrong, the laser no longer matches the map, so the error can build on itself.

![Robot stuck on the low box](images/n3_repro_gazebo_robot_stuck_on_low_box.png)
*Figure 10: the robot stuck against the 10 cm box (top left), which is below the laser plane.*

![Localization lost](images/n3_repro_rviz_amcl_drifted.png)
*Figure 11: the robot's view at the same moment. The laser points (red) no longer line up with the walls of the map, because the position estimate is about 3 m wrong.*

---

## 7. Observation 6: seeing the obstacle keeps localization stable

**Concept.** The same scene was repeated, with the camera's 3D obstacles added to the robot's obstacle avoidance.

**Result.** The robot saw the low box and drove around it. After every trip, its position estimate was within **0.1 m** of the true position, compared with 4.5 m without the camera.

| | Laser-only obstacle avoidance | With camera |
|---|---|---|
| Position error after each trip | about 4.5 m | 0.03–0.10 m |

Two of the three trips found no path. This was most likely a correct decision: the aisle was too narrow with the added chair once the chair bases were visible.

**Meaning.** Preventing the robot from running into unseen obstacles protects localization. **Better perception of the changed environment improves localization robustness, even though the camera is not used for localization itself.**

![Localization error with and without camera](images/n3_vs_n4_localization_error.png)
*Figure 12: position error after each trip: laser-only obstacle avoidance (orange) vs. with the camera (blue).*

---

## 8. Observation 7: timing matters as much as the method

**Concept.** Nav2, SLAM and the sensors exchange the robot's position continuously. If that information arrives late, navigation acts on an outdated position.

**Result.**
- In the simulation (which runs at about 0.6 × real time), the position from SLAM was normally 2–4 seconds old. With the camera's 3D data in the obstacle avoidance, the position updates sometimes **stopped completely** and became tens of seconds old (Figure 13), and the robot could not drive. The exact cause is still open. As a workaround, the laser was used alone for obstacle avoidance during mapping.
- The camera processing at first used more than four processor cores. After optimisation it used 0.7 of one core (Figure 14).
- **Nav2 sometimes reported a goal as reached while the robot had not moved**, when its position data was too old. From then on, every result was checked against the robot's true position.

**Meaning.** Localization robustness also depends on **computing load and timing**. A method that is correct in principle can fail if its data arrives late. "Goal reached" messages are not reliable evidence and must be checked independently.

![Position update delay](images/f06_slam_transform_lag.png)
*Figure 13: age of the position information used by navigation. With the camera (M4, M6) it sometimes stopped updating. Without the camera (C1) it stayed at about 3 seconds.*

![Processor use](images/f04_cpu_before_after.png)
*Figure 14: processor use of the camera processing before and after optimisation.*

---

## 9. Observation 8: the simulation must match the real robot

**Concept.** To transfer results from simulation to the real robot, the simulated robot was changed to the lab's actual hardware:
- the ROSbot XL with mecanum wheels;
- the RPLIDAR A2M12 laser (1,600 measurements per turn, 12 m range, instead of 3,000 and 30 m);
- the real robot's navigation and mapping settings.

The only differences that remain are those the slower simulation needs.

**Result.**
- The simulated ROSbot XL navigated correctly: after a 1 m trip, its own estimate was within **2 cm** of its true position.
- Comparing with the real robot showed two gaps. First, the real colour camera sees **55.6°** at the resolution used, not the 69° of the data sheet. Second, the exact positions of the laser and camera on the real robot are not documented. A photo shows the laser near a corner and the camera on a mast (Figure 16).

**Meaning.** Sensor mounting matters for localization:
- A laser that is rotated by only 2° compared with the robot's model places points 17 cm wrong at 5 m.
- A camera tilt error of 2° makes the floor 2 m ahead appear 7 cm high.

These errors would reduce localization quality for reasons unrelated to the changed environment, so they must be measured before the real-robot experiments.

![Simulated ROSbot XL](images/xl_sim_rosbot_xl.png)
*Figure 15: the simulated ROSbot XL with the RPLIDAR A2M12.*

![Real ROSbot XL](images/real_rosbot_xl_photo.png)
*Figure 16: the real ROSbot XL. The laser sits near a corner of the top plate, and the camera is on a mast.*

---

## 10. Observation 9: the results repeat in a second room, and so does the failure

**Concept.** I built a second test room, a 12 × 9 m robotics lab with lab benches and a central island on thin legs, lab stools, a fenced robot-arm cell, open shelving racks and a mobile cart, and ran the complete test there automatically. That test covers map building, map scoring, the changed room, and a tour of goals checked against the true position. The robot was the model of the real lab robot (ROSbot XL with RPLIDAR A2M12).

**Result.**
- **Map:** the laser alone held only **37%** of the furniture outlines (stools 0%). Laser + camera held **81%** (stools 93%), with 99.9% of walls within 10 cm. This is the same pattern as in the office (26% → 73%).
- **Navigation:** the robot got stuck near the lab stools, whose bases are only 3 cm high, and its position estimate drifted **3–4 m** from the true position. None of the tour goals were reached. Navigation's position data also froze again.

**Meaning.** The mapping benefit of the camera is not specific to one room. But the robot still cannot tell that it is lost. Three general causes explain all serious failures so far: late position data when the computer is overloaded; obstacles too low for every sensor; and no self-check for being lost. The next steps target these directly: visual odometry from the camera fused with the wheels and IMU, wheel-slip detection, and a "health monitor" that stops the robot and relocalizes it.

![Lab map, laser + camera](images/lab_map_combined_vs_truth.png)
*Figure 17: the lab map from laser + camera compared with the real room (purple = correct, blue = missing).*

---

## 11. Summary

| # | Observation | Key number |
|---|---|---|
| 1 | Laser SLAM and AMCL are accurate when the room matches the map | 99.4% of walls within 10 cm; 8/8 trips |
| 2 | A 2D laser misses most furniture | 26% of furniture outlines in the map |
| 3 | A depth camera 3D map fills most of the gap | 26% → 73%, still 99.9% correct |
| 4 | Changes can be detected; camera data needs filtering | 61 → 21 reports, all real |
| 5 | An obstacle the laser cannot see breaks localization through wheel slip | 4.5 m position error |
| 6 | Seeing that obstacle keeps localization stable | 0.1 m position error |
| 7 | Timing and computing load affect robustness; "goal reached" must be verified | position data up to tens of seconds old |
| 8 | Simulation and sensor mounting must match the real robot | 2° rotation → 17 cm error at 5 m |
| 9 | The camera benefit repeats in a second room, but the robot still cannot tell when it is lost | lab: 37% → 81% furniture; 3–4 m lost |

**Relation to the research question.** So far, the strongest effect on localization in a changed environment did not come from the scan matching itself. It came from **changes the laser could not perceive**, which led to collisions, wheel slip and wrong odometry. Adding 3D perception with a depth camera reduced the position error from 4.5 m to 0.1 m in that scenario.

**Next steps:**
- Repeat the key tests with the ROSbot XL model and on the real robot.
- Study how much the laser scan may differ from the map before AMCL fails, for example by moving more furniture.
- Compare robustness methods for that case: rejecting laser points that do not match the map, combining odometry with other sensors (EKF), and recovering from a lost position.

**Limitations.** All results are from simulation. The simulated camera has simpler noise than a real one, and the simulation runs slower than real time. The camera results come from one office and one mapping run.
