---
title: "Improving ROS 2/Nav2 Localization Robustness in Dynamic and Changing Indoor Environments"
subtitle: "Bachelor thesis (draft, state of 2 December 2026)"
author: "[Your name]"
date: "[University, degree programme, supervisor]"
---

# Abstract

A mobile robot that drives through a building usually works with a map that it made earlier. When the building changes (chairs are moved, a box is put in a corridor, people walk past), what the robot measures no longer matches its map. This thesis studies how well a standard ROS 2 navigation system copes with such changes, and how it can be made more robust.

The robot is a Husarion ROSbot XL with a 2D laser scanner (RPLIDAR A2M12) and a depth camera (Intel RealSense D435). It uses the ROS 2 navigation framework Nav2, the mapping tool slam_toolbox (graph-based SLAM) and the localization method AMCL (a particle filter). All experiments so far were done in the simulator Gazebo, in three indoor rooms. Two of them, an office and a robotics lab, were designed for this work. The simulated robot was set up to match the real lab robot. The software for the real robot is prepared, but has not yet been tested on it.

The main findings so far are:

1. In an unchanged room, laser mapping and localization are very accurate (up to 98% of walls within 10 cm of their true position, position errors of 5–20 cm).
2. A 2D laser sees only one horizontal plane. In the office it captured only **26%** of the furniture outlines, and in the lab **37%**. A 3D map built from the depth camera raised this to **73%** and **81%**.
3. New objects that are not in the map are found reliably: 6 of 6 test objects in three repeated runs, including a 10 cm box that the laser cannot see. A walking person is recognised as moving.
4. The most serious localization failure did not come from the changed laser scan itself. It came from an **obstacle the laser could not see**: the robot got stuck on it, the wheels kept turning, and the position estimate drifted by up to **4.5 m**. When the camera's 3D obstacles were added to obstacle avoidance, the error stayed at about **0.1 m**.
5. Timing and computing load matter as much as the method. When position data arrived late, navigation failed. The estimated load on the robot's own computer is close to, or above, what it can provide.

As a first step towards a comparison of localization methods, an extended Kalman filter (EKF) with scan matching was implemented as an alternative to the particle filter. The thesis ends with a plan for comparing several localization and mapping methods, in simulation and on the real robot.

---

# 1. Introduction

## 1.1 Motivation

Service robots, delivery robots and lab robots drive in buildings where people work. Such buildings never stay the same. Chairs move every hour, boxes appear, doors open and close, and people walk through. Most robots, however, navigate with a map that was recorded once, at one moment.

To navigate, a robot must know where it is on its map. This is called **localization**. The usual method compares what the robot's laser scanner measures with the map. If the room has changed, the measurement and the map disagree, and the robot may become unsure of its position or, worse, believe a wrong position. A robot that believes a wrong position drives into walls, cannot reach its goals, or gets stuck.

## 1.2 Research question

> How can the localization and SLAM performance of a ROS 2/Nav2 mobile robot be improved when the current LiDAR observations differ significantly from the reference map due to dynamic or changed environments?

To answer it, the work is split into smaller questions:

- **Q1.** How accurate are the standard ROS 2 tools (slam_toolbox, AMCL, Nav2) in an unchanged room?
- **Q2.** What does a 2D laser actually see of an indoor room, and what does it miss?
- **Q3.** Can the robot notice that the room has changed (new objects, moving people)?
- **Q4.** When and why does localization fail in a changed room, and what helps?
- **Q5.** What computing power does the system need, and is the real robot's computer enough?
- **Q6.** How do different localization and mapping methods compare? (Started in this draft; the main part is future work.)

## 1.3 What this work contributes

- **Three test rooms** in simulation, two of them designed for this work, with furniture that is hard for a 2D laser (thin legs, chair bases, low boxes).
- A **simulated robot that matches the real lab robot**: the same model, laser, camera and Nav2 settings.
- A **3D furniture map** from the depth camera, merged with the laser map.
- A **detector for new and moving objects**, which compares measurements with the map.
- **Automatic test procedures** that measure map quality and localization error against the true position in the simulator, and a procedure with tape marks for the real robot.
- An **EKF localizer** as an alternative to the particle filter, for later comparison.
- A list of **31 problems** met during the work, with their causes and fixes. Several of them, such as late position data and wheel slip, are themselves results.

## 1.4 Structure

Chapter 2 explains the mathematics behind every method used. Chapter 3 describes the robot, the rooms and the software. Chapter 4 presents the experiments and their results. Chapter 5 discusses what the results mean for the research question and what their limits are. Chapter 6 concludes and describes the planned comparison of methods.

---

# 2. Background: the methods and their mathematics

This chapter explains each method in plain words first, and then gives the mathematics. The notation mostly follows the textbook *Probabilistic Robotics* [1].

## 2.1 Poses, coordinate frames and transforms

A robot that drives on a flat floor has a **pose** made of its position and its heading:

$$x = \begin{pmatrix} x \\ y \\ \theta \end{pmatrix}, \qquad x, y \in \mathbb{R}, \quad -\pi \le \theta < \pi.$$

Mathematically the set of poses is the group $SE(2)$ of rigid motions in the plane. Two poses can be **composed**. If pose $b$ is given relative to pose $a$, then the pose of $b$ in the frame where $a$ is given is

$$a \oplus b = \begin{pmatrix} a_x + \cos a_\theta \, b_x - \sin a_\theta \, b_y \\ a_y + \sin a_\theta \, b_x + \cos a_\theta \, b_y \\ a_\theta + b_\theta \end{pmatrix},$$

and the **inverse** of $a$ is

$$\ominus a = \begin{pmatrix} -\cos a_\theta \, a_x - \sin a_\theta \, a_y \\ \sin a_\theta \, a_x - \cos a_\theta \, a_y \\ -a_\theta \end{pmatrix},$$

so that $a \oplus (\ominus a) = 0$. Angles are always wrapped back into the range $-\pi \le \theta < \pi$.

ROS uses three important frames:

- `map`: fixed to the room. The map is drawn in this frame.
- `odom`: where the robot thinks it is from its wheels alone. It drifts slowly over time.
- `base_link`: fixed to the robot's centre.

The wheel odometry provides $T_{\text{odom}\to\text{base}}$. It is smooth, but its error grows without limit. A localization method (AMCL, or our EKF) estimates the robot's pose in the map, $T_{\text{map}\to\text{base}}$. It does not publish that pose directly, but publishes the **correction** between the two frames:

$$T_{\text{map}\to\text{odom}} = T_{\text{map}\to\text{base}} \oplus \ominus T_{\text{odom}\to\text{base}}.$$

This way the robot's pose in the map is $T_{\text{map}\to\text{odom}} \oplus T_{\text{odom}\to\text{base}}$. It moves smoothly with the wheels, and jumps only a little when the localization corrects it.

## 2.2 State estimation: the Bayes filter

The robot never knows its pose exactly. It keeps a **belief**, a probability distribution over all possible poses, given everything it has measured so far:

$$\mathrm{bel}(x_t) = p(x_t \mid z_{1:t}, u_{1:t}),$$

where $u_t$ is the motion measured by the wheels between time $t-1$ and $t$, and $z_t$ is the laser scan at time $t$.

Assume the **Markov property**: given the current pose, the past does not matter for the future. Then the belief can be updated recursively in two steps [1].

**Prediction** (the robot moved):

$$\overline{\mathrm{bel}}(x_t) = \int p(x_t \mid x_{t-1}, u_t)\, \mathrm{bel}(x_{t-1})\, \mathrm{d}x_{t-1}.$$

**Correction** (the robot measured):

$$\mathrm{bel}(x_t) = \eta\; p(z_t \mid x_t)\; \overline{\mathrm{bel}}(x_t),$$

where $\eta$ is a normalising constant. The correction step is Bayes' rule, with the predicted belief as the prior and $p(z_t \mid x_t)$ as the likelihood.

Two models are needed:

- the **motion model** $p(x_t \mid x_{t-1}, u_t)$: how the pose changes when the wheels report a motion;
- the **measurement model** $p(z_t \mid x_t, m)$: how likely a laser scan is if the robot stands at $x_t$ in map $m$.

The integral cannot be computed exactly for realistic models. The **Kalman filter family** assumes the belief is a Gaussian (one peak). The **particle filter** represents it with samples (any shape). These are the two families compared in this work.

## 2.3 The motion model from odometry

Between two time steps the odometry reports a motion. Written in the robot's own frame, it is

$$\Delta = \ominus\, T^{\text{odom}}_{t-1} \oplus T^{\text{odom}}_{t} = \begin{pmatrix} \Delta x \\ \Delta y \\ \Delta\theta \end{pmatrix}.$$

Without errors the new pose would be $x_t = x_{t-1} \oplus \Delta$. Real wheels slip, so noise is added. The noise grows with the distance driven and the angle turned.

**In AMCL** ("differential" model [1], [2]) the motion is split into a first rotation $\delta_{r1} = \operatorname{atan2}(\Delta y, \Delta x)$, a translation $\delta_t = \sqrt{\Delta x^2 + \Delta y^2}$ and a second rotation $\delta_{r2} = \Delta\theta - \delta_{r1}$. Each particle draws its own noisy version:

$$\hat\delta_{r1} = \delta_{r1} - \varepsilon\left(\alpha_1 \delta_{r1}^2 + \alpha_2 \delta_t^2\right), \quad
\hat\delta_t = \delta_t - \varepsilon\left(\alpha_3 \delta_t^2 + \alpha_4 (\delta_{r1}^2 + \delta_{r2}^2)\right), \quad
\hat\delta_{r2} = \delta_{r2} - \varepsilon\left(\alpha_1 \delta_{r2}^2 + \alpha_2 \delta_t^2\right),$$

where $\varepsilon(b)$ is a sample from a zero-mean normal distribution with variance $b$. In this work $\alpha_1 = \dots = \alpha_4 = 0.2$.

Note that the ROSbot XL has **mecanum wheels** and can drive sideways. The differential model assumes it cannot. Nav2 also offers an omnidirectional model. Comparing the two is part of the planned work.

## 2.4 The laser measurement model: likelihood field

A laser scan $z = \{z^1, \dots, z^K\}$ consists of $K$ distance readings at known angles. If the robot is at pose $x$, the end point of beam $k$ lies at the map position

$$p^k(x) = x \oplus \left(r^k \cos\varphi^k,\; r^k \sin\varphi^k\right),$$

where $r^k$ is the measured distance and $\varphi^k$ the beam angle (in the robot frame, after the laser's mounting offset).

The **likelihood field model** [1] asks: how far is this end point from the nearest obstacle in the map? Let $d^k(x)$ be that distance. It is precomputed for every map cell with a distance transform. The beam likelihood is a mixture of a Gaussian "hit" and a uniform "random" part:

$$p(z^k \mid x, m) = z_{\text{hit}} \cdot \frac{1}{\sqrt{2\pi}\,\sigma_{\text{hit}}} \exp\left(-\frac{\left(d^k(x)\right)^2}{2\sigma_{\text{hit}}^2}\right) + \frac{z_{\text{rand}}}{z_{\max}}.$$

The settings used here are $\sigma_{\text{hit}} = 0.2$ m, $z_{\text{hit}} = z_{\text{rand}} = 0.5$, and 60 of the beams are used.

In theory the beams are independent and the scan likelihood is the product $\prod_k p(z^k \mid x, m)$. In practice neighbouring beams are strongly correlated, and the product becomes far too confident. Nav2's AMCL therefore uses the heuristic $p(z \mid x, m) \propto 1 + \sum_k p_k^3$, with $p_k = p(z^k \mid x, m)$, [2], which grows with the number of beams that fit well, but much more gently.

This model is the key to the research question. **A moved chair changes only the few beams that hit it.** All other beams still fit the map. A changed room therefore lowers the weight of the true pose a little, but does not by itself destroy localization. This matches what was observed (Section 4.5).

## 2.5 The particle filter: Monte Carlo Localization (AMCL)

**Idea.** Instead of a formula for the belief, keep many guesses ("particles") of the pose. Where the guesses are dense, the robot probably is.

**Mathematics.** The belief is approximated by a weighted sample set

$$\mathrm{bel}(x_t) \approx \sum_{i=1}^{N} w_t^{[i]}\, \delta\left(x - x_t^{[i]}\right), \qquad \sum_i w_t^{[i]} = 1.$$

One filter step works by **importance sampling**:

1. **Sample from the proposal.** For each particle, draw $x_t^{[i]} \sim p(x_t \mid x_{t-1}^{[i]}, u_t)$ from the motion model (Section 2.3). The particles are now distributed like $\overline{\mathrm{bel}}(x_t)$.
2. **Weight.** The target is $\mathrm{bel}(x_t) = \eta\, p(z_t \mid x_t)\, \overline{\mathrm{bel}}(x_t)$. The importance weight is target divided by proposal:
   $$w_t^{[i]} \propto \frac{\eta\, p(z_t \mid x_t^{[i]})\, \overline{\mathrm{bel}}(x_t^{[i]})}{\overline{\mathrm{bel}}(x_t^{[i]})} = p(z_t \mid x_t^{[i]}, m).$$
3. **Resample.** Draw $N$ new particles with replacement, with probability proportional to their weights. Good guesses are copied, bad ones disappear. Here this happens at every update (`resample_interval: 1`).

The filter only updates after the robot has moved 0.2 m or turned 0.3 rad. This avoids resampling many times from the same, unchanged information, which would make the particle set collapse.

**Adaptive number of particles (KLD sampling)** [3]. AMCL chooses the number of particles $n$ so that, with probability $1-\delta$, the Kullback–Leibler divergence between the sample-based approximation and the true belief stays below $\varepsilon$. If the particles currently occupy $k$ bins of a histogram over the pose space, then, using the Wilson–Hilferty approximation of the $\chi^2$ quantile,

$$n = \frac{k-1}{2\varepsilon}\left\{1 - \frac{2}{9(k-1)} + \sqrt{\frac{2}{9(k-1)}}\; z_{1-\delta}\right\}^3,$$

where $z_{1-\delta}$ is the upper standard normal quantile. When the robot is unsure, the particles spread over many bins and $n$ grows. When it is sure, $n$ shrinks. Here $\varepsilon = 0.05$, $1-\delta = 0.99$, and $n$ is limited to 200–500.

**Recovery from failure.** AMCL tracks a short-term and a long-term average of the particle weights, $w_{\text{fast}}$ and $w_{\text{slow}}$. If the current scan fits much worse than usual ($w_{\text{fast}} \ll w_{\text{slow}}$), it replaces a fraction $\max(0,\, 1 - w_{\text{fast}}/w_{\text{slow}})$ of the particles with random poses. That lets it find the robot again after it was "kidnapped" or lost. **In the configuration used here this is switched off** ($\alpha_{\text{slow}} = \alpha_{\text{fast}} = 0$), which matters for the failures in Section 4.5.

**Output.** AMCL groups the particles into clusters, takes the cluster with the largest total weight, and publishes its weighted mean and covariance as the pose estimate.

**Strengths and weaknesses.** A particle filter can represent several possible positions at once (for example, two identical corridors), and it needs no linearisation. Its cost is proportional to $N$ times the number of beams.

## 2.6 The Kalman filter and the extended Kalman filter (EKF)

**Idea.** Keep only **one** best guess (the mean) plus a measure of how unsure it is (the covariance, an uncertainty ellipse). Every motion makes the ellipse bigger, and every good measurement makes it smaller.

**The linear Kalman filter** [4]. Suppose the motion and the measurement are linear with Gaussian noise:

$$x_t = A x_{t-1} + B u_t + w_t, \quad w_t \sim \mathcal{N}(0, Q); \qquad z_t = H x_t + v_t, \quad v_t \sim \mathcal{N}(0, R).$$

If the belief is Gaussian, $\mathcal{N}(\mu, \Sigma)$, then it stays exactly Gaussian, and the Bayes filter becomes:

- Prediction: $\bar\mu_t = A\mu_{t-1} + B u_t$, $\quad \bar\Sigma_t = A \Sigma_{t-1} A^\top + Q$.
- Correction:
$$K_t = \bar\Sigma_t H^\top \left(H \bar\Sigma_t H^\top + R\right)^{-1}, \quad \mu_t = \bar\mu_t + K_t\,(z_t - H\bar\mu_t), \quad \Sigma_t = (I - K_t H)\, \bar\Sigma_t.$$

The gain $K_t$ weighs the prediction against the measurement. If the measurement noise $R$ is small compared with the prediction's uncertainty, $K_t \approx I$ and the filter trusts the measurement. If $R$ is large, $K_t \approx 0$ and it trusts the prediction. For linear Gaussian systems this is the exact posterior, and also the minimum-variance linear estimator.

**The extended Kalman filter (EKF).** The robot's motion is not linear, because the heading $\theta$ enters through $\cos$ and $\sin$. The EKF linearises the motion function $g$ around the current estimate with its Jacobian:

$$x_t = g(x_{t-1}, \Delta) + w_t, \qquad F_t = \left.\frac{\partial g}{\partial x}\right|_{\mu_{t-1}}.$$

For the odometry motion $g(x, \Delta) = x \oplus \Delta$ this gives

$$F_t = \begin{pmatrix} 1 & 0 & -\sin\theta\,\Delta x - \cos\theta\,\Delta y \\ 0 & 1 & \phantom{-}\cos\theta\,\Delta x - \sin\theta\,\Delta y \\ 0 & 0 & 1 \end{pmatrix}.$$

The prediction is then $\bar\mu_t = \mu_{t-1} \oplus \Delta$ and $\bar\Sigma_t = F_t \Sigma_{t-1} F_t^\top + Q_t$.

**Our EKF localizer** (`scripts/ekf_localizer.py`, written for this work). ROS 2 has no ready-made EKF that localizes on a map, so one was built with these choices:

- **Motion noise.** The noise is defined in the robot frame and rotated into the map frame with $G = \mathrm{Rot}(\theta)$:
  $$Q_t = G \,\mathrm{diag}(\sigma_t^2, \sigma_t^2, \sigma_r^2)\, G^\top, \quad \sigma_t = 0.10\,\lVert(\Delta x, \Delta y)\rVert + 0.002, \quad \sigma_r = 0.10\,\left|\Delta\theta\right| + 0.05\,\lVert(\Delta x, \Delta y)\rVert + 0.002.$$
- **Measurement by scan matching.** A laser scan is not directly a pose, so it is turned into one. Around the predicted pose, the program searches for the pose at which the scan fits the map best. The fit of a candidate pose $x$ is
  $$s(x) = \frac{1}{K}\sum_{k=1}^{K} \exp\left(-\frac{\left(d^k(x)\right)^2}{2\sigma^2}\right), \qquad \sigma = 0.05 \text{ m},$$
  with $K = 120$ beams and $d^k$ from the likelihood field above. The search is a grid search in two stages: coarse (5 cm, 1.4°) inside a window of $\pm 3$ standard deviations of the current covariance, then fine (1.25 cm, 0.34°) around the best coarse pose. The best pose is the measurement: $z_t = \arg\max_x s(x)$. Because the measurement is a pose, $h(x) = x$ and $H = I$.
- **Measurement noise.** It depends on how well the scan fits. If a fraction $f$ of the beam end points lie within 10 cm of a wall, then $r = 0.02/f$ m and $R = \mathrm{diag}(r^2, r^2, 0.36\, r^2)$. A good fit gives a small $R$, so the filter trusts it more.
- **Rejecting bad measurements.** If $f < 0.45$, the match is not used: too few beams fit, for example because furniture was moved or a person blocks the view. Also, if the innovation $v = z_t - \bar\mu_t$ is statistically too far from the prediction, it is rejected. The test uses the Mahalanobis distance:
  $$v^\top S^{-1} v > \chi^2_{3,\,0.999} = 16.27, \qquad S = \bar\Sigma_t + R.$$
  This gate is the EKF's way to ignore measurements that a changed room has spoiled.

**Particle filter vs. EKF.**

| | Particle filter (AMCL) | EKF with scan matching |
|---|---|---|
| Belief | any shape (many particles) | one Gaussian (mean + covariance) |
| Can keep several hypotheses | yes | no |
| Needs a good start pose | no (with recovery on) | yes |
| Can recover once wrong | only with recovery on | no: the window is centred on the wrong guess |
| Cost per update | $N \times$ beams, 200–500 particles | size of search grid $\times$ beams |
| Effect of a changed room | lower weights; recovery can help | match rejected by the gate; pure odometry until a good match |

**The EKF in robot_localization** [5]. A second, different EKF already runs on the robot. It does not use the map. It combines the wheel odometry (velocities $v_x$, $v_y$, $\omega$) with the IMU's heading and turn rate into a smoother odometry, at 20 Hz, in 2D mode. Its motion model is an omnidirectional constant-velocity model. This is the `odom` frame that both AMCL and our EKF build on.

**Unscented Kalman filter (UKF)** [6] (planned for comparison). Instead of a Jacobian, the UKF passes $2n+1$ carefully chosen "sigma points" through the non-linear function and recomputes mean and covariance from them. For $n=3$ these are $\mu$ and $\mu \pm \left(\sqrt{(n+\lambda)\Sigma}\right)_i$. It captures the non-linearity to second order, at about the same cost as the EKF.

## 2.7 Occupancy grid mapping and log-odds

**Idea.** Divide the floor into small squares (here 5 cm). For each square, keep the probability that something is there. Every measurement adds a little evidence.

**Mathematics** [7]. For one cell $m_i$, the binary Bayes filter gives

$$p(m_i \mid z_{1:t}) = \frac{p(z_t \mid m_i)\, p(m_i \mid z_{1:t-1})}{p(z_t \mid z_{1:t-1})}.$$

Dividing this by the same expression for $\neg m_i$ cancels the unknown denominator. Write the result with the **log-odds** $l = \log\frac{p}{1-p}$, and use Bayes' rule once more to replace $p(z_t \mid m_i)$ by the "inverse sensor model" $p(m_i \mid z_t)$. Then

$$l_t(m_i) = l_{t-1}(m_i) + \log\frac{p(m_i \mid z_t)}{1 - p(m_i \mid z_t)} - l_0,$$

where $l_0$ is the prior log-odds. With a prior of $p = 0.5$, $l_0 = 0$. **So the update is simply an addition.** For a cell where a beam ends, a positive amount is added ("hit"). For a cell that a beam passes through, a negative amount is added ("miss", the space is free). The probability is recovered as $p = 1 - 1/(1 + e^{l})$.

**Clamping.** If $l$ were allowed to grow forever, a cell seen as occupied a thousand times could never become free again, even after the chair is moved away. Limiting $l$ to $[l_{\min}, l_{\max}]$ keeps the map able to change [8]. This is important for changing rooms.

## 2.8 Graph-based SLAM (slam_toolbox)

**Idea.** While building a map, the robot does not know its pose, and while finding its pose it has no map yet. SLAM (Simultaneous Localization And Mapping) solves both together. Graph-based SLAM remembers the poses where scans were taken, plus "rubber bands" (constraints) between them. Then it pulls everything into the most consistent shape. When the robot returns to a known place, a new rubber band to the old pose straightens out the drift of the whole map (**loop closure**).

**The graph.** Nodes are poses $x_1, \dots, x_n$ (a scan is stored whenever the robot has moved 0.4 m or turned 0.5 rad). An edge between $x_i$ and $x_j$ is a measured relative pose $z_{ij}$, from odometry or scan matching, with an information matrix $\Omega_{ij}$ (the inverse of its covariance). The error of an edge is the difference between the measured and the predicted relative pose:

$$e_{ij}(x_i, x_j) = \ominus z_{ij} \oplus \left(\ominus x_i \oplus x_j\right).$$

SLAM then solves the non-linear least-squares problem

$$\hat{x} = \arg\min_{x} \sum_{i,j} e_{ij}^\top\, \Omega_{ij}\, e_{ij}.$$

This is the maximum-likelihood estimate if the edge errors are Gaussian. It is solved iteratively, by linearising each $e_{ij}$ around the current guess with Jacobians $J_{ij}$ and solving the **Levenberg–Marquardt** step

$$\left(H + \lambda I\right)\Delta x = -b, \qquad H = \sum J_{ij}^\top \Omega_{ij} J_{ij}, \quad b = \sum J_{ij}^\top \Omega_{ij} e_{ij}.$$

$H$ is very sparse, because each edge touches only two poses. It is factorised with a sparse Cholesky decomposition. slam_toolbox [9] uses the Ceres solver for this (`SPARSE_NORMAL_CHOLESKY`, `LEVENBERG_MARQUARDT` in our settings), based on Karto's sparse pose adjustment [10].

**Scan matching (where the edges come from).** slam_toolbox uses correlative scan matching [11]. For a new scan, it searches a window around the odometry guess (here $\pm 0.25$ m at 1 cm steps, and a coarse $\pm 20°$ at 2° steps), scores each candidate pose by how many beam end points land on a "smeared" (blurred) version of recent scans, and takes the best. The shape of the score around the peak also gives the covariance of the match. A loop closure is accepted only if the score is high (0.45 in the fine search here), and a chain of at least 10 scans supports it.

**Why maps sometimes come out bent (Section 4.2).** If a loop closure is missed, or the scan matcher locks onto a wrong match while the robot turns, the error enters the graph and is never corrected. Then part of the map is rotated against the rest.

## 2.9 The 3D furniture map from the depth camera

**Idea.** The depth camera measures the distance for every pixel. Each pixel becomes a 3D point. Points are collected in small cubes (voxels) with the same log-odds method as above, and finally flattened onto the floor plan.

**Back-projection (pinhole model).** A pixel $(u, v)$ with depth $Z$ corresponds to the point

$$X = \frac{(u - c_x)\, Z}{f_x}, \qquad Y = \frac{(v - c_y)\, Z}{f_y}, \qquad Z = Z$$

in the camera frame, where $f_x, f_y$ are the focal lengths in pixels and $(c_x, c_y)$ the image centre. For an image of width $W$ with horizontal field of view $\alpha$, $f_x = \frac{W/2}{\tan(\alpha/2)}$. For the real colour camera, $W = 640$ and $f_x = 606.4$ give $\alpha = 2\arctan(320/606.4) = 55.6°$. That is less than the 69° in the data sheet, which refers to a wider image format.

**Into the room.** Each point is transformed with homogeneous $4\times 4$ matrices:

$$p_{\text{map}} = T_{\text{map}\to\text{base}}\; T_{\text{base}\to\text{cam}}\; p_{\text{cam}}.$$

$T_{\text{base}\to\text{cam}}$ is the camera mounting (position and tilt), and $T_{\text{map}\to\text{base}}$ comes from SLAM.

**Why mounting errors matter.** A tilt error of $\delta$ makes the floor at distance $D$ appear at height $D\tan\delta$. With $\delta = 2°$ and $D = 2$ m that is 7 cm, enough to look like an obstacle. For the laser, a yaw error of $\delta$ shifts a wall at distance $D$ sideways by about $D\delta$: with 2° at 5 m, that is 17 cm.

**Voxel map.** The space is divided into 5 cm cubes between 3 cm and 1 m above the floor (everything the robot can hit). For each point, the voxel where it lands gets $+0.85$ (hit, $p \approx 0.70$). Every voxel on the line from the camera to the point gets $-0.4$ (miss, $p \approx 0.40$); this is **ray casting**. Values are clamped to $[-2.0, 3.5]$. A voxel counts as occupied when $l > 1.2$ ($p > 0.77$, at least two net hits). Working in 3D means that looking *under* a table clears the floor below it, but keeps the table top.

**Projection and merging.** A floor cell is an obstacle if any voxel in its column is occupied. The furniture map is combined with the laser map cell by cell: a cell is occupied if it is occupied in either map.

**Filtering for the detector.** The camera sees the floor ahead. When the robot brakes, it tips very slightly, and the floor 2–3 m ahead appears a few centimetres high (see the tilt formula above). Therefore only camera points at least 6 cm high and at most 2 m away are used for detecting new objects, and a cell must appear in at least 2 of the last 3 camera frames.

## 2.10 Detecting new and moving objects

The detector (`scripts/new_object_detector.py`, written for this work) compares the current measurements with the saved map.

1. **New points.** Laser end points, plus filtered camera points, are placed in the map with the current pose estimate. A point is "new" if it is more than $d_{\text{new}} = 0.40$ m from any obstacle in the map (precomputed with a distance transform).
2. **Clustering.** New points closer than 0.45 m to each other are joined into one object. Technically, this is the set of connected components of the graph whose edges join point pairs closer than 0.45 m, found with a k-d tree. A cluster needs at least 3 points.
3. **Tracking.** Each cluster is matched to the nearest existing track within 0.6 m. If there is none, a new track starts. A track is reported after 8 detections.
4. **Static or moving.** After watching a track for 2 s, it is labelled **moving** if both its average speed is above 0.2 m/s and its net displacement is above 0.6 m. Otherwise it is **static**. Requiring both keeps a noisy but still object from being called moving.

The threshold $d_{\text{new}} = 0.40$ m is a compromise. It must be larger than the localization error (otherwise known walls look new), but small enough to catch objects placed close to furniture.

## 2.11 Navigation: costmaps, path planning and the MPPI controller

**Costmaps.** Nav2 keeps two grids: a global one over the whole map for planning, and a local one around the robot for driving. Laser and camera obstacles are marked in them, and freed by ray casting. Around each obstacle the cost decreases with the distance $d$ (inflation):

$$c(d) = 252 \cdot \exp\left(-\kappa\,(d - r_{\text{ins}})\right) \quad \text{for } r_{\text{ins}} < d \le r_{\text{infl}},$$

with $\kappa = 3.0$ and $r_{\text{infl}} = 0.55$ m. Here $r_{\text{ins}}$ is the radius of the robot's inscribed circle. Inside it, the robot would certainly collide (cost 253 and above).

**Global planner.** The Smac 2D planner runs **A\*** on the 8-connected grid. It expands cells in order of $f(n) = g(n) + h(n)$, where $g$ is the path cost so far (length plus costmap cost) and $h$ the straight-line distance to the goal. Because $h$ never overestimates the remaining cost, A\* finds the cheapest path.

**Local controller: MPPI** (Model Predictive Path Integral) [12]. MPPI does not compute one path but tries many:

1. Take the current plan of velocity commands $U = (u_0, \dots, u_{T-1})$ ($T = 30$ steps of $0.2$ s, i.e. 6 s ahead).
2. Draw $K = 500$ noisy versions $U + \mathcal{E}_k$, with $\mathcal{E}_k \sim \mathcal{N}(0, \Sigma)$.
3. Simulate the robot for each, and compute its cost $S_k$ from several "critics": collision cost, distance to the path, heading to the goal, and so on.
4. Average the noise, weighted by how good each rollout was:
   $$w_k = \frac{\exp\left(-\frac{1}{\lambda}(S_k - S_{\min})\right)}{\sum_j \exp\left(-\frac{1}{\lambda}(S_j - S_{\min})\right)}, \qquad U \leftarrow U + \sum_k w_k\, \mathcal{E}_k,$$
   with temperature $\lambda = 0.3$. Subtracting $S_{\min}$ only avoids numerical overflow.
5. Send $u_0$ to the robot, shift the plan by one step, and repeat (here 5 times per second).

This weighting follows from information-theoretic optimal control: the optimal control distribution is the noise distribution re-weighted by $\exp(-S/\lambda)$ [12]. MPPI is powerful but expensive: 500 × 30 simulated steps, 5 times per second.

## 2.12 Frontier exploration

To build maps without a human driving, the robot explores by itself [13]. A **frontier** is a free cell next to an unknown cell. Neighbouring frontier cells are grouped. For each group, a goal point is chosen near its centre but away from walls. The robot drives to the group that minimises

$$\text{cost} = \text{distance} - 1.5 \cdot \min(\text{size}, 4\text{ m}),$$

so near and large frontiers come first. When no reachable frontier is left, the map is complete. The robot returns to the start and the map is saved.

## 2.13 How map quality and localization were measured

In the simulator the true room is known exactly, so results can be measured instead of judged by eye.

- **True map.** Every wall and piece of furniture in the room description is cut either at the laser's height (what a laser *can* see) or over the band 3 cm–1 m (what the robot can *hit*), and drawn onto a 5 cm grid.
- **Wall accuracy.** The share of mapped obstacle cells that lie within 5 cm (or 10 cm) of a true obstacle. "Is what the map shows correct?"
- **Completeness.** The share of the true obstacle outline that has a mapped cell within 10 cm. "Is everything there?"
- **Furniture coverage.** For each piece of furniture, the share of its true outline that appears in the map (within 5 cm).
- **Localization error.** The distance between the robot's estimate $T_{\text{map}\to\text{base}}$ and its true pose from the simulator, after converting both into the same frame (map = world minus the robot's spawn point). It is logged at every goal, and in later tests once per second.
- **"Really arrived".** The robot's *true* distance to the goal is at most 0.3 m. Nav2's own "goal reached" message turned out not to be reliable (Section 4.5), so it is never used alone.

---

# 3. Experimental setup

## 3.1 The robot and its sensors

| Part | Model | Key data |
|---|---|---|
| Robot | Husarion ROSbot XL | four mecanum wheels (can drive sideways), wheel encoders, IMU; footprint 0.33 × 0.29 m |
| Laser scanner | Slamtec RPLIDAR A2M12 | 360°, 1,600 readings per turn, range 12 m, mounted 16.4 cm above the floor |
| Depth camera | Intel RealSense D435 | 640 × 480 pixels at 15 Hz; colour field of view 55.6° (measured) |
| Robot computer | Nvidia Jetson Orin NX | 6–8 ARM cores |
| Laptop | Intel i9-12900H, 20 threads, 16 GB | viewer, furniture map, detector, simulation |

Earlier experiments (up to the office mapping tests) used the smaller Husarion ROSbot with a different laser. From November 2026 on, the simulation uses the exact ROSbot XL model, laser and camera of the real lab robot (Section 3.4).

![The real ROSbot XL](images/real_rosbot_xl_photo.png)
*Figure 3.1: the real ROSbot XL in the lab, with the laser on the top plate and the camera on a mast.*

## 3.2 Software

- **ROS 2 Humble**, the robot software framework.
- **Gazebo Fortress**, the 3D simulator with physics and simulated sensors.
- **Nav2** for planning and driving (Smac 2D planner, MPPI controller), with **AMCL** for localization.
- **slam_toolbox** for map building.
- **robot_localization** (EKF) for combining wheels and IMU.
- Programs written for this work, in Python:
  - the camera obstacle points (`depth_obstacles.py`);
  - the 3D furniture mapper;
  - the map merger;
  - the new-object detector;
  - the frontier explorer;
  - the EKF localizer;
  - the test, evaluation and measurement tools.
- A start script (`rosbot.sh`) that starts everything in the right order, in the simulation (`TARGET=sim`) or on the real robot (`TARGET=robot`).

## 3.3 The test rooms

**Room 1: simple room (Husarion world).** About 20 × 20 m, tall solid walls and pillars. Everything is fully visible to the laser. Used as the easy baseline.

**Room 2: office (designed for this work).** 14 × 10 m: an open-plan area with 14 desks and chairs, a kitchenette, a meeting room, a print room and a manager's office. The furniture is hard for a 2D laser on purpose. Desks stand on side panels, tables on thin legs, and office chairs on a single post with a flat base that lies below the laser plane.

![The office from above](images/env_office_topdown.png)
*Figure 3.2: the simulated office from above.*

![Furniture as the robot sees it](images/env_office_openplan.png)
*Figure 3.3: desks on side panels and chairs on thin posts: the laser at 16 cm sees very little of them.*

**Room 3: robotics lab (designed for this work).** 12 × 9 m, with:
- lab benches and a central island on four thin legs;
- lab stools whose bases are only 3 cm high;
- a fenced robot-arm cell;
- open shelving racks and a mobile cart;
- a desk corner and a storage room.

**The changed room.** After a map is made, objects that are not in it are added: two chairs, a box, a bin, a side table on thin legs, and a **10 cm low box** that the laser beam passes over. In some tests a **person** walks back and forth at 0.4 m/s.

![The changed office](images/env_office_topdown_test_objects.png)
*Figure 3.4: the changed office with objects that are not in the map, and the walking person's path.*

## 3.4 Making the simulation match the real robot

Results from a simulation only help if the simulated robot behaves like the real one. A script (`make_sim_config.py`) therefore generates the simulation's settings *from the real robot's settings*. The only differences are those the slower simulation needs: the simulation clock, a longer tolerance for old position data, and a larger SLAM message queue. These differences are printed every time the simulation starts. The robot model, the laser (A2M12) and the camera field of view are those of the real robot.

The exact mounting positions of the laser and the camera on the real robot are not yet measured. Section 2.9 shows why this matters.

## 3.5 Preparing the real robot

- **Software split.** The robot's computer runs the robot driver, the laser, Nav2 and SLAM/AMCL in Docker containers, using the existing Husarion setup unchanged. Our settings are added as an extra layer. The laptop runs the viewer, the furniture mapper and the detector, connected over Wi-Fi.
- **A network problem found and fixed (not yet tested on the robot).** In a first attempt the laser was spinning, but no data reached anything outside the containers. The cause: ROS 2's network layer (Fast DDS) passes data between programs on the same computer through shared memory, and each container had its own private memory. The fix, also used by Husarion, gives all containers one shared memory space (`ipc: host`) and forces data over the network (a "UDP only" profile).
- **Ground truth without a simulator.** On the real robot, the true position comes from **tape crosses on the floor**. While mapping, the robot's map position on each cross is recorded. During tests, the person measures the robot's offset from the cross after each goal.

---

# 4. Experiments and results

All results in this chapter come from the simulation.

## 4.1 Map quality: what the laser sees and what it misses

**Unchanged rooms, judged by what a laser can see.**

- Simple room: 98% of mapped walls within 15 cm of the true walls.
- Office: 99.4% within 10 cm, and 97.5% of everything the laser can see was found.
- Lab: 99.9% within 10 cm.
- All 8 navigation trips in the office succeeded.

So the standard laser tools are very accurate **for what the laser can see** (answer to Q1).

![Laser map of the office](images/s1_office_lidar_map.png)
*Figure 4.1: the office map learned with the laser only.*

**The same maps, judged by what the robot can hit (3 cm–1 m).**

| Furniture (office) | Laser map | Laser + camera map |
|---|---|---|
| Chairs | 0.0% | **68.8%** |
| Meeting table | 1.2% | **86.9%** |
| Desks | 42.8% | **82.9%** |
| **All furniture** | **26.3%** | **72.9%** |
| Mapped cells that are correct (within 10 cm) | 99.9% | 99.9% |

In the lab the result repeated: **37%** of furniture with the laser alone (stools: 0%), and **81%** with laser + camera (stools: 93%).

The reason is geometric. The laser measures one plane (13 cm above the floor on the earlier robot, 16 cm on the ROSbot XL). Chair bases are lower, and seats and table tops are higher. Only thin posts and legs cross the plane (Figure 4.3). **A map can look perfect and still miss three quarters of what the robot can collide with** (answer to Q2). This also means that when such furniture is moved, only a handful of laser beams change. By the argument in Section 2.4, that makes the change nearly invisible to AMCL. This is good for localization, but bad for safety.

![Laser map vs. full footprint](images/e0_lidar_map_vs_full_footprint.png)
*Figure 4.2: the laser map compared with everything the robot can hit. Blue = real furniture missing from the map.*

![Chair bases below the laser](images/office_chair_bases_closeup.png)
*Figure 4.3: office chairs: the base is below the laser plane, the seat above it.*

![Coverage per furniture type](images/e1_furniture_coverage_chart.png)
*Figure 4.4: share of each furniture type in the map, laser only vs. laser + camera.*

## 4.2 Map repeatability

The office map was learned four times with the same robot, settings and room.

| Office map | Walls within 5 cm | Walls within 10 cm |
|---|---|---|
| Run 1 (18 Nov) | 87% | 96% |
| Run 2 (19 Nov) | **74%** | **83%** (bent) |
| Run 3 (19 Nov) | 86% | 95% |
| Run 4 (19 Nov) | 88% | 98% |

In run 2 the top part of the office came out rotated by a few degrees, with doubled walls (Figure 4.5). The most likely cause is a missed or wrong scan match during a turn, which the graph optimisation then could not undo (Section 2.8). **One in four maps was bent.** Every map therefore has to be checked before it is used, and runs that are compared must use the same map.

![Three office maps](images/office_map_three_runs.png)
*Figure 4.5: office maps from runs 1, 2 and 3: run 2 is bent.*

## 4.3 Detecting objects that are not in the map

**Early version (smaller ROSbot, office).**
- With the laser alone, all placed chairs, cabinets and bins were found, within about 25 cm.
- With the camera, the 10 cm box was also found, but there were 61 reports, about 55 of them false: the floor "rising" when the robot braked (Section 2.9).
- With the camera filter, there were 21 reports, all of them real objects or the walking person.

![Detections before and after filtering](images/n1_vs_n4_detections_map.png)
*Figure 4.6: detections without filtering (left, 61 reports) and with filtering (right, 21 reports).*

**Repeated test with the ROSbot XL** (three different office maps, same six objects, same tour):

| Test | Objects found | Distance to true position | Reports | False alarms |
|---|---|---|---|---|
| Map run 1 | 6 of 6 | 0.15–0.58 m | 8 | 0 |
| Map run 3 | 6 of 6 | 0.07–0.29 m (table: 4 legs) | 13 | 1 |
| Map run 4 | 6 of 6 | 0.07–0.32 m (table: 3 legs) | 13 | 5 |

The 10 cm box was found every time, through the camera. The side table is reported as its separate legs, because only the legs reach into the measured band. The false alarms in run 4 were all next to real furniture (a plant, a chair, the fridge, a desk) that this map had captured less completely. Its camera layer held 8.6 m² of furniture, against 10.0 m² for run 3. **Finding new objects is reliable. The number of false alarms depends on how complete the map's furniture is** (answer to Q3, static objects).

![Detections on the map](images/office_static_detect_map2.png)
*Figure 4.7: test objects (blue squares) and detections (orange) on the run-4 map; red crosses are false alarms next to real furniture.*

## 4.4 Detecting a walking person

A simulated person walked back and forth (8 m at 0.4 m/s) across the robot's path. Every 10 s, its true position was compared with the detector's report.

| Test | Robot | Person seen | Mean / max position error | Tracks for one person |
|---|---|---|---|---|
| A | standing | when in view | about 0.25 m | 4 |
| B (map run 3) | driving its tour | 11 of 14 samples | 0.51 / 0.88 m | 3 |
| C (map run 4) | driving its tour | 11 of 14 samples | 0.49 / 0.88 m | 4 |

The person was always classified as **moving**, never as a static object. Missing samples were at the ends of its walk, where desks hid it. The error is larger while the robot drives, mostly because the person keeps moving between the detector's update and the sample. The main weakness: **when the person leaves the view and comes back, the detector starts a new track**, so one person is counted several times (answer to Q3, moving objects). The walking person did not disturb the robot's own localization (errors 0.05–0.46 m at the goals).

![Walking person vs. detector](images/office_moving_person_driving.png)
*Figure 4.8: the person's true position (grey), the detector's reports (dots, one colour per track), and the robot's motion (orange).*

## 4.5 Localization in the changed room

**Office, with changes (ROSbot XL).** In the tours with the six objects and the walking person, the localization error at the goals was mostly between **0.05 m and 0.26 m** (once 0.46 m). The robot really arrived at almost all goals. A moved chair or a person changes only a few beams, so AMCL is not disturbed (Section 2.4).

**The failure: an obstacle the laser cannot see.** In the office, with obstacle avoidance based on the laser alone, the robot drove into the 10 cm box (the laser passes over it) and got stuck. Its wheels kept turning. The odometry reported motion that did not happen, and the particle filter, which predicts with the odometry, moved all particles along. The estimate drifted **4.5 m** away. In a repeated run, it went from 1.5 m to **3 m within 36 s**. Once the estimate is that far off, the laser no longer fits the map at any particle. With recovery switched off (Section 2.5), AMCL cannot find the true pose again.

![Robot stuck on the low box](images/n3_repro_gazebo_robot_stuck_on_low_box.png)
*Figure 4.9: the robot stuck on the 10 cm box, which is below the laser plane.*

![Localization lost](images/n3_repro_rviz_amcl_drifted.png)
*Figure 4.10: at the same moment the laser points (red) no longer match the map: the estimate is about 3 m wrong.*

**The same scene with the camera in obstacle avoidance.** The robot saw the box and drove around it. After every trip its error was **0.03–0.10 m**.

![Error with and without camera](images/n3_vs_n4_localization_error.png)
*Figure 4.11: position error after each trip: laser-only obstacle avoidance vs. with the camera.*

**The lab.** The full automatic test in the lab ended with none of the four goals reached. The robot got stuck near the lab stools (bases 3 cm high, below every sensor's threshold), and its estimate drifted **3–4 m**. In the same run, the position data used by Nav2 stopped updating (next paragraph).

**Timing.** In several runs with the camera's 3D obstacles in the costmaps, the transform $T_{\text{map}\to\text{odom}}$ that Nav2 received became tens of seconds old. The robot could not drive, and Nav2 sometimes reported a goal as "reached" although the robot had not moved. The exact cause is still open; the most likely candidate is computing load. Section 4.6 supports this.

**Answer to Q4.** In these experiments, localization was robust against changes the laser *could* see, but failed through a different path: **unseen obstacles → collision → wheel slip → wrong odometry → wrong prediction → lost**. Three general causes explain all serious failures:

1. **Late position data** when the computer is overloaded;
2. **Obstacles below every sensor's threshold**;
3. **No self-check for being lost**, since AMCL's recovery is switched off and nothing else watches the estimate.

Better perception (the camera) removed cause 2 for the 10 cm box and reduced the error from 4.5 m to 0.1 m, **even though the camera is not used for localization itself**.

## 4.6 Computing load

Every program's CPU use was measured for 90 s during map building and during navigation with the walking person. The simulation ran at only 0.37–0.43 × real time, so the programs received less data per second than on the real robot. To estimate real-time load, the measured load was divided by this factor; this is a rough upper estimate.

| | Measured in simulation | Estimated at real speed |
|---|---|---|
| Robot side, map building | 2.4 laptop cores | ≈ 5.5 laptop cores |
| Robot side, navigation | 1.7 laptop cores | ≈ 4.5 laptop cores |
| Laptop side | 0.9–2.0 cores | ≈ 2.5–4.6 cores (of 20) |
| Memory | < 1 GB per side | – |

The largest parts on the robot side are Nav2 (mainly the MPPI controller and the costmaps), the camera processing, and the drivers with the odometry EKF. Map building itself (slam_toolbox) is cheap. A Jetson core is roughly 2–3 times slower than a laptop core (a rule of thumb, not measured). The robot's share could then need **9–16 Jetson cores**, more than the 6–8 it has. This would produce exactly the late position data seen in Section 4.5 (answer to Q5, to be confirmed on the robot).

![CPU load](images/cpu_load.png)
*Figure 4.12: CPU load of each part of the system (100 = one laptop core). Blue: robot side, orange: laptop, grey: simulation only.*

## 4.7 First test of the EKF localizer

The EKF localizer (Section 2.6) was started in place of AMCL's output on the run-4 office map. AMCL kept running but no longer published its result. On the first drive to a goal 3.2 m away, the EKF reached it with a localization error of **0.04 m**. It made 547 scan-match corrections and rejected none. One match took 6–31 ms, and the estimated standard deviation was about 1 cm and 0.5°. This is only a first functional test. The systematic comparison with AMCL is described in Section 6.2.

---

# 5. Discussion

## 5.1 What the results say about the research question

The research question assumes that localization suffers because **the laser scan differs from the map**. The experiments show a more differentiated picture:

- **Changes the laser sees** (moved chairs, a person) affect only a small share of the beams. With the likelihood-field model and the heuristic beam combination in AMCL, the true pose still fits best, and errors stayed below 0.3 m.
- **Changes the laser does not see** were far more dangerous. They act on localization *indirectly*, through the motion model: a collision makes the wheels slip, the odometry lies, and the filter follows it.
- **System effects** (late data, computing load) can break localization even when the method is correct.

So localization robustness in changing rooms can be improved on three levels:

1. **Perception:** see the obstacles, so the robot does not collide (shown: camera, 4.5 m → 0.1 m).
2. **Estimation:** make the filter robust when odometry or scans are wrong. Options: recovery particles, rejecting bad matches (gating, as in the EKF), slip detection, visual odometry.
3. **System:** make sure data arrives in time, by lowering the load and monitoring data age.

## 5.2 Limitations

- **Simulation only.** The simulated camera has simpler noise than a real one, there are no reflections or glass, and the simulation runs slower than real time. The real-robot software is ready but untested.
- **Few repetitions.** Most results come from one to four runs. They show effects and their size, but not statistically secure differences.
- **Unmeasured sensor mounting** on the real robot (Section 2.9 shows the effect of 2° errors).
- **Bent maps** in one of four runs, with an unknown cause.
- **The EKF localizer** has only been tested once.

## 5.3 Lessons about the method of working

- "Goal reached" messages are not evidence. The true position must be measured.
- A map must be scored before it is used for experiments.
- Results only transfer to the real robot if the simulation uses the real robot's settings.
- Many problems were caused by the setup itself, not by the algorithms under study: timing, shared memory, clocks, old processes. They are recorded in the problem list of the work log, because each of them would also appear on the real robot.

---

# 6. Conclusion and future work

## 6.1 Conclusion

Standard ROS 2 tools map and localize very accurately in an unchanged room. In a changed room, the laser-based localization itself was surprisingly tolerant of objects it could see. The dangerous cases were obstacles below the laser and late data. A depth camera, used for a 3D furniture map and for obstacle avoidance, nearly tripled the mapped furniture, found every test object including a 10 cm box, and kept the localization error at 0.1 m where it had been 4.5 m without it. Moving people are recognised, but not yet followed as one person over time. The robot cannot yet tell when it is lost, and its own computer may be overloaded.

## 6.2 Planned work: comparing localization methods

The same tests will be repeated with several localization methods, on the same maps and in the same changed rooms. The tests are:
- the office and the lab;
- six static objects;
- a walking person;
- the low box;
- a "kidnapped" or wrong start pose.

Each method is measured with:
- the error logged once per second against the true pose;
- how often the robot really arrives;
- whether and how fast it recovers when lost;
- its CPU load.

| Method | Belief | Main idea |
|---|---|---|
| AMCL, as now (baseline) | particles | Section 2.5 |
| AMCL with recovery on, omnidirectional motion model | particles | random particles when the fit drops; matches the mecanum wheels |
| EKF + scan matching (built) | Gaussian | Section 2.6 |
| UKF + scan matching | Gaussian (sigma points) | Section 2.6 |
| slam_toolbox in localization mode | pose graph | keeps matching to the map and can update it as the room changes |
| NDT map matching [14] | single estimate | the map as a sum of local normal distributions; Newton's method on the match score |
| RTAB-Map with the camera [15] | graph + visual place recognition | can recognise a place by sight and find the robot again after it is lost |

In addition, a **health monitor** is planned. It would watch the age of the position data, the filter's covariance, the scan-to-map fit and wheel slip (the odometry says "moving", the scan says "standing still"). When the robot is lost, it would stop it and relocalize.

## 6.3 Planned work: comparing mapping methods

| Method | Idea |
|---|---|
| slam_toolbox (now) | graph-based, correlative scan matching (Section 2.8) |
| Cartographer [16] | graph-based, local submaps plus branch-and-bound loop closure |
| GMapping [17] | Rao–Blackwellised particle filter: $p(x_{1:t}, m \mid z, u) = p(m \mid x_{1:t}, z)\, p(x_{1:t} \mid z, u)$. Each particle carries its own map. |
| RTAB-Map [15] | laser + camera, 3D map, visual loop closure |
| Laser map + 3D camera map (this work) | Section 2.9 |

They will be compared with the measures of Section 2.13 (wall accuracy, completeness, furniture coverage), repeated several times per room to capture failures like the bent map, and with their CPU load.

## 6.4 Real robot

The next practical step is to test the network fix and to measure the mounting positions of the laser and the camera. Then the key experiments will be repeated with the tape-mark procedure: map quality by eye and with measured distances, localization error at the tape marks, detection of placed objects, and the real CPU load (`tegrastats`).

---

# References

[1] S. Thrun, W. Burgard, D. Fox. *Probabilistic Robotics.* MIT Press, 2005.

[2] S. Macenski, F. Martín, R. White, J. Ginés Clavero. "The Marathon 2: A Navigation System." *IEEE/RSJ IROS*, 2020. (Nav2, including its AMCL implementation.)

[3] D. Fox. "Adapting the Sample Size in Particle Filters Through KLD-Sampling." *International Journal of Robotics Research*, 22(12), 2003.

[4] R. E. Kalman. "A New Approach to Linear Filtering and Prediction Problems." *Journal of Basic Engineering*, 82(1), 1960.

[5] T. Moore, D. Stouch. "A Generalized Extended Kalman Filter Implementation for the Robot Operating System." *Intelligent Autonomous Systems 13*, Springer, 2016.

[6] S. J. Julier, J. K. Uhlmann. "A New Extension of the Kalman Filter to Nonlinear Systems." *Proc. SPIE AeroSense*, 1997.

[7] H. Moravec, A. Elfes. "High Resolution Maps from Wide Angle Sonar." *IEEE ICRA*, 1985.

[8] A. Hornung, K. M. Wurm, M. Bennewitz, C. Stachniss, W. Burgard. "OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees." *Autonomous Robots*, 34(3), 2013.

[9] S. Macenski, I. Jambrecic. "SLAM Toolbox: SLAM for the Dynamic World." *Journal of Open Source Software*, 6(61), 2021.

[10] K. Konolige, G. Grisetti, R. Kümmerle, W. Burgard, B. Limketkai, R. Vincent. "Efficient Sparse Pose Adjustment for 2D Mapping." *IEEE/RSJ IROS*, 2010.

[11] E. Olson. "Real-Time Correlative Scan Matching." *IEEE ICRA*, 2009.

[12] G. Williams, A. Aldrich, E. A. Theodorou. "Model Predictive Path Integral Control: From Theory to Parallel Computation." *Journal of Guidance, Control, and Dynamics*, 40(2), 2017.

[13] B. Yamauchi. "A Frontier-Based Approach for Autonomous Exploration." *IEEE CIRA*, 1997.

[14] P. Biber, W. Straßer. "The Normal Distributions Transform: A New Approach to Laser Scan Matching." *IEEE/RSJ IROS*, 2003.

[15] M. Labbé, F. Michaud. "RTAB-Map as an Open-Source Lidar and Visual SLAM Library for Large-Scale and Long-Term Online Operation." *Journal of Field Robotics*, 36(2), 2019.

[16] W. Hess, D. Kohler, H. Rapp, D. Andor. "Real-Time Loop Closure in 2D LIDAR SLAM." *IEEE ICRA*, 2016.

[17] G. Grisetti, C. Stachniss, W. Burgard. "Improved Techniques for Grid Mapping With Rao-Blackwellized Particle Filters." *IEEE Transactions on Robotics*, 23(1), 2007.

---

# Appendix A: Main settings

| Component | Setting | Value |
|---|---|---|
| AMCL | particles | 200–500 (KLD: $\varepsilon = 0.05$, $1-\delta = 0.99$) |
| AMCL | motion noise $\alpha_1$–$\alpha_4$ | 0.2 |
| AMCL | laser model | likelihood field, 60 beams, $\sigma_{\text{hit}} = 0.2$ m, $z_{\text{hit}} = z_{\text{rand}} = 0.5$ |
| AMCL | update after | 0.2 m or 0.3 rad |
| AMCL | recovery ($\alpha_{\text{slow}}, \alpha_{\text{fast}}$) | 0, 0 (off) |
| EKF localizer | scan-match fit | $\sigma = 0.05$ m, 120 beams, accept if $f \ge 0.45$ |
| EKF localizer | gate | $\chi^2_{3, 0.999} = 16.27$ |
| slam_toolbox | resolution / max range | 5 cm / 12 m |
| slam_toolbox | new node after | 0.4 m or 0.5 rad |
| slam_toolbox | solver | Ceres, sparse normal Cholesky, Levenberg–Marquardt |
| slam_toolbox | loop closure | search 3 m, chain ≥ 10 scans, fine response ≥ 0.45 |
| Furniture map | voxels | 5 cm, band 3 cm–1 m |
| Furniture map | log-odds hit / miss / clamp / threshold | +0.85 / −0.4 / [−2, 3.5] / 1.2 |
| Detector | new / cluster / match distance | 0.40 / 0.45 / 0.6 m |
| Detector | moving if | speed > 0.2 m/s **and** displacement > 0.6 m (after 2 s) |
| Costmaps | inflation | radius 0.55 m, $\kappa = 3.0$ |
| Planner | Smac 2D | A\* on the grid |
| Controller | MPPI | 500 samples × 30 steps × 0.2 s, $\lambda = 0.3$, 5 Hz, max 0.3 m/s |
| Odometry EKF | inputs | wheel $v_x, v_y, \omega$; IMU yaw and $\omega$; 20 Hz, 2D |

# Appendix B: Where to find the details

- `docs/thesis_log.md`: every work step (Task / Challenges / Resolution / Result) and the list of 31 problems with causes and fixes.
- `docs/observations.md`: the observations in short form.
- `docs/run_script.md` and `README.md`: how to run the simulation and the real robot.
- `results/`: raw data of every test run (tables, screenshots, logs).
