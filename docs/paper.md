---
title: "Localization Robustness of a ROS 2 / Nav2 Mobile Robot in Changing Indoor Environments: Particle-Filter and EKF Localization with LiDAR–Depth Perception"
subtitle: "Interim research paper (state of 12 December 2026)"
author: "[Your name]"
date: "[University, degree programme, supervisor]"
---

# Abstract

Mobile robots in offices and laboratories localize against a map that was recorded once, while the room itself keeps changing: furniture is moved, objects are added and people walk through. This paper studies how the localization of a standard ROS 2 navigation stack (Nav2) behaves under such changes, which mechanisms make it fail, and what can be done about it.

The theoretical frame is recursive Bayesian estimation. This covers the Bayes filter and its two practical forms, the particle filter (Monte Carlo localization, AMCL) and the extended Kalman filter (EKF), together with SLAM formulated as maximum-a-posteriori inference on a factor graph. The experiments use a simulated Husarion ROSbot XL with a 2D LiDAR and a stereo depth camera (Luxonis OAK-D). They run in Gazebo, in an office and a laboratory that were designed to be hard for a 2D laser. The approach has two phases. First the robot learns the unchanged room. Then the room is changed, and localization, navigation and change detection are measured against the simulator's ground truth.

Five results stand out:

1. **Coverage.** A 2D LiDAR map that is 99.9% geometrically correct still contains only 26% of the furniture outlines the robot can collide with. Fusing a depth-camera voxel map raises this to 73% in the office, and from 37% to 81% in the laboratory.
2. **Failure path.** Changes that the laser *can* see (moved chairs, a walking person) barely affect localization. An obstacle that it *cannot* see caused a 4.5 m failure through wheel slip: the change acted through the motion model, not the measurement model.
3. **Comparison.** A scan-matching EKF written for this work was about twice as accurate as AMCL when the initial pose was known (mean error 0.06–0.07 m against 0.13–0.16 m, two runs per condition). However, it never recovered from a 1 m initial error, whereas AMCL recovered within 30–70 s. An unscented Kalman filter (UKF) variant gave the same results as the EKF, which shows that the failure comes from the single-Gaussian, local formulation, not from the linearisation.
4. **Silent failure.** The navigation stack reported goals as reached while the robot was 1.4 m away from them. Success messages are therefore not evidence of correct localization.
5. **Hybrid localization.** A hybrid localizer was built that scores the EKF's pose and AMCL's pose against the map and switches when the other one fits clearly better. In 83 further runs (4 per condition) it kept the EKF's precision (0.06–0.07 m) and recovered from all 12 wrong starts and from wheel slip. No laser-based method recovered from a kidnapping, because no hypothesis remained near the true pose. Adding camera relocalization with ORB features solved this in all four runs, within about 10 s.

The paper explains these results with the underlying theory and summarises the practical challenges met along the way.

**Keywords:** mobile robot localization; Bayes filter; Monte Carlo localization; extended Kalman filter; scan matching; relocalization; ORB features; graph-based SLAM; factor graphs; changing environments; ROS 2; Nav2.

---

# 1. Introduction

## 1.1 Motivation

A robot that navigates in a building must answer, many times per second, the question *where am I on my map?* Every other function depends on that answer: planning a path, avoiding obstacles, and deciding whether a goal has been reached. In ROS 2, the default answer comes from Adaptive Monte Carlo Localization (AMCL). AMCL is a particle filter that compares the current laser scan with a map recorded earlier by a SLAM (Simultaneous Localization and Mapping) system.

The map is a snapshot, but rooms are not static. Chairs are moved several times a day, boxes appear in corridors, doors open and close, and people walk past. Each change makes the current measurement disagree with the map. A localizer can react in three ways:

- it can ignore the disagreement, and stay correct;
- it can become uncertain, and slow down;
- in the worst case, it can confidently believe a wrong position. Then the robot drives towards the wrong place, collides with obstacles, or reports success when it has failed.

This paper asks which of these happens, why, and how the outcome can be improved.

## 1.2 Research question

> **RQ.** How can the localization and SLAM performance of a ROS 2/Nav2 mobile robot be improved when the current LiDAR observations differ significantly from the reference map because the environment is dynamic or has changed?

The question is split into seven sub-questions, each answered by one experiment in Section 5:

| | Sub-question | Answered in |
|---|---|---|
| Q1 | How accurate are the standard tools (slam_toolbox, AMCL, Nav2) in an unchanged room? | 5.1 |
| Q2 | What does a 2D LiDAR capture of a furnished room, and what does it miss? | 5.1 |
| Q3 | Can the robot detect that the room has changed (new static objects, moving people)? | 5.2 |
| Q4 | When and why does localization fail in a changed room? | 5.3 |
| Q5 | What computing resources does the system need? | 5.4 |
| Q6 | How do a particle filter and an EKF compare in accuracy and robustness? | 5.5 |
| Q7 | Can a self-monitoring hybrid, with camera relocalization, combine the precision of the EKF with the ability to recover? | 5.6 |

## 1.3 Contributions

1. **A representative simulation.** It reproduces the real laboratory robot: the same robot model, LiDAR, camera and Nav2 configuration, generated from the real robot's own settings. Two purpose-built rooms contain furniture that is hard for a 2D laser.
2. **A LiDAR–depth fusion pipeline.** A 3D log-odds voxel map of the furniture is built from the depth camera and merged with the LiDAR occupancy map. A detector finds new and moving objects.
3. **Scan-matching EKF and UKF localizers.** They are drop-in alternatives to AMCL, with χ²-gated corrections.
4. **A hybrid localizer with an integrity monitor, and camera relocalization.** The monitor scores competing pose hypotheses against the map; an ORB keyframe database supplies a global hypothesis from the camera image.
5. **A controlled comparison** of AMCL, the EKF, the UKF, the hybrid and the hybrid with camera in up to seven scenarios (unchanged room, new objects at fixed and random places, walking person, three wrong initial poses, kidnapping), with ground truth from the simulator.
6. **An analysis** that traces every observed failure back to an assumption of the underlying estimation theory, together with a summary of the practical challenges of doing such experiments.

## 1.4 Scope of sources

All theory in this paper is taken from one body of course material. It consists of the lecture series *16-833 Robot Localization and Mapping* at Carnegie Mellon University (Fall 2023) and the monograph by Dellaert and Kaess (2017). Software packages are named in the text, but they are not used as theoretical sources. A few relations follow directly from the sensor geometry, such as stereo triangulation and the camera tilt effect. They are marked as such where they appear.

## 1.5 Structure

| Section | Content |
|---|---|
| 2 | Estimation theory, from the Bayes filter to factor-graph SLAM, with the intuition behind each formula |
| 3 | The approach: the two-phase workflow, the system architecture, the EKF and hybrid localizers, camera relocalization and the experimental method, explained with diagrams |
| 4 | The practical challenges met along the way, at a high level |
| 5 | The results |
| 6 | Interpretation of the results through the theory |
| 7 | Conclusion and planned work |

---

# 2. Theoretical background

## 2.1 Probabilistic state estimation and the Bayes filter

A robot never knows its pose exactly. Its wheels slip, its laser is noisy, and its map is imperfect. Probabilistic robotics therefore does not compute *one* pose but a probability distribution over all possible poses, the **belief**. The tool for updating a belief with new data is Bayes' rule. It expresses the *diagnostic* quantity $p(x \mid z)$ ("where am I, given what I see?") through the *causal* model $p(z \mid x)$ ("what would I see if I were here?"), which is much easier to write down (Kaess, 2023a; 2023c):

$$p(x \mid z) = \frac{p(z \mid x)\,p(x)}{p(z)} = \eta\, p(z \mid x)\, p(x),$$

$$\eta = \frac{1}{\sum_{x'} p(z \mid x')\,p(x')}.$$

The factor $\eta$ only normalises the result so that it sums to one.

For a moving robot, let $u_t$ be the control at time $t$ (here: the odometry, i.e. the motion that the wheels report) and $z_t$ the measurement (here: the laser scan). The belief is the posterior over the current pose given all data so far, $\operatorname{Bel}(x_t) = p(x_t \mid u_1, z_1, \dots, u_t, z_t)$. Recomputing this from all past data at every step would become ever more expensive. The **Markov assumption** avoids that: $z_t$ depends only on $x_t$, and $x_t$ depends only on $x_{t-1}$ and $u_t$. Combining Bayes' rule, the Markov assumption and the law of total probability gives the recursive **Bayes filter** (Kaess, 2023c):

$$\operatorname{Bel}(x_t) = \eta\; p(z_t \mid x_t) \int p(x_t \mid u_t, x_{t-1})\; \operatorname{Bel}(x_{t-1})\, dx_{t-1}. \qquad (1)$$

Here $p(z_t \mid x_t)$ is the **measurement model** and $p(x_t \mid u_t, x_{t-1})$ the **motion model**. The filter alternates two steps:

- **Prediction** (the integral). The old belief is shifted by the reported motion and blurred by the motion noise. Actions, Kaess (2023c) notes, generally *increase* uncertainty.
- **Correction** (the multiplication). The predicted belief is weighted by how well each pose explains the measurement. This sharpens the belief again.

Kaess (2023c) lists the assumptions behind (1): a perfect model structure without approximation errors, independent measurement noise, and random controls. This list is central to this paper. Section 6 shows that the most serious failures observed are violations of exactly these assumptions, rather than shortcomings of a particular algorithm.

Equation (1) cannot be evaluated in closed form for a continuous pose with non-linear models. There are two practical families:

- the **Kalman family** assumes that the belief is Gaussian, so that only a mean and a covariance need to be stored (Sections 2.3–2.4);
- the **particle filter** represents the belief by a set of samples (Section 2.5).

![The predict–correct cycle of the Bayes filter](images/paper_fig_predict_correct.png)
*Figure 1: the predict–correct cycle in one dimension. Left: driving forward shifts the belief and makes it wider. Right: a measurement is combined with the prediction; the result lies between the two and is narrower than either. Example numbers, not measured data.*

## 2.2 The Gaussian, the Mahalanobis distance and the χ² test

A Gaussian belief is described by its mean $\mu = E[x]$ and its covariance $\Sigma = E[e\,e^\top]$, with $e = x - \mu$ (Kaess, 2023b; 2023d):

$$\mathcal{N}(x;\mu,\Sigma) = \frac{1}{\sqrt{\det(2\pi\Sigma)}}\, \exp(-\tfrac12\, e^\top \Sigma^{-1} e).$$

The mean is the best guess. The covariance describes an ellipse of uncertainty around it, and for a planar pose it also contains the coupling between position and heading.

The exponent contains the squared **Mahalanobis distance**, $\lVert x-\mu \rVert_\Sigma^2 = e^\top \Sigma^{-1} e$. It measures distance in units of the uncertainty: 0.3 m is "far" when the filter is sure to 5 cm, but "close" when it is only sure to 1 m. Taking the negative logarithm of a Gaussian density turns maximisation into the minimisation of this distance. This is the bridge from probability to least squares used throughout SLAM (Kaess, 2023g).

If $x \sim \mathcal{N}(\mu,\Sigma)$ in $k$ dimensions, then $\Sigma^{-1/2}e$ has $k$ independent standard normal components. Its squared norm, the Mahalanobis distance, therefore follows a **χ² distribution with $k$ degrees of freedom** (Kaess, 2023d). This gives a principled outlier test: a residual whose Mahalanobis distance exceeds the 99.9% quantile of $\chi^2_k$ is very unlikely under the model, and can be rejected. For $k = 3$ (a planar pose $x, y, \theta$) this quantile is 16.27.

Finally, a linear map $y = Ax + b$ transforms the covariance as $\Sigma_y = A\Sigma A^\top$. This is how the EKF propagates uncertainty through its motion model (Kaess, 2023f).

## 2.3 The Kalman filter

Assume a linear system with Gaussian noise (Kaess, 2023e):

$$x_t = A_t x_{t-1} + B_t u_t + \varepsilon_t,\quad \varepsilon_t \sim \mathcal{N}(0,R_t),$$

$$z_t = C_t x_t + \delta_t,\quad \delta_t \sim \mathcal{N}(0,Q_t).$$

Then the Bayes filter (1) keeps a Gaussian belief exactly, and reduces to five equations:

Prediction:

$$\bar\mu_t = A_t\mu_{t-1} + B_t u_t, \qquad \bar\Sigma_t = A_t \Sigma_{t-1} A_t^\top + R_t.$$

Correction:

$$S_t = C_t \bar\Sigma_t C_t^\top + Q_t, \qquad K_t = \bar\Sigma_t C_t^\top S_t^{-1},$$

$$\mu_t = \bar\mu_t + K_t(z_t - C_t\bar\mu_t), \qquad \Sigma_t = (I - K_t C_t)\bar\Sigma_t.$$

In this notation, which follows the lectures, $R_t$ is the *process* (motion) noise and $Q_t$ the *measurement* noise. The bar marks predicted quantities.

The terms have a simple meaning:

- $z_t - C_t\bar\mu_t$ is the **innovation**: what was measured minus what was expected.
- $S_t$ is the covariance of the innovation.
- The **Kalman gain** $K_t$ decides how much of the innovation is believed. If the prediction is uncertain ($\bar\Sigma_t$ large) and the measurement precise ($Q_t$ small), then $K_t$ is close to identity, and the estimate jumps to the measurement. In the opposite case, $K_t$ is close to zero, and the measurement is mostly ignored.

In one dimension, the correction is simply a weighted mean of prediction and measurement, with weights given by their inverse variances (Figure 1, right). The Kalman filter is optimal for linear-Gaussian systems and costs $O(k^{2.376} + kn^2)$ for state dimension $n$ and measurement dimension $k$ (Kaess, 2023e).

## 2.4 The extended Kalman filter

Robot motion and sensing are non-linear: $x_t = g(u_t, x_{t-1}) + \varepsilon_t$ and $z_t = h(x_t) + \delta_t$. For example, driving 1 m forward moves the robot along $x$ or along $y$ depending on its heading. The EKF linearises both functions by a first-order Taylor expansion about the current mean (Kaess, 2023f):

$$g(u_t, x_{t-1}) \approx g(u_t,\mu_{t-1}) + G_t(x_{t-1} - \mu_{t-1}),$$

$$G_t = \frac{\partial g(u_t,\mu_{t-1})}{\partial x_{t-1}},$$

$$h(x_t) \approx h(\bar\mu_t) + H_t(x_t - \bar\mu_t),$$

$$H_t = \frac{\partial h(\bar\mu_t)}{\partial x_t}.$$

It then applies the Kalman equations, with the Jacobians $G_t$ and $H_t$ in place of $A_t$ and $C_t$:

$$\bar\mu_t = g(u_t,\mu_{t-1}),\qquad \bar\Sigma_t = G_t\Sigma_{t-1}G_t^\top + R_t,$$

$$S_t = H_t\bar\Sigma_t H_t^\top + Q_t,\qquad K_t = \bar\Sigma_t H_t^\top S_t^{-1},$$
$$v_t = z_t - h(\bar\mu_t),\quad \mu_t = \bar\mu_t + K_t v_t,$$

$$\Sigma_t = (I - K_t H_t)\bar\Sigma_t. \qquad (2)$$

Kaess (2023f) stresses three properties: the EKF is efficient, it is *not* optimal, and it can diverge when the non-linearities are large compared with the uncertainty. For this paper, a fourth property matters most. The EKF represents the belief by a *single* Gaussian, so it can never hold two competing hypotheses about where the robot is. If its single guess is wrong, it has no "second opinion" to fall back on.

Angles need special care: differences and means of headings must be wrapped to the interval from $-\pi$ to $\pi$ (Kaess, 2023f). **The unscented Kalman filter (UKF)** avoids the Jacobians. Instead of linearising $g$ and $h$, it pushes a small, carefully chosen set of $2n+1$ *sigma points* through the exact non-linear functions and fits a Gaussian to the results (the *unscented transform*; Kaess, 2023f). For a state of dimension $n$ with mean $\mu$ and covariance $\Sigma$, let $L$ be a matrix square root, $L L^\top = (n+\lambda)\Sigma$ (the Cholesky factor is the usual choice), with columns $\ell_1, \dots, \ell_n$. The sigma points and their weights are

$$\chi^{[0]} = \mu, \qquad \chi^{[i]} = \mu + \ell_i, \qquad \chi^{[n+i]} = \mu - \ell_i \qquad (i = 1, \dots, n),$$

$$\lambda = \alpha^2(n+\kappa) - n, \qquad w_m^{[0]} = \frac{\lambda}{n+\lambda}, \qquad w_c^{[0]} = w_m^{[0]} + (1 - \alpha^2 + \beta), \qquad w_m^{[i]} = w_c^{[i]} = \frac{1}{2(n+\lambda)}.$$

Each point is transformed, $\psi^{[i]} = g(u_t, \chi^{[i]})$, and the prediction is recovered as a weighted mean and covariance:

$$\bar\mu_t = \sum_{i=0}^{2n} w_m^{[i]}\,\psi^{[i]}, \qquad d^{[i]} = \psi^{[i]} - \bar\mu_t, \qquad \bar\Sigma_t = \sum_{i=0}^{2n} w_c^{[i]}\,d^{[i]} d^{[i]\top} + R_t.$$

The correction works the same way. The predicted sigma points are passed through $h$, $Z^{[i]} = h(\bar\chi^{[i]})$, with weighted mean $\hat z_t$. With $e^{[i]} = Z^{[i]} - \hat z_t$ and $c^{[i]} = \bar\chi^{[i]} - \bar\mu_t$,

$$S_t = \sum_i w_c^{[i]}\,e^{[i]} e^{[i]\top} + Q_t, \qquad \Sigma^{xz}_t = \sum_i w_c^{[i]}\,c^{[i]} e^{[i]\top}, \qquad K_t = \Sigma^{xz}_t S_t^{-1},$$

$$\mu_t = \bar\mu_t + K_t(z_t - \hat z_t), \qquad \Sigma_t = \bar\Sigma_t - K_t S_t K_t^\top.$$

The lecture recommends $\kappa = 0$, $0 < \alpha \le 1$ (default 1) and $\beta = 2$, which is optimal for a Gaussian prior (Kaess, 2023f). For headings, the weighted mean must be taken on the unit circle, $\bar\theta = \operatorname{atan2}(\sum_i w^{[i]} \sin\theta^{[i]}, \sum_i w^{[i]} \cos\theta^{[i]})$, and all angle differences must be wrapped.

The lecture summarises the trade-off plainly (Kaess, 2023f). The UKF is accurate to the second order of the Taylor expansion (the EKF only to the first), it needs no Jacobians and it is only slightly slower. However, it gives **the same result as the EKF for linear models**, the differences are "often somewhat small", and it keeps the **single-Gaussian belief**. A UKF therefore cannot hold two hypotheses either.

## 2.5 The particle filter and Monte Carlo localization

Non-parametric filters make no assumption about the shape of the belief. The particle filter represents $\operatorname{Bel}(x_t)$ by $M$ weighted samples $\{x_t^{[m]}, w_t^{[m]}\}$. Each particle is one concrete guess "the robot is here" (Abello, 2023). The algorithm follows from **importance sampling**. The target distribution (the posterior) cannot be sampled directly, but the proposal (the prediction) can, and the ratio of target to proposal is exactly the measurement likelihood. One step of the algorithm has three parts:

1. **Sample from the motion model.** Each particle is moved by the odometry plus random noise: $x_t^{[m]} \sim p(x_t \mid u_t, x_{t-1}^{[m]})$, usually a Gaussian centred on the odometry with a spread that grows with the motion.
2. **Weight by the sensor model.** $w_t^{[m]} \propto p(z_t \mid x_t^{[m]}, m)$, where $m$ is the map. Particles at which the scan fits the map well receive a high weight.
3. **Resample.** $M$ new particles are drawn with probability proportional to $w_t^{[m]}$. Good guesses are copied and bad ones die out.

For a range sensor, Abello (2023) models the likelihood of one beam as a **mixture**:

- a Gaussian around the range predicted from the map and the particle;
- an exponential part for unexpected *short* readings;
- a peak at maximum range;
- a uniform part over the whole range.

This mixture is what makes particle filters tolerant of changing rooms. A beam that hits a new chair reads short. It falls into the exponential or uniform part, instead of making the likelihood zero, so a handful of unexpected beams cannot eliminate the correct particle.

Applied to localization on a known map, this is **Monte Carlo localization** (MCL; Abello, 2023). Its decisive advantage over the EKF is that it can represent **multi-modal** beliefs: several separate clusters of particles, each a different hypothesis. Starting from particles spread over the room, it can even solve *global* localization.

Abello (2023) also lists its practical failure modes:

- a stationary robot receives no new information, and repeated resampling can collapse the particle set onto one, possibly wrong, particle;
- **particle deprivation**: with too few particles, the correct hypothesis dies out;
- very precise sensor models can perform poorly.

The recommended remedies are low-variance resampling and computing the weights in the log domain.

## 2.6 Occupancy and dense 3D mapping

A map cell is a binary static state: occupied or free. Kaess (2023c) shows recursive Bayesian updating for exactly such a binary state, using the example of a door that is open or closed. Applied to one cell $m_i$ that does not change, the prediction step of (1) disappears, and the posterior after $t$ measurements is $p(m_i \mid z_{1:t}) = \eta\, p(z_t \mid m_i)\, p(m_i \mid z_{1:t-1})$. Dividing this by the same expression for $\neg m_i$ cancels $\eta$. Writing the result in log-odds, $\ell = \log\frac{p}{1-p}$, turns the product into a sum:

$$\ell_t(m_i) = \ell_{t-1}(m_i) + \log\frac{p(z_t \mid m_i)}{p(z_t \mid \neg m_i)}. \qquad (3)$$

Each measurement thus *adds* a fixed amount of evidence: a positive amount where a beam ends (a "hit") and a negative amount along the beam (a "miss", because the beam passed through free space). Mapping becomes a simple counter per cell. In practice, $\ell$ is clamped to an interval. Otherwise a cell that was occupied for a long time would need equally long to become free again when the object is removed, which is exactly the situation in a changing room.

Dense mapping with a depth camera follows the same pattern in 3D (Hansen, 2023). A pixel with a measured depth is *unprojected* to a 3D point through the camera's intrinsic parameters. The points are transformed with the current pose and fused into a discretised volume. KinectFusion, for example, stores a truncated signed distance function (SDF) per voxel and updates it with a weighted average. Hansen (2023) also describes registration (ICP, RGB-D odometry) as least-squares alignment of a new scan to a model, and notes that frame-to-frame alignment drifts, whereas frame-to-model alignment and pose graph optimisation limit that drift. The EKF localizer in Section 3.4 uses the same idea: it aligns the laser scan with the map through a distance field, the unsigned counterpart of the SDF.

## 2.7 SLAM as maximum-a-posteriori inference on a factor graph

Building the map is harder than localizing in it. While mapping, the robot knows neither its trajectory nor the map, and each depends on the other. Modern SLAM solves both jointly as one large estimation problem.

The unknowns $\Theta$ are the robot poses (and possibly landmarks). The measurements $Z$ are odometry, scan-match constraints between poses, and one prior that fixes the gauge freedom, because all other measurements are only relative (Kaess, 2023g). A **factor graph** is a bipartite graph of variable nodes and factor nodes. It encodes how the posterior factorises into local terms, each involving only a few variables (Dellaert and Kaess, 2017, pp. 11–13):

$$p(\Theta \mid Z) \;\propto\; \prod_i \phi_i(\Theta_i).$$

If the measurement noise is Gaussian, each factor has the form $\phi_i(\Theta_i) \propto \exp(-\frac12\lVert h_i(\Theta_i) - z_i\rVert^2_{\Sigma_i})$. Taking the negative logarithm turns MAP inference into **non-linear least squares** (Dellaert and Kaess, 2017, p. 19):

$$\Theta^{\mathrm{MAP}} = \arg\min_\Theta \sum_i \lVert h_i(\Theta_i) - z_i \rVert^2_{\Sigma_i}. \qquad (4)$$

Intuitively, every factor is a spring between the poses it connects. Its rest length is the measurement, and its stiffness is the inverse covariance. The solution is the configuration with the least total spring energy.

**Linearisation and whitening.** Around a linearisation point $\Theta^0$, each term is expanded as $h_i(\Theta_i^0 + \Delta_i) \approx h_i(\Theta_i^0) + H_i\Delta_i$. Multiplying each term by $\Sigma_i^{-1/2}$ ("whitening") gives $A_i = \Sigma_i^{-1/2}H_i$ and $b_i = \Sigma_i^{-1/2}(z_i - h_i(\Theta_i^0))$. This removes the units, so that metres and radians can be combined into one cost, and yields the linear problem $\hat\Delta = \arg\min_\Delta \lVert A\Delta - b\rVert_2^2$ (Dellaert and Kaess, 2017, pp. 20–21).

**Direct solution.** The normal equations $A^\top A\,\hat\Delta = A^\top b$ are solved by Cholesky factorisation of the information matrix, $\Lambda = A^\top A = R^\top R$, followed by forward substitution ($R^\top y = A^\top b$) and back substitution ($R\hat\Delta = y$). QR factorisation of $A$ is numerically more stable, but about twice as slow (Dellaert and Kaess, 2017, pp. 21–23; Kaess, 2023h).

**Sparsity.** Each factor involves only a few variables, so $A$ is sparse: each row is a factor and each column a variable. Sparse factorisation never forms the dense inverse. The variable ordering determines how much *fill-in* the factor $R$ gets. Finding the best ordering is NP-hard, but heuristics such as COLAMD work well. Kaess (2023h) gives an example from a real sequence: $R$ for 21,000 variables needs 1 MB in sparse form instead of 1.7 GB dense.

**Iterative methods.** Because the $h_i$ are non-linear, (4) is solved iteratively as $\Theta^{t+1} = \Theta^t + \Delta$ (Dellaert and Kaess, 2017, pp. 24–26; Kaess, 2023i):

- *steepest descent*, $\Delta = -\alpha\nabla g$: simple, but slow near the minimum;
- *Gauss–Newton*, $A^\top A\,\Delta = A^\top b$: nearly quadratic convergence near the minimum, but it can diverge from a poor initial guess;
- *Levenberg–Marquardt*, $(A^\top A + \lambda\,\operatorname{diag}(A^\top A))\Delta = A^\top b$: blends the two, and can be read as adding a zero-mean prior on the step;
- Powell's *dog-leg*: keeps an explicit trust region.

**PoseSLAM.** When only poses are estimated, without explicit landmarks, the graph has three kinds of factors (Dellaert and Kaess, 2017, pp. 88–92):

- a unary prior factor;
- binary odometry factors $f_t(x_t, x_{t+1})$ between consecutive poses;
- **loop-closure** factors, which link the current pose to a pose from an earlier visit of the same place.

A loop closure is the most valuable measurement in SLAM. It pulls the whole accumulated drift of the loop back into shape (Figure 2). The dense map is then produced by re-projecting all scans from the optimised poses. This is the structure of the LiDAR SLAM used in this work.

![Pose graph and its sparse information matrix](images/paper_fig_pose_graph.png)
*Figure 2: left, a pose graph for a robot that drives a loop and recognises pose x1 from x7 (red loop-closure factor). Right, the information matrix AᵀA of this graph. Odometry fills only a band around the diagonal, and the loop closure adds two off-diagonal blocks. This sparsity is what makes large SLAM problems solvable (Section 2.7).*

## 2.8 Poses on manifolds

A planar pose is not an ordinary vector. Adding two headings of 179° and 2° must give −179°, not 181°, and driving "forward" depends on the current heading. Formally, the pose lives on the Lie group $SE(2)$, which combines $\mathbb{R}^2$ with the rotation group $SO(2)$ (Kaess, 2023j; Dellaert and Kaess, 2017, pp. 88–90). Optimisation therefore works in local coordinates $\xi = (v_x, v_y, \omega)$ and maps back to the group with the exponential map, $x_0 \oplus \xi = x_0 \cdot \exp(\hat\xi)$, where

$$\hat\xi = \begin{pmatrix} 0 & -\omega & v_x \\ \omega & 0 & v_y \\ 0 & 0 & 0 \end{pmatrix}.$$

A measurement function is linearised as $h(x_0 \oplus \xi) \approx h(x_0) + H_0\,\xi$ and minimised over $\xi$. In practice, every pose increment in a filter or optimiser must be *composed* with the group operation and every angle wrapped, never simply added. The EKF localizer (Section 3.4) does both.

## 2.9 Filtering versus smoothing

SLAM is a sequential problem: new poses and measurements arrive all the time (Kaess, 2023l). There are four ways to handle the growing problem:

| Approach | What it keeps | Trade-off |
|---|---|---|
| Full smoothing (bundle adjustment in vision) | all poses | most accurate; the problem grows without bound |
| Keyframe methods | a subset of the poses | grows more slowly |
| Filtering | only the current pose | constant cost; see below |
| Fixed-lag and incremental smoothing (iSAM, iSAM2) | recent poses, updated incrementally | avoids both costs of filtering |

A filter *marginalises* out all past poses. For a Gaussian in information form, marginalising $x$ from $p(x,y)$ gives the Schur complement $\Lambda_{yy} - \Lambda_{xy}^\top\Lambda_{xx}^{-1}\Lambda_{xy}$ (Dellaert and Kaess, 2017, pp. 67–68). Marginalisation is cheap, but it has two costs (Kaess, 2023l):

1. in SLAM, it fills in the matrix and makes all landmarks fully connected;
2. linearisation errors become permanent. Past states can no longer be re-linearised, so the filter can become **inconsistent**: more confident than it should be.

Incremental smoothing updates the factorisation with Givens rotations or on the Bayes tree, and re-linearises only where needed (Kaess, 2023l; 2023m).

The localizers in this paper (AMCL and the EKF) are filters on a *fixed* map, while slam_toolbox is a smoother. The inconsistency risk of filters reappears in the results (Section 6.2).

## 2.10 Robust estimation

Least squares is very sensitive to outliers, because the cost grows with the *square* of the error: one wrong measurement can pull the whole solution away. Outliers arise for example from wrong data association. There are two remedies (Dellaert and Kaess, 2017, pp. 104–106):

- **robust error functions** such as Huber or pseudo-Huber, which grow only linearly far from the mean and so limit the pull of any single outlier;
- **explicit models** of uncertain associations, for example switchable constraints or max-mixtures.

ORB-SLAM wraps every one of its non-linear costs in such a robust kernel (McGann, 2023a). In a changing room, every beam that hits a moved object is an outlier with respect to the map. Robustness against outliers is therefore not an optional extra in this setting.

## 2.11 Visual SLAM and odometry

The planned extensions of this work build on visual methods. ORB-SLAM (McGann, 2023a) represents the map as 3D feature points with ORB descriptors, plus a set of keyframes. It runs three parallel threads:

- **tracking** estimates the camera pose for every frame by motion-only bundle adjustment;
- **local mapping** adds keyframes and runs bundle adjustment over the keyframes that share points (the co-visibility graph);
- **loop closing** recognises revisited places with a bag-of-binary-words (DBoW2), then corrects drift by pose graph optimisation over a sparser *essential graph*.

The same place recognition is used to **relocalize** after a tracking failure. This is exactly the global capability that the EKF localizer lacks.

Visual–LiDAR odometry (VLOAM) estimates motion by combining high-rate camera estimates, which are known only up to scale for a single camera, with low-rate LiDAR scans whose distortion from the robot's own motion must be corrected (McGann, 2023b). Finally, inertial and wheel measurements are integrated over time and therefore drift without external correction (Kaess, 2023k). This is why a robot needs a map-based localizer at all.

---

# 3. Approach and method

## 3.1 Overview: a two-phase workflow

The approach mirrors how a service robot is actually used (Figure 3).

**Phase 1: learning the room.** The robot is placed in the *unchanged* room and explores it, by frontier exploration or tele-operation. While it drives:

- LiDAR SLAM builds a pose graph and a 5 cm occupancy grid (Section 2.7);
- at the same time, the depth camera builds a 3D voxel map of the furniture (Section 2.6).

The two maps are merged and saved. Each map is then *scored* against the true room layout, which is known in simulation. A bad map must not silently spoil later experiments.

**Phase 2: using the map in a changed room.** The room is modified with one of four scenarios: no change, six new objects, a walking person, or a wrong initial pose. The robot then localizes on the saved map, drives a fixed three-goal tour with Nav2, and runs the change detector. Every run is evaluated against the simulator's ground truth: the true pose, the true objects and the true distance to each goal.

Separating the phases has a methodological advantage: the same map is reused for every Phase-2 run. Differences between runs then come from the scenario and the localizer, not from the map.

![Overall approach](images/paper_fig_approach.png)
*Figure 3: the two-phase approach. Phase 1 builds and scores a map of the unchanged room; Phase 2 reuses that map in a changed room and measures localization, navigation and change detection against ground truth.*

## 3.2 Platform and sensors

| Component | Model | Relevant data |
|---|---|---|
| Robot | Husarion ROSbot XL | four mecanum wheels, wheel encoders, IMU; footprint 0.33 × 0.29 m |
| LiDAR | Slamtec RPLIDAR A2M12 | 360°, range 12 m, scan plane 16.4 cm above the floor |
| Depth camera | Luxonis OAK-D (stereo) | 640 × 400 depth at 15 Hz; 72° horizontal field of view; minimum depth 0.35 m |
| Earlier depth camera | Intel RealSense D435 | used in Sections 5.1–5.3; 87° depth field of view |
| Robot computer | Nvidia Jetson Orin NX | 6–8 ARM cores |

The two sensors complement each other (Figure 4).

- **The LiDAR** sees 360° and far, but only in *one horizontal plane* 16.4 cm above the floor.
- **The depth camera** sees a 3D volume, but only in front of the robot and only up to a few metres. The project uses its points in the band from 3 cm to 1 m above the floor, which is everything the robot can collide with.

Office furniture is a worst case for the LiDAR. An office chair rests on a base *below* the plane and has its seat *above* it, so the laser hits only the central post. A table is seen as two to four thin legs. A low box is not seen at all.

![Laser plane versus furniture](images/paper_fig_laser_plane.png)
*Figure 4: side view, to scale, of what each sensor sees. The LiDAR (blue line) crosses a chair only at its post and a table only at its legs, and passes over a 10 cm box. The depth camera covers the shaded band from 3 cm to 1 m within its field of view.*

The simulated OAK-D was configured to match the camera mode used on the real robot. A stereo camera computes depth from the disparity $d$ (in pixels) between its two images, $z = fB/d$, where $f$ is the focal length and $B$ the baseline between the lenses. With $f \approx 440$ px, $B = 0.075$ m and a maximum disparity of 95 px, the minimum depth is about 0.35 m. The depth error grows with the square of the distance, $\Delta z \approx z^2\,\Delta d/(fB)$. With sub-pixel matching ($\Delta d = 1/8$ px) this is about 1.5 cm at 2 m. (These relations follow from the stereo geometry and the camera's settings, not from the course material.)

![The office with furniture as the robot sees it](images/env_office_openplan.png)
*Figure 5: the simulated open-plan office at robot height. Desks stand on side panels and chairs on single posts, so a 2D laser sees very little of them.*

## 3.3 Software architecture

Everything runs on ROS 2 Humble, with the simulator Gazebo Fortress. Figure 6 shows how the data flows. The key idea is a chain of coordinate frames:

$$T_{\text{map}\to\text{base}} = T_{\text{map}\to\text{odom}} \cdot T_{\text{odom}\to\text{base}}.$$

- **Odometry layer.** $T_{\text{odom}\to\text{base}}$ comes from an EKF that fuses the wheel odometry and the IMU. It is smooth and available at a high rate, but it drifts without bound (Section 2.11).
- **Localization layer.** $T_{\text{map}\to\text{odom}}$ is the *correction* that the localizer (AMCL or the EKF localizer) publishes. It says where the drifting odometry frame lies on the map.

Every other program uses only the product of the two. This makes localizers interchangeable: replacing AMCL by the EKF only changes who publishes $T_{\text{map}\to\text{odom}}$. That is how the comparison in Section 5.5 is set up.

![Software architecture](images/paper_fig_architecture.png)
*Figure 6: data flow from the sensors through the ROS 2 nodes to the outputs. The localizer publishes the map→odom correction, and the odometry EKF the smooth odom→base_link motion. Nav2 combines laser and camera points in its costmaps.*

**The components and their settings:**

- **Mapping (Phase 1).** slam_toolbox implements PoseSLAM (Section 2.7):
  - A new pose node is added after 0.5 m of travel or 0.5 rad of rotation.
  - Odometry-guessed edges are refined by correlative scan matching in a ±0.25 m window at 1 cm resolution.
  - A loop closure needs a chain of at least 10 scans and a fine match response of at least 0.45.
  - The graph is optimised with Levenberg–Marquardt on the sparse normal equations, solved by sparse Cholesky factorisation (Ceres solver, `SPARSE_NORMAL_CHOLESKY`, `LEVENBERG_MARQUARDT`). This is precisely the method of Section 2.7 applied to $SE(2)$ poses.
  - No robust loss function is configured (`ceres_loss_function: None`). Section 5.1 returns to this.
- **Localization (Phase 2).** AMCL is the default:
  - 200–500 particles, adapted to the current uncertainty;
  - a differential-drive motion model with noise parameters $\alpha_{1..5} = 0.2$;
  - the *likelihood-field* sensor model, with 60 beams, $\sigma_{\text{hit}} = 0.2$ m, $z_{\text{hit}} = 0.5$ and $z_{\text{rand}} = 0.5$;
  - filter updates only after 0.2 m or 0.3 rad of motion;
  - random-particle injection switched off.

  The large uniform weight $z_{\text{rand}}$ is a deliberate choice for robustness: it is the "unexpected reading" part of the mixture in Section 2.5.
- **Navigation.** Nav2 with the Smac 2D planner and the MPPI controller, on layered costmaps that contain both laser and camera points.
- **Perception and evaluation nodes written for this work (Python):**
  - depth-to-point conversion;
  - the 3D furniture mapper;
  - the map merger;
  - the change detector;
  - the EKF localizer;
  - tools that score maps, log the localization error, measure CPU load and run whole experiment series.
- **Configuration.** A script generates the simulation's settings *from the real robot's settings*. The only differences are those a slower-than-real-time simulation requires: the simulation clock and longer timing tolerances. Results therefore transfer to the real robot as directly as possible.

## 3.4 A scan-matching EKF localizer

AMCL is the standard, but its particle approximation and infrequent updates limit its precision. To have a second, fundamentally different method for comparison, an EKF localizer was written. It implements equation (2) on the state $x = (x, y, \theta)$, a column vector, and publishes the same $T_{\text{map}\to\text{odom}}$ as AMCL. Figure 7 shows its loop.

![EKF localizer loop](images/paper_fig_ekf_flow.png)
*Figure 7: one cycle of the EKF localizer: predict with odometry; when the robot has moved enough, match the scan to the map inside a search window, check the match twice (inlier fraction, χ² gate), correct, and publish.*

**Prediction.** Let $o_t$ be the odometry pose. The motion since the last step, expressed in the robot's own frame, is $u_t = o_{t-1}^{-1} \oplus o_t = (\Delta x, \Delta y, \Delta\theta)$, composed on $SE(2)$ as in Section 2.8. The motion model and its Jacobian are

$$g(u_t, x_{t-1}) = \begin{pmatrix} x + \cos\theta\,\Delta x - \sin\theta\,\Delta y \\ y + \sin\theta\,\Delta x + \cos\theta\,\Delta y \\ \operatorname{wrap}(\theta + \Delta\theta) \end{pmatrix},$$

$$G_t = \begin{pmatrix} 1 & 0 & -\sin\theta\,\Delta x - \cos\theta\,\Delta y \\ 0 & 1 & \cos\theta\,\Delta x - \sin\theta\,\Delta y \\ 0 & 0 & 1 \end{pmatrix}.$$

The third column of $G_t$ expresses the key non-linearity: an error in the heading turns into a sideways position error that grows with the distance driven.

The process noise is defined in the robot frame and rotated into the map frame with $V_\theta = \operatorname{Rot}(\theta)$, using the covariance rule of Section 2.2:

$$R_t = V_\theta\,\operatorname{diag}(\sigma_t^2, \sigma_t^2, \sigma_r^2)\,V_\theta^\top,$$

$$\sigma_t = 0.10\,d + 0.002, \qquad \sigma_r = 0.10\,|\Delta\theta| + 0.05\,d + 0.002,$$

with $d = \sqrt{\Delta x^2 + \Delta y^2}$. Uncertainty grows by 10% of the distance driven and of the angle turned, plus a small constant, analogous to AMCL's $\alpha$ parameters.

**Measurement by scan matching.** A correction is triggered after 5 cm or 0.05 rad of motion, or after 1 s.

1. *Distance field.* When the map arrives, it is converted once into a distance field $D(\cdot)$: for every cell, the Euclidean distance to the nearest occupied cell. This is the unsigned counterpart of the SDF of Section 2.6, and it makes evaluating a pose cheap.
2. *Score.* For $N = 120$ scan end points $p_k$ and a candidate pose $\xi$, the score is
   $$s(\xi) = \frac1N\sum_{k=1}^{N} \exp(-\frac{D_k^2}{2\sigma^2}),$$

   $$D_k = D(T_\xi\,p_k), \qquad \sigma = 0.05\ \mathrm{m}.$$
   A point that lies on a wall contributes 1, and a point 10 cm away contributes only 0.14. The score is thus a smooth measure of how well the scan "snaps" onto the map.
3. *Search.* The measurement is the best pose in a window, $z_t = \arg\max_{\xi \in W} s(\xi)$. It is found by a coarse grid search (5 cm, 0.025 rad) followed by a fine one (1.25 cm, 0.006 rad). The window $W$ is centred on the prediction $\bar\mu_t$ and spans $\pm 3$ standard deviations of $\bar\Sigma_t$ in $x$, $y$ and $\theta$, clipped to 0.10–0.50 m and 0.05–0.35 rad. The filter thus searches where its own uncertainty says the robot can be.
4. *Measurement model.* Because $z_t$ is itself a pose, $h(x) = x$ and $H_t = I$.
5. *Measurement noise.* Let $f$ be the inlier fraction, the share of points with $D_k < 0.10$ m. If $f < 0.45$, the match is discarded: too much of the scan does not fit, for example because a person blocks the view. Otherwise the measurement noise is $Q_t = \operatorname{diag}(r^2, r^2, 0.36\,r^2)$ with $r = 0.02/f$, so a worse fit is trusted less.

**Gated update.** The innovation is $v_t = z_t - \bar\mu_t$ (angle wrapped), with covariance $S_t = \bar\Sigma_t + Q_t$. If $v_t^\top S_t^{-1} v_t > 16.27 = \chi^2_{3,\,0.999}$ (Section 2.2), the match is rejected as an outlier. Otherwise the standard update follows: $K_t = \bar\Sigma_t S_t^{-1}$, $\mu_t = \bar\mu_t + K_t v_t$, $\Sigma_t = (I - K_t)\bar\Sigma_t$, and finally $\Sigma_t$ is re-symmetrised to remove rounding errors.

**What this design implies.** The measurement is *local*: it can only find a pose inside $W$, which is at most ±0.5 m wide. Together with the single-Gaussian belief (Section 2.4), this means that the EKF cannot recover once the true pose lies outside its window. Section 5.5 tests exactly this case, and Figure 22 illustrates why.

**A UKF variant.** To test whether the EKF's linearisation costs accuracy, a UKF version of the same localizer was also written. It inherits everything from the EKF (inputs, scan matcher, search window, noise values $R_t$ and $Q_t$, and the χ² gate) and replaces only the two filter steps with the unscented transform of Section 2.4. It uses $n = 3$, $\alpha = 1$, $\beta = 2$, $\kappa = 0$, so $\lambda = 0$, $w_m^{[0]} = 0$, $w_c^{[0]} = 2$ and all other weights are 1/6. The headings are averaged on the unit circle. One property is known in advance: because the scan matcher measures the pose itself, $h(x) = x$ is linear, and the UKF correction is then mathematically identical to the EKF correction. Any difference between the two filters can only come from the prediction. To measure that difference directly, the UKF also computes, at every step, the EKF's prediction from the same belief and logs how far apart the two are.

## 3.5 A hybrid localizer with an integrity monitor

Section 5.5 shows that the EKF and AMCL have opposite strengths, and Section 6.2 explains why: the EKF tracks precisely but keeps only one local hypothesis, while AMCL keeps many. The hybrid localizer combines them. It is the EKF of Section 3.4 with one extra check after every scan match, in which the EKF's pose competes against **second hypotheses** from other sources (Figure 8). AMCL keeps running inside Nav2 and supplies one of them; the camera relocalizer of Section 3.6 supplies another. Only the hybrid publishes $T_{\text{map}\to\text{odom}}$.

![Hybrid localizer](images/paper_fig_hybrid.png)
*Figure 8: the hybrid localizer. The EKF tracks the pose. AMCL and the camera relocalizer supply further hypotheses. After every scan match, each hypothesis is carried to the present with odometry, refined locally, and scored against the map; the EKF is reset when another hypothesis explains the scan clearly better, several times in a row. A health signal reports OK, SUSPECT or LOST.*

**Scan fit.** For a pose $\xi$, the scan fit is the inlier fraction of Section 3.4 written as a function of the pose:

$$f(\xi) = \frac1N\sum_{k=1}^{N} \mathbf{1}\big[\,D(T_\xi\,p_k) < 0.10\ \mathrm{m}\,\big].$$

It measures agreement with the **map**, not with the filter's own prediction. That is the property Section 6.2 shows the χ² gate lacks.

**Carrying a hypothesis to the present.** A hypothesis $\xi_A$ that arrived at time $s$ is moved to the current time $t$ with the odometry increment, composed on $SE(2)$ (Section 2.8):

$$\xi_A(t) = \xi_A(s) \oplus \big(o_s^{-1} \oplus o_t\big).$$

It is then refined by the same coarse-to-fine scan matcher as the EKF, in a small window of ±0.30 m and ±0.20 rad around it: $\hat\xi_A = \arg\max_{\xi \in W_A} s(\xi)$. Hypotheses older than 5 s (AMCL) or 15 s (camera) are ignored.

**Switch rule.** Let $\xi_E$ be the EKF mean. The EKF is reset to $\hat\xi_A$ when

1. the two poses differ, $\lVert \hat\xi_A - \xi_E \rVert_{xy} > 0.30$ m or their headings differ by more than 0.35 rad, **and**
2. the other hypothesis explains the scan clearly better, $f(\hat\xi_A) - f(\xi_E) \ge 0.15$,
3. in **3 consecutive checks**.

The reset sets $\mu \leftarrow \hat\xi_A$ and $\Sigma \leftarrow \operatorname{diag}(0.05^2, 0.05^2, 0.03^2)$, after which normal tracking continues.

In terms of the Bayes filter (Section 2.1), this acts like a test between two hypotheses: each one is scored by how much of the current measurement it explains. Under the mixture sensor model (Section 2.5), a beam either ends near a wall or is "unexplained", so the difference in $f$ is a simple stand-in for the difference in log-likelihood. Requiring three wins in a row accumulates the evidence of several independent scans, as the filter's repeated correction steps would. A single unlucky scan, for example one blocked by a person, therefore cannot cause a switch.

**Health signal.** The hybrid publishes its state: *OK* if $f(\xi_E) \ge 0.60$, *SUSPECT* below that, and *LOST* if $f(\xi_E) < 0.45$ for 10 checks in a row. In this study the signal is recorded only; no part of Nav2 reacts to it yet.

## 3.6 Camera relocalization with ORB features

The hybrid can only recover if some hypothesis is near the true pose. AMCL's particles are, after a wrong start (Section 6.2). After a *kidnapping*, when the robot is carried somewhere else, they are not (Section 6.4). For that case a **global** method is needed, one that does not use the current estimate at all. In the Bayes filter lecture this is the global-localization problem (Kaess, 2023c). ORB-SLAM solves it by relocalizing with its place recognition (McGann, 2023a). A reduced version of that procedure was implemented here.

**Keyframe database.** It is recorded once, after mapping, while the robot drives the tour with good localization. A keyframe is kept after every 0.4 m or 20° of motion. In each keyframe, up to 1000 ORB features are found; each has a pixel position $(u, v)$ and a 256-bit binary descriptor (McGann, 2023a). Features with a valid depth $z$ are back-projected into the map (Hansen, 2023):

$$P = T_{\text{map}\to\text{cam}}\; z\,K^{-1}\begin{pmatrix} u \\ v \\ 1 \end{pmatrix},$$

where $K$ holds the colour camera's focal lengths and image centre. The office database has 53 keyframes with 13,072 map points.

**Relocalization**, at most once per second:

1. **Which place?** Every feature of the current image votes for each keyframe that contains a feature with a Hamming distance below 50 to it. The three keyframes with the most votes (at least 15) become candidates. ORB-SLAM uses the DBoW2 bag-of-words vocabulary for this step (McGann, 2023a); with 53 keyframes, a direct comparison is fast enough.
2. **Matching.** Features are matched to the candidate keyframe's map points. A match is kept only if its best descriptor distance is below 0.8 times the second-best.
3. **Pose.** The camera pose $T$ follows from the 2D–3D matches by minimising the reprojection error over the pose alone, which is ORB-SLAM's *motion-only bundle adjustment* (McGann, 2023a):

$$\hat T = \arg\min_{T} \sum_{k \in \mathcal{I}} \big\lVert (u_k, v_k) - \pi\big(T^{-1} P_k\big) \big\rVert^2,$$

   where $\pi$ is the camera's projection (Hansen, 2023). Wrong matches are outliers that would dominate this sum (Section 2.10). The implementation therefore uses OpenCV's `solvePnPRansac`: it repeatedly solves the problem from small random subsets of matches and keeps the solution that the most matches agree with to within 4 pixels (the inlier set $\mathcal{I}$). At least 30 inliers are required.
4. **Plausibility.** The camera must lie at its mounting height (±0.15 m) and be almost level (roll and pitch below 10°). Otherwise the pose is discarded.

The resulting robot pose is passed to the hybrid as a further hypothesis and goes through exactly the same scan-fit test as AMCL's. A wrong camera pose can therefore only take over if the laser scan agrees with it.

**Texture.** ORB needs corners. The original simulated office has one-colour walls and floor, on which ORB finds almost nothing. A textured copy of the office was therefore generated, with 42 different "posters" on the walls and one large patterned floor texture. The posters are visual only; the laser sees exactly the same geometry as before (Figure 9).

![Camera view with ORB features](images/orb_camera_view.png)
*Figure 9: one camera frame in the textured office. Top: the colour image (shown in grey) with the detected ORB features (red circles), most of them on the posters. Bottom: the depth image of the same view (blue near, yellow and red far), which gives the features their 3D position.*

## 3.7 Depth fusion and change detection

**From pixels to a furniture map.**

1. Each depth pixel is unprojected to a 3D point and transformed into the map frame, $p_{\text{map}} = T_{\text{map}\to\text{base}}\,T_{\text{base}\to\text{cam}}\,p_{\text{cam}}$ (Section 2.6).
2. The furniture mapper keeps a 5 cm voxel grid between 3 cm and 1 m above the floor. Each voxel holds a log-odds value, updated by equation (3):
   - +0.85 for a voxel in which a point lands;
   - −0.40 for every voxel the ray passes through on its way;
   - values clamped to $[-2.0, 3.5]$; a voxel counts as occupied above 1.2.
3. Working in 3D matters. A ray that passes *under* a table clears the floor voxels below it, but leaves the table top occupied, so a table appears as its full footprint instead of four dots.
4. Finally, a floor cell is marked occupied if any voxel in its column is occupied. The result is merged with the LiDAR grid by a cell-wise OR.

**The change detector** compares live measurements with the saved map:

1. *New points.* Laser end points, and camera points that pass a floor filter (at least 6 cm high, at most 2 m away, seen in 2 of 3 frames), are placed in the map. A point counts as *new* if it lies more than 0.40 m from any mapped obstacle.
2. *Clustering.* New points are clustered by single linkage at 0.45 m.
3. *Tracking.* Clusters are matched to existing tracks within 0.6 m.
4. *Classification.* After 2 s, a track is labelled *moving* if its mean speed exceeds 0.2 m/s *and* its net displacement exceeds 0.6 m. Requiring both conditions prevents a noisy but static object from being called moving.

The 0.40 m threshold is a compromise. It must be larger than the localization error, otherwise real walls look "new", but small enough to catch objects placed next to furniture. This couples change detection directly to localization quality (Section 5.2).

## 3.8 Environments and scenarios

Two rooms were built for this study, both deliberately hard for a 2D laser.

**Office (14 × 10 m):**

- an open-plan area with 14 desks standing on side panels;
- office chairs whose bases lie below the laser plane;
- a meeting room with a table on thin legs;
- a kitchenette, a print room and a manager's office.

**Laboratory (12 × 9 m):**

- benches on thin legs;
- stools whose bases are 3 cm high;
- a fenced robot cell;
- open shelving.

**Scenarios after mapping:**

| Scenario | What changes | What it tests |
|---|---|---|
| Unchanged | nothing | baseline accuracy |
| New objects | two chairs, a box, a bin, a side table and a 10 cm low box, none of them in the map | static changes, including one the laser cannot see |
| Walking person | a person walks 8 m back and forth at 0.4 m/s across the robot's path | dynamic change |
| Wrong start | the filter is told the robot is 1.0 m from its true position, with the usual initial uncertainty σ = 0.5 m | recovery from a wrong belief |
| Random objects | six objects (two chairs, a box, a bin, the low box and a side table) at random free places, at least 1 m from the start, the goals and each other; run $n$ uses random seed $n$, so every localizer sees the same scenes | static changes without a hand-picked layout |
| Wrong start B / C | as *wrong start*, but 1.0 m off on the other side (B), or 1.5 m off, i.e. 3σ (C) | how far recovery reaches |
| Kidnapped | 60 s into the tour, the robot is moved back to the start in the simulator, without informing the localizer | recovery when no hypothesis is near the truth |

![The office with objects added after mapping](images/env_office_topdown_test_objects.png)
*Figure 10: the simulated office from above, with the objects added after mapping and the walking person's path.*

## 3.9 Ground truth, metrics and protocol

The simulator knows the true pose $p_t$. The localization error is $e_t = \lVert \hat p_t - p_t \rVert$, where $\hat p_t$ comes from $T_{\text{map}\to\text{base}}$; the heading error is computed with the angle wrapped. For each run, the following are reported:

- the mean, median, RMSE, 95th percentile and maximum of $e_t$;
- the share of time with $e_t > 0.30$ m, a practical "lost" threshold for a 0.33 m robot;
- the number of goals *really* reached, defined as a true distance to the goal of at most 0.30 m. This is deliberately independent of what Nav2 reports (see Section 4).

**Map quality** is scored against the true outlines of the walls and furniture:

- *correctness*: the share of mapped occupied cells within 5 cm or 10 cm of a true outline;
- *furniture coverage*: the share of each furniture footprint's outline that has a mapped obstacle within 5 cm.

**Comparison protocol.** The AMCL-versus-EKF comparison is a full factorial design:

- 4 scenarios × 2 localizers × 2 runs = 16 runs;
- each run starts the navigation stack from scratch;
- the same map, the same three-goal tour and a 180 s timeout per goal;
- a script restarts a run automatically if the stack fails to start or the robot never moves.

**Extended protocol.** The hybrid localizer and the camera relocalizer were evaluated in two further batches, with 4 runs per cell instead of 2:

- *batch A*, plain office: AMCL, EKF and hybrid × 7 scenarios (unchanged, random objects, walking person, the three wrong starts, kidnapped) × 4 runs = 84 runs;
- *batch B*, textured office: hybrid with and without the camera × 3 scenarios (unchanged, wrong start C, kidnapped) × 4 runs = 24 runs.

In batch A, 10 of 118 start attempts timed out and were retried automatically. One AMCL wrong-start run failed twice and is missing, so 83 of 84 runs are reported.

Two runs with an invalid wrong-start pose were discarded and repeated. That pose was 5 cm from a desk, so Nav2 refused to plan and the robot never moved. The pose was sampled about every 5 s, because querying the simulator is slow; this rate was the same for both localizers.

---

# 4. Challenges encountered

Most of the effort in this project did not go into the algorithms themselves, but into making experiments with them *trustworthy*. This section summarises the main challenges at a high level, because each of them would also appear on a real robot, and several of them are results in their own right. The detailed problem list (37 entries) is kept in the project's work log.

| # | Challenge | Why it matters | How it was handled | Status |
|---|---|---|---|---|
| C1 | **Simulation must represent the real robot** | Results on a different robot model, sensor or configuration would not transfer | Simulation settings are generated from the real robot's settings; same ROSbot XL model, LiDAR, camera mode and Nav2 parameters | Done; real-robot validation pending |
| C2 | **Timing and computing load** | With heavy camera processing, the map→odom transform reached Nav2 tens of seconds late; the robot stopped or failed goals | Camera reduced from 1280×720 at 30 Hz (≈ 88 MB/s) to 640×400 at 15 Hz; one thread per Python node; laser-only obstacle avoidance while mapping; CPU measured per component | Worked around; root cause open |
| C3 | **Sensor blind spots** | Obstacles below the laser plane or below the camera's floor filter are invisible, so the robot collides, slips and gets lost (Figure 16) | Depth camera added to the costmaps; camera range and field of view chosen deliberately; failure path analysed | Partly solved; 3 cm stool bases still invisible |
| C4 | **False detections from perception** | The floor appears "raised" when the robot tips while braking: a tilt δ makes the floor at distance D appear at height D·tan δ, i.e. 7 cm at 2 m for δ = 2° (geometry). Localization errors make walls look new | Floor filter (≥ 6 cm, ≤ 2 m, seen in 2 of 3 frames): from 61 to 21 reports, all real; analysis of the coupling to localization | Solved for the floor; coupling open |
| C5 | **Map quality varies between runs** | One of four office maps came out bent (Figure 13); every later result would inherit the error | Every map is scored before use; the comparison uses one fixed, scored map | Guarded against; cause open |
| C6 | **Nav2's "success" cannot be trusted** | Nav2 reported goals as reached when the robot had not moved, or was 1.4 m away | Every goal is checked against the true pose; "goals really reached" is a separate metric | Solved by method |
| C7 | **Experiment automation and validity** | Leftover processes, two simulator clocks, wrong world offsets and an invalid test pose all produced wrong numbers that *looked* plausible | One start/stop script; automatic retries; invalid runs kept but marked `INVALID` and excluded; sanity checks (e.g. a constant 3.1 m error revealed a wrong world) | Solved |
| C8 | **Real-robot deployment** | In the robot's containers the laser was running, but no data reached other programs, because the middleware used shared memory that the containers do not share | Shared memory namespace and a UDP-only middleware profile for all containers and the laptop | Fixed, not yet tested on the robot |
| C9 | **Gap between theory and implementation** | The EKF's measurement covariance is heuristic; AMCL runs a differential-drive model on a mecanum robot; many thresholds were chosen by experience | Parameters documented; their influence discussed as a limitation (Section 6.5) | Open |
| C10 | **Camera relocalization depends on the scene and on plumbing** | Untextured simulated walls gave about 23 usable features per image and only 2 keyframes per tour; the colour calibration was not bridged; the pose at the exact image time could not be looked up | Textured walls and floor, the calibration topic added to the bridge, the newest pose used instead (about 266 features and 53 keyframes afterwards) | Works in simulation; texture of real rooms untested |
| C11 | **Navigation failures blur the localization comparison** | In the changing-room tests, 6–10 of 36 goals per method were missed although the localization error was below 0.30 m (Nav2 timeouts and aborts) | Missed goals counted separately as "lost" or "localized"; error statistics do not depend on goal success | Open |

Three lessons generalise beyond this project.

- **Measure the truth, not the reports.** Nav2's goal status, a plausible-looking map or a small filter covariance all turned out to be unreliable indicators. Only comparison against ground truth revealed the real behaviour.
- **System effects are as important as algorithms.** Late data (C2) and invisible obstacles (C3) caused larger failures than any difference between localization methods.
- **One change at a time.** Early in the project, several fixes were made at once, and some failures were caused by untested helper scripts. Later experiments therefore changed one factor per run series and repeated each condition.

---

# 5. Results

## 5.1 Map quality: what the LiDAR sees and what it misses (Q1, Q2)

**Judged by what a laser can observe**, LiDAR SLAM is very accurate:

- 99.4% of the mapped cells in the office lie within 10 cm of a true wall;
- the laboratory map reaches 99.9%;
- all 8 navigation trips in the unchanged office succeeded.

**Judged by what the robot can *collide with*** (the 3 cm – 1 m band), the picture changes completely (Table 1 and Figures 11–12).

*Table 1: furniture coverage of the office map.*

| Furniture (office) | LiDAR map | LiDAR + depth map |
|---|---|---|
| Chairs | 0.0% | 68.8% |
| Meeting table | 1.2% | 86.9% |
| Desks | 42.8% | 82.9% |
| **All furniture** | **26.3%** | **72.9%** |
| Mapped cells correct (≤ 10 cm) | 99.9% | 99.9% |

In the laboratory, coverage rose from 37% to 81%, and the stools went from 0% to 93%. The reason is the geometry of Figure 4: the laser plane passes below the seats and table tops and above the chair bases. Importantly, the camera layer added coverage *without* adding wrong obstacles: correctness stayed at 99.9%. **A map can be geometrically almost perfect and still miss three quarters of what the robot can hit.**

![Laser map versus full furniture footprint](images/e0_lidar_map_vs_full_footprint.png)
*Figure 11: the LiDAR map compared with everything the robot can hit. Blue marks real furniture that is missing from the map.*

![Coverage per furniture type](images/e1_furniture_coverage_chart.png)
*Figure 12: share of each furniture type present in the map, LiDAR only versus LiDAR + depth.*

**Repeatability.** The office was mapped four times with identical settings.

- Three maps had 86–88% of their walls within 5 cm of the truth.
- In the fourth, part of the office was rotated by a few degrees, which left doubled walls (74% within 5 cm; Figure 13).

This is consistent with one wrong scan-match edge in the pose graph. Without a robust kernel (Section 2.10), least squares (4) cannot reject it, and distributes its error over the map instead. Maps therefore have to be scored before they are used.

![Three office maps](images/office_map_three_runs.png)
*Figure 13: office maps from three runs with identical settings. The middle one is bent.*

## 5.2 Detecting changes (Q3)

*Table 2: detection of the six objects added after mapping, on three different maps (RealSense D435).*

| Map | Objects found | Position error | Reports | False alarms |
|---|---|---|---|---|
| Run 1 | 6 of 6 | 0.15–0.58 m | 8 | 0 |
| Run 3 | 6 of 6 | 0.07–0.29 m | 13 | 1 |
| Run 4 | 6 of 6 | 0.07–0.32 m | 13 | 5 |

**Static objects.** All six objects were found on every map.

- The 10 cm box, invisible to the laser, was found every time through the camera.
- The side table on thin legs appeared as several separate reports, one per leg, because only the legs reach into the measured band.
- False alarms appeared next to real furniture that the particular map had captured less completely. Their number depends on how complete the map's furniture layer is.

After the change to the OAK-D camera, the same test found 6 of 6 objects with 9 reports and no false alarm (Figure 14). The low box, however, was observed far less often: 34 observations against 330–1,200 for the other objects. This is consistent with the OAK-D's narrower field of view (72° instead of 87°) and its 0.35 m minimum depth, which keep low objects near the robot in view for a shorter time.

![Detections with the OAK-D](images/oakd_detect_rviz.png)
*Figure 14: RViz at the end of an OAK-D tour: the camera's obstacle points (red) and the objects detected as new (orange).*

**Moving objects.** The walking person was always classified as *moving*, never as static. While the robot drove its tour, the person was detected in 11 of 14 samples, with a mean position error of about 0.5 m. The misses occurred where desks hid the person. The main weakness is identity: each time the person left the field of view and came back, a new track started, so one person was counted as 3–4 objects.

**Coupling to localization.** In one demonstration run, the detector produced about 25 false alarms along walls while the localization error reached 0.31 m. That is close to the 0.40 m threshold that separates "new" from "mapped". A repeat of the same run with better localization gave 1 false alarm. **The detector is only as good as the localization it relies on.**

## 5.3 A localization failure caused by an unseen obstacle (Q4)

**Changes that the laser *did* see** were harmless for localization. With moved chairs and the walking person, the error at the goals stayed mostly within 0.05–0.26 m.

**An obstacle it did *not* see** was a different matter. With LiDAR-only obstacle avoidance, the robot drove onto the 10 cm box, which lies below the scan plane, and got stuck. Its wheels kept turning, so the odometry reported motion that did not happen. AMCL moved every particle by this false motion, and the estimate drifted **4.5 m** from the truth. In a repeated run, it went from 1.5 m to 3 m in 36 s. Once the estimate is that far off, the scan fits the map at no particle, and with random-particle injection switched off, AMCL cannot recover.

With the camera points added to obstacle avoidance, the robot saw the box and drove around it. The error after every trip stayed at **0.03–0.10 m** (Figure 17).

Figure 16 summarises this causal chain. It shows where the existing fix and the planned fixes break it.

![Robot stuck on the low box, localization lost](images/n3_repro_rviz_amcl_drifted.png)
*Figure 15: the moment of failure in RViz. The laser points (red) no longer match the map: the estimate is about 3 m wrong.*

![Failure chain](images/paper_fig_failure_chain.png)
*Figure 16: the observed failure path. A change that the laser cannot see acts through the motion model. The depth camera breaks the chain at its start; slip detection and an integrity monitor are planned to break it further along.*

![Error with and without camera](images/n3_vs_n4_localization_error.png)
*Figure 17: localization error after each trip, with LiDAR-only obstacle avoidance and with the depth camera added.*

## 5.4 Computational load (Q5)

CPU use was measured per component for 90 s of mapping and 90 s of navigation. Because the simulation ran at only 0.37–0.43 × real time, the programs received less data per second than on the real robot. The measurements were therefore scaled up by the real-time factor, which gives a rough upper estimate (Table 3).

*Table 3: estimated CPU load at real speed.*

| | Measured in simulation | Estimated at real speed |
|---|---|---|
| Robot side, mapping | 2.4 laptop cores | ≈ 5.5 laptop cores |
| Robot side, navigation | 1.7 laptop cores | ≈ 4.5 laptop cores |
| Laptop side | 0.9–2.0 cores | ≈ 2.5–4.6 cores (of 20) |

Nav2's controller and costmaps, and the camera processing, dominate; slam_toolbox itself is cheap. Assuming a Jetson core is 2–3 times slower than a laptop core (a rule of thumb, not a measurement), the robot side would need more than the 6–8 cores it has. That would produce exactly the late transforms of challenge C2. The estimate still has to be confirmed on the real robot.

![CPU load per component](images/cpu_load.png)
*Figure 18: CPU load of each part of the system (100 = one laptop core). Blue: robot side; orange: laptop; grey: simulation only.*

## 5.5 AMCL versus the scan-matching EKF and UKF (Q6)

*Table 4: localization error over the whole tour (2 runs per cell, about 40 samples per run). The UKF runs were made on a later day with the same script, map and tour.*

| Scenario | Localizer | Mean | 95th pct. | Max | Time > 0.30 m | Goals reached |
|---|---|---|---|---|---|---|
| Unchanged | AMCL | 0.145 m | 0.24 m | 0.33 m | 2% | 5 of 6 |
| | EKF | **0.072 m** | **0.12 m** | 0.15 m | 0% | **6 of 6** |
| | UKF | 0.073 m | 0.12 m | 0.13 m | 0% | **6 of 6** |
| 6 new objects | AMCL | 0.156 m | 0.43 m | 0.59 m | 9% | 5 of 6 |
| | EKF | **0.074 m** | **0.13 m** | 0.14 m | 0% | **6 of 6** |
| | UKF | 0.100 m ² | 0.24 m | 0.36 m | 4% | 5 of 6 ² |
| Walking person | AMCL | 0.125 m | 0.22 m | 0.24 m | 0% | 6 of 6 |
| | EKF | **0.056 m** | **0.10 m** | 0.14 m | 0% | 3 of 6 ¹ |
| | UKF | 0.066 m | 0.11 m | 0.12 m | 0% | **6 of 6** |
| Wrong start (1.0 m) | AMCL | **0.233 m** | 0.87 m | 0.97 m | 23% | **4 of 6** |
| | EKF | 1.423 m | 1.54 m | 1.63 m | 100% | 0 of 6 |
| | UKF | 1.414 m | 1.56 m | 1.63 m | 100% | 0 of 6 |

¹ In one run the person blocked the robot's path and Nav2 aborted. The localization error at that moment was 0.03–0.04 m, so this was a navigation failure, not a localization failure.

² In one run the robot became stuck next to one of the new objects for about 90 s. While it stood there, about 50 scan matches were rejected and the error stayed at 0.24–0.36 m, until the robot moved free and the error fell back to 0.03 m. The other run had a mean of 0.072 m and a maximum of 0.14 m, the same as the EKF.

The mean heading error was 1.4–3.4° for all three methods.

![AMCL vs EKF vs UKF error over time](images/loc_compare_errors_ukf.png)
*Figure 19: localization error over time in the four scenarios (blue: AMCL; orange: EKF; green: UKF; thick line: run 1; thin line: run 2; dashed line: 0.30 m).*

**Main findings.**

- **Known initial pose.** In all three scenarios with a known start, the EKF's mean error was about half that of AMCL, and its 95th percentile was about half as well. New objects and the walking person changed neither method noticeably, which confirms the robustness of the mixture-type sensor models. The worst AMCL episode was 0.59 m for about 50 s, with the new objects present.
- **Wrong initial pose.** The two methods behaved in opposite ways. AMCL's error fell below 0.30 m within 30–70 s of driving (Figure 19, bottom panel). The EKF stayed about 1.4 m off for the whole tour.
- **Silent failure.** In one of the EKF wrong-start runs, Nav2 reported all three goals as reached, while the robot was 1.4 m from each of them.
- **The UKF behaved like the EKF.** In every scenario where neither robot got stuck, its error was the same as the EKF's to within 0.01 m, and in the wrong-start test it failed in exactly the same way (1.41 m against 1.42 m). Over 9,185 prediction steps, its predicted mean differed from the EKF's by 0.001 mm on average and 0.043 mm at most, and its predicted covariance by less than 0.005%. Section 6.2 explains why.
- **Computation.** The Python EKF used 0.73 of one core on average (peak 1.33) and the UKF 0.76 (peak 1.26). Most of this is the scan matcher's grid search, which both share; the 7 sigma points add almost nothing. AMCL runs inside the Nav2 process, so its own share could not be separated.

## 5.6 The hybrid localizer and camera relocalization (Q7)

**Batch A: plain office, AMCL versus EKF versus hybrid.** Table 5 gives the mean error, the 95th percentile and the goals really reached, over 4 runs per cell (83 runs in total; Figure 20).

*Table 5: batch A, mean position error / 95th percentile / goals really reached, 4 runs per cell (AMCL wrong start: 3 runs).*

| Scenario | AMCL | EKF | Hybrid |
|---|---|---|---|
| Unchanged | 0.12 m / 0.25 m / 7 of 12 | **0.06 m** / 0.11 m / 6 of 12 | 0.07 m / 0.12 m / **9 of 12** |
| Random objects | 0.16 m / 0.28 m / 7 of 12 | 1.40 m ¹ / 9.41 m / 9 of 12 | **0.07 m / 0.12 m / 10 of 12** |
| Walking person | 0.13 m / 0.24 m / 10 of 12 | 0.06 m / 0.10 m / 9 of 12 | **0.06 m / 0.10 m / 10 of 12** |
| Wrong start (1.0 m) | **0.18 m** / 0.77 m / 5 of 9 | 1.41 m / 1.53 m / 0 of 12 | 0.22 m / 1.36 m / **12 of 12** |
| Wrong start B (1.0 m, other side) | 0.25 m / 0.98 m / **11 of 12** | 1.37 m / 1.48 m / 2 of 12 | **0.21 m** / 1.45 m / 9 of 12 |
| Wrong start C (1.5 m) | 0.86 m / 3.77 m / 8 of 12 | 1.41 m / 1.56 m / 0 of 12 | **0.38 m / 1.44 m / 9 of 12** |
| Kidnapped | 5.44 m / 9.64 m / 0 of 12 | 4.70 m / 6.54 m / 3 of 12 | 4.01 m / 8.53 m / 3 of 12 |

¹ One run alone: the robot was pushed against one of the new objects and stuck, its wheels kept turning, and the EKF's estimate slid 9.4 m away. Without that run the EKF's mean was 0.08 m.

*Table 6: time until the error stays below 0.30 m after a wrong start, per run.*

| Wrong start | AMCL | Hybrid |
|---|---|---|
| 1.0 m | 32, 38, 43 s | 16, 32, 32, 37 s |
| 1.0 m, other side | 36, 36, 42, 45 s | 28, 29, 33, 38 s |
| 1.5 m | 42, 53, 97 s; one run never ² | 32, 46, 58, 74 s |

² AMCL converged on a wrong position, up to 3.8 m from the truth, and stayed there for the rest of the tour.

**Batch B: textured office, hybrid with and without the camera** (Table 7, Figure 21).

*Table 7: batch B, mean position error / goals really reached / recovery time, 4 runs per cell.*

| Scenario | Hybrid | Hybrid + camera |
|---|---|---|
| Unchanged | 0.08 m / 9 of 12 | **0.06 m / 11 of 12** |
| Wrong start C (1.5 m) | 0.44 m / 8 of 12 / 48–89 s | **0.12 m / 11 of 12 / 6–18 s** |
| Kidnapped | 5.60 m / 2 of 12 / never | **0.17 m / 9 of 12 / 8–9 s** ³ |

³ In the fourth run, the error was already back below 0.30 m at the first sample after the kidnapping, i.e. within about 10 s.

![Batch A error over time](images/loc_batch_A_errors.png)
*Figure 20: position error over time in batch A (blue: AMCL; orange: EKF; purple: hybrid; thick line: run 1; thin lines: runs 2–4; dashed: 0.30 m).*

![Batch B error over time](images/loc_batch_B_errors.png)
*Figure 21: position error over time in batch B, textured office (purple: hybrid; red: hybrid with camera relocalization).*

**Main findings.**

- **The hybrid combined both strengths.** With a known start it was as precise as the EKF (0.06–0.07 m, against 0.12–0.16 m for AMCL). After a wrong start it recovered in all 12 runs, slightly faster than AMCL (Table 6). With 1.5 m of initial error, one AMCL run converged on the wrong place; the hybrid recovered in all four.
- **It also caught wheel slip.** In the random scene where the EKF drifted 9.4 m, the hybrid stayed at 0.07 m: the scan fit of the drifting EKF fell, AMCL's pose explained the scan better, and the hybrid switched three times.
- **It reached the most goals** in the changing-room scenarios: 29 of 36, against 24 for AMCL and 24 for the EKF. Of the goals missed while the error was below 0.30 m, AMCL had 10, the EKF 8 and the hybrid 6; these are navigation failures (challenge C11).
- **No laser-based method survived the kidnapping.** AMCL, the EKF and the hybrid all stayed 4–5.5 m off on average.
- **The camera solved the kidnapping.** With camera relocalization, the hybrid found itself in all four kidnapped runs within about 10 s, and it reduced the recovery time after a 1.5 m wrong start from 48–89 s to 6–18 s. In the unchanged room it did no harm (0.06 m, 11 of 12 goals).
- **Switches in the unchanged room.** The hybrid also switched 7 times in 4 unchanged runs. All switches happened while the robot turned on the spot in the two small rooms, where the EKF's heading fell 45–70° behind and its scan fit dropped to 0.22–0.35. The other hypothesis, at nearly the same position but with the correct heading, fitted at 0.98–1.00, so these switches corrected real errors. One switch, in batch B, went wrong: it set the heading 69° off while the robot stood still, and the hybrid then reported LOST for the remaining 4 minutes of the run.
- **Computation.** The hybrid localizer used 0.52 of one core, against 0.50 for the EKF, so the check costs almost nothing. The camera relocalizer added 0.88 of one core (peak 1.14) and 296 MB.

---

# 6. Discussion

## 6.1 Why the EKF is more precise when the start is known

Three properties of the two implementations, each visible in the theory, favour the EKF:

1. **A sharper measurement model.** The EKF scores the scan with $\sigma = 0.05$ m. AMCL's likelihood field uses $\sigma_{\text{hit}} = 0.2$ m, with a large uniform component ($z_{\text{rand}} = 0.5$). A broad likelihood is robust against unexpected beams (Section 2.5), but it locates the pose less sharply: many nearby poses explain the scan almost equally well.
2. **More frequent corrections.** The EKF corrects after every 5 cm, whereas AMCL updates only after 0.2 m or 0.3 rad. Between corrections, the estimate follows the drifting odometry (Section 2.11), so a longer interval means a larger error before the next correction.
3. **No sampling error.** The EKF's mean is computed in closed form, whereas AMCL's estimate is the average of 200–500 random samples, which adds Monte Carlo noise.

These are hypotheses: they are consistent with the data, but each factor has not yet been isolated in a dedicated experiment. A natural follow-up is to run AMCL with the EKF's update interval and a narrower $\sigma_{\text{hit}}$.

## 6.2 Why only AMCL recovers from a wrong start

The result follows directly from Sections 2.4, 2.5 and 3.4, and Figure 22 makes it visible.

- **AMCL.** It initialises its particles by sampling from the initial Gaussian with $\sigma = 0.5$ m. The true pose lies 1.0 m away, i.e. at 2σ, so a small number of particles happen to start near it. In the illustration, 13 of 500 are within 0.3 m. As soon as the robot moves and the laser sees walls, the sensor model gives these particles by far the highest weights, and resampling multiplies them. The multi-modal representation kept the true hypothesis alive until the evidence arrived.
- **EKF.** Its belief is a single Gaussian centred on the wrong pose, and its measurement is the best match inside a window of at most ±0.5 m around that pose. The true pose is *never evaluated*. A wall pattern near the wrong pose matches well enough to pass the inlier test. Because the filter is matching around its own guess, the innovation stays small, so the χ² gate accepts the match.

**The gate checks consistency with the filter's own belief, not with the world, so a confidently wrong filter passes its own test.** This is the inconsistency risk of filtering described by Kaess (2023l), in its most practical form. It also explains the silent failure. Nav2 trusts the localizer completely, so when the localizer is consistently wrong, Nav2 "reaches" goals at the wrong place.

![Wrong start: particles versus EKF window](images/paper_fig_wrong_start.png)
*Figure 22: the wrong-start scenario with the experiment's numbers. Left: AMCL's particles, sampled around the pose it was told; a few lie near the true pose (green circle) and win once the robot moves. Right: the EKF's single Gaussian and its ±0.5 m search window, which does not contain the true pose. Illustration; the particles were sampled for this figure.*

**Would a better Gaussian filter help? The UKF result.** The UKF tests the other possible weakness of the EKF, its linearisation. In this localizer the linearisation turned out to cost nothing, for two reasons that follow from the theory:

1. The measurement model $h(x) = x$ is linear, so the UKF correction *is* the EKF correction (Section 3.4).
2. The prediction is non-linear only through the heading (third column of $G_t$, Section 3.4). Its linearisation error grows with the product of the heading uncertainty and the distance driven in one step. Here the filter predicts at every laser scan, so each step covers only a few centimetres, and the corrections keep the heading uncertainty at about 1° (σ). The sigma points then stay so close together that the motion is almost linear between them.

Figure 23 shows the same motion model in a case where the difference does matter. With a heading uncertainty of 3°, the EKF's and the UKF's predictions after 1 m are indistinguishable. With 29°, the true spread of poses is a curved "banana". The EKF still predicts a mean at $x = 1.00$ m, while the UKF and a Monte Carlo reference both give 0.88 m. This is the textbook case for the UKF (Kaess, 2023f), but it only arises when the heading is very uncertain, i.e. when the robot is already badly lost.

In the wrong-start test the UKF failed exactly like the EKF, as expected. Both filters still represent the belief by one Gaussian and search only inside the same local window. A more accurate Gaussian does not help when the *number* of hypotheses is the problem. The experiment therefore isolates the cause of the wrong-start failure: it is the single-Gaussian belief together with the local measurement, not the linearisation.

![EKF vs UKF prediction](images/ukf_vs_ekf_banana.png)
*Figure 23: predicting 1 m of straight driving from an uncertain heading with the localizer's motion model. Grey: 3000 sampled outcomes (the true spread). Orange: the EKF's Gaussian; green, dashed: the UKF's Gaussian from 7 sigma points (crosses). Ellipses show 2σ in position. Left: heading σ = 3°, both agree. Right: heading σ = 29°, only the UKF moves its mean towards the true mean.*

## 6.3 What the results mean for the research question

The research question assumes that localization suffers because *the scan differs from the map*. The experiments show three distinct paths by which a changing environment affects localization:

1. **Changes the laser sees** affect only a small share of the beams. The mixture sensor model absorbs them (Section 2.5), and both filters stayed accurate (Table 4, *new objects* and *walking person*). This path turned out to be the least dangerous.
2. **Changes the laser cannot see** were far more harmful, but they acted through the **motion model**. A collision caused wheel slip, so the controls no longer described the true motion, a direct violation of the Bayes filter's model assumptions (Section 2.1). The filter then faithfully followed a wrong prediction (Figure 16). Better perception, the depth camera, removed this path *without being used for localization at all*.
3. **System effects**, above all stale transforms under computational load, broke navigation even when the estimator itself was correct.

Improving robustness therefore requires work at three levels:

- **perception**, so that the robot does not collide in the first place;
- **estimation**, with robust, multi-hypothesis methods that monitor themselves;
- **system**, with bounded computational load and checks on the age of the data.

## 6.4 The hybrid localizer: why it works and where it stops

The two filters have complementary strengths. Section 3.5 turned this into a **hybrid localizer**: the EKF for precise *tracking*, AMCL and the camera to *find* the robot, and an **integrity monitor** that decides between them. Section 5.6 shows that it works. The theory explains both why it works and where it stops.

**Why it works.** The monitor compares each hypothesis with the **map**, through the scan fit $f$, and not with the EKF's own prediction. Section 6.2 shows that the χ² gate cannot detect a confidently wrong filter, because it measures only self-consistency. The scan fit has no such blind spot. When the EKF was wrong after a wrong start, or drifting because of wheel slip, its fit fell, and a hypothesis that explained the scan better took over. The two batches contained 12 wrong starts and one wheel-slip episode, and the hybrid recovered from all of them. The cost is small: one extra local scan match per hypothesis.

**Where it stops: the hypotheses must come from somewhere.** The monitor can only choose among the hypotheses it is given. After a wrong start, AMCL supplies a good one, because its initial particles are spread with σ = 0.5 m and a few of them lie near the true pose (Section 6.2). After the kidnapping, AMCL had long converged on the old position. The particle filter lecture names this effect **particle deprivation**: once the correct particles have died out, the filter cannot recover (Abello, 2023). AMCL can counteract it by adding random particles when the measurement likelihood drops, but that option was off in this study (Appendix A), as it is in Nav2's default settings. So in the kidnapping no hypothesis was near the truth, and all three laser methods stayed lost.

**Camera relocalization closes the gap.** The ORB relocalizer does not use the current estimate at all: it recognises the place from the image alone, which is the global-localization capability of ORB-SLAM (McGann, 2023a). It also needs no motion: AMCL needs the robot to drive before its particles separate, whereas one image is enough for the camera. This is why recovery after a 1.5 m wrong start fell from 48–89 s to 6–18 s. Because each camera pose must also pass the laser scan-fit test, a wrong place recognition cannot take over unless the laser agrees.

**Remaining weaknesses.**

- **Turning on the spot.** In the small rooms, the EKF's heading fell 45–70° behind while the robot turned in place. The hybrid corrected this every time, but these corrections are repairs of an EKF weakness that the EKF itself should avoid, for example with a wider heading search window while turning.
- **A wrong switch with no way back.** Once, the last switch set a wrong heading while the robot stood still. AMCL only updates while the robot moves, and the camera found no confident match, so no better hypothesis came. The health signal reported LOST correctly, but no part of the system reacted. A natural reaction is a short rotation on the spot to collect new evidence, or stopping navigation.
- **Navigation failures.** 6–10 of 36 goals per method were missed although the robot was localized (challenge C11). The localizer is not the limiting factor in those runs.

Further signals for the monitor remain open: the age of $T_{\text{map}\to\text{odom}}$, and disagreement between wheel odometry and IMU or visual odometry, which would reveal slip directly (Figure 16). On the mapping side, robust kernels in the pose graph (Section 2.10) are a direct candidate against bent maps like the one in Figure 13.

## 6.5 Limitations and threats to validity

- **Simulation only.** The simulated depth noise is simpler than real stereo noise, there are no reflective or transparent surfaces, and the simulation ran at about 0.4 × real time. The real-robot set-up is prepared, but not yet tested.
- **Small samples.** Most results rest on one to four runs: the first localizer comparison (Table 4) on two runs per condition, the hybrid and camera batches (Tables 5–7) on four. The main differences are large and consistent between runs, but they have not been tested statistically.
- **Coarse sampling.** The pose was sampled about every 5 s, so short error peaks may have been missed.
- **One map, one tour.** All localizer runs used the same office map and the same goals. The results may depend on the room's geometry.
- **Model mismatch.** AMCL ran with a differential-drive motion model on a mecanum robot. In these tests the robot mostly drove like a differential-drive robot.
- **UKF runs on a later day.** The UKF runs were made two days after the AMCL and EKF runs, with the same script, map and tour, but not interleaved with them.
- **Artificial texture.** The camera relocalization was tested in an office with 42 artificial posters and a patterned floor. How many features a real office offers must be checked on the real robot.
- **Simplified relocalization.** Keyframe poses were taken from the newest available transform rather than the one at the exact image time, and place recognition compares against all 53 keyframes instead of using a bag-of-words vocabulary. Both are adequate for one office, but not for a large building.
- **Thresholds of the monitor.** The switch thresholds (0.30 m, 0.15, 3 checks) were chosen by experience and tuned on this office only.
- **A heuristic EKF covariance.** $Q_t$ is derived from the inlier fraction, not from the curvature of the score function, so the EKF's reported covariance is not calibrated.

---

# 7. Conclusion and future work

This study examined the localization of a ROS 2/Nav2 robot in changing indoor rooms, with a two-phase approach (learn the room, then use the map in a changed room) and with ground truth from simulation. In summary:

- LiDAR SLAM and AMCL were accurate for what the laser can see, but the LiDAR map missed three quarters of the collision-relevant furniture.
- Fusing a depth-camera voxel map closed most of this gap, and enabled reliable detection of new static and moving objects.
- Localization was robust against visible changes. Its most serious failure came from an *unseen* obstacle, through wheel slip and the motion model.
- A scan-matching EKF halved the localization error when the initial pose was known, but failed silently when it was not, exactly as its single-Gaussian, local formulation predicts. A UKF gave the same results: in this localizer the linearisation costs nothing, and only a multi-hypothesis method can recover from a wrong start.
- A hybrid localizer, which scores the EKF's pose and AMCL's pose against the map and switches when the other one fits clearly better, kept the EKF's precision (0.06–0.07 m) and recovered from all 12 wrong starts and from wheel slip.
- No laser-based method recovered from a kidnapping, because no hypothesis was near the truth (particle deprivation). Camera relocalization with ORB features and a keyframe database solved this in all four runs, within about 10 s, and cut the recovery time after a 1.5 m wrong start from 48–89 s to 6–18 s.
- Several practical challenges (timing, blind spots, untrustworthy success messages, map variability) proved as important as the choice of algorithm.

The planned work follows from these results and from the course material:

1. **Reacting to the integrity monitor.** Let Nav2 stop, or rotate on the spot to collect new evidence, when the health signal says LOST (Section 6.4), and evaluate the hybrid in more rooms.
2. **Pose graph experiments.** Measure the effect of loop closures and of robust kernels on map quality (Sections 2.7 and 2.10), and test incremental smoothing (iSAM2) against filtering (Kaess, 2023l; 2023m).
3. **Full visual SLAM.** Replace the brute-force place recognition with a bag-of-words vocabulary, and test full ORB-SLAM tracking and mapping on the OAK-D's images (McGann, 2023a).
4. **Visual odometry fused into the odometry EKF**, to detect wheel slip (McGann, 2023b).
5. **Object-goal navigation** ("drive to the brown chair"), combining the colour image for recognition with depth for placing the object on the map. The simulator's segmentation and bounding-box cameras can provide ground truth for it.
6. **Real-robot validation** of all of the above on the ROSbot XL with the OAK-D.

---

# References

Abello, M. (2023) *Particle filters* [Lecture slides, adapted from E. Westman]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, Fall 2023.

Dellaert, F. and Kaess, M. (2017) 'Factor graphs for robot perception', *Foundations and Trends in Robotics*, 6(1–2), pp. 1–139. doi:10.1561/2300000043.

Hansen, M. (2023) *Dense 3D reconstruction: KinectFusion and NeRF* [Lecture slides, adapted from W. Dong and A. Sharma]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 6 November.

Kaess, M. (2023a) *Probability review* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 30 August.

Kaess, M. (2023b) *Expectations and covariances* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 30 August.

Kaess, M. (2023c) *Bayes filters* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 6 September.

Kaess, M. (2023d) *Normal distribution* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 18 September.

Kaess, M. (2023e) *Kalman filter* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 20 September.

Kaess, M. (2023f) *Extended Kalman filter* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 25 and 27 September.

Kaess, M. (2023g) *SLAM: least squares* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 2 October.

Kaess, M. (2023h) *SLAM: exploiting sparsity* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 4 and 9 October.

Kaess, M. (2023i) *SLAM: nonlinear least-squares* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 11 October.

Kaess, M. (2023j) *Optimization on manifolds (how to deal with rotations in SLAM)* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 23 October.

Kaess, M. (2023k) *SLAM: inertial navigation* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 25 October.

Kaess, M. (2023l) *SLAM: sequential estimation* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 30 October.

Kaess, M. (2023m) *Incrementally updating the Bayes tree* [Lecture slides]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, 15 and 20 November.

McGann, D. (2023a) *ORB-SLAM* [Lecture slides, adapted from S. Suresh and P. Sodhi]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, Fall 2023.

McGann, D. (2023b) *VLOAM* [Lecture slides, adapted from M. Abello and E. Westman]. 16-833 Robot Localization and Mapping, Carnegie Mellon University, Fall 2023.

---

# Appendix A: Main parameters

| Component | Parameter | Value |
|---|---|---|
| AMCL | particles | 200–500 |
| | motion noise $\alpha_{1..5}$ | 0.2 |
| | sensor model | likelihood field, 60 beams, $\sigma_{\text{hit}} = 0.2$ m, $z_{\text{hit}} = z_{\text{rand}} = 0.5$ |
| | update thresholds | 0.2 m / 0.3 rad |
| | random-particle recovery | off |
| EKF localizer | scan points | $N = 120$ |
| | score width | $\sigma = 0.05$ m |
| | inlier distance / minimum fraction | 0.10 m / 0.45 |
| | search window | ±3σ, clipped to 0.10–0.50 m and 0.05–0.35 rad |
| | grid steps | coarse 5 cm, 0.025 rad; fine 1.25 cm, 0.006 rad |
| | process noise | $\sigma_t = 0.10d + 0.002$, $\sigma_r = 0.10\lvert\Delta\theta\rvert + 0.05d + 0.002$ |
| | measurement noise | $r = 0.02/f$; $Q = \operatorname{diag}(r^2, r^2, 0.36\,r^2)$ |
| | gate | $\chi^2_{3,\,0.999} = 16.27$ |
| UKF localizer | as EKF, plus | $n = 3$, $\alpha = 1$, $\beta = 2$, $\kappa = 0$ ($\lambda = 0$); Cholesky square root; circular mean for $\theta$ |
| Hybrid localizer | switch: distance / heading / fit margin / confirmations | 0.30 m / 0.35 rad / 0.15 / 3 checks |
| | refinement window | ±0.30 m, ±0.20 rad |
| | health | OK $f \ge 0.60$; LOST $f < 0.45$ for 10 checks |
| | reset covariance | $\operatorname{diag}(0.05^2, 0.05^2, 0.03^2)$ |
| ORB relocalizer | features per image / keyframe spacing | 1000 / 0.4 m or 20° |
| | place recognition | Hamming distance < 50, top 3 keyframes with ≥ 15 votes |
| | matching / pose | ratio 0.8; PnP with RANSAC, 4 px, ≥ 30 inliers |
| | plausibility | height ±0.15 m, roll and pitch < 10° |
| slam_toolbox | map resolution | 5 cm |
| | new node after | 0.5 m / 0.5 rad |
| | scan-match search | ±0.25 m at 1 cm |
| | loop closure | chain ≥ 10 scans, fine response ≥ 0.45 |
| | optimiser | Ceres, Levenberg–Marquardt, sparse normal Cholesky, no robust loss |
| Furniture voxel map | voxel size, height band | 5 cm; 3 cm – 1 m |
| | log-odds | hit +0.85, miss −0.40, clamp $[-2.0, 3.5]$, occupied > 1.2 |
| Change detector | "new" distance | 0.40 m |
| | clustering | 0.45 m single linkage |
| | moving if | speed > 0.2 m/s and displacement > 0.6 m |
