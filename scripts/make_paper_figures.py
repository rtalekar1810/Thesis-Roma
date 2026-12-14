"""Explanatory figures for docs/paper.md (diagrams + illustrations)."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle, Ellipse, Polygon, Circle

OUT = "/home/sai/slam-roma/docs/images/"
BLUE, ORANGE, AQUA, YELLOW, GREEN, RED, VIOLET = "#257de0", "#f47230", "#00b894", "#f2a600", "#008a17", "#ec4647", "#6a4ce2"
INK, INK2, GRID = "#191919", "#666666", "#d9d9d9"
LBLUE, LORANGE, LAQUA, LGREY, LRED = "#e3effc", "#fde8dd", "#dcf5ee", "#f2f2f2", "#fde3e3"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "text.color": INK,
                     "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2})


def box(ax, x, y, w, h, text, fc=LGREY, ec=INK2, fs=9, bold=False, tc=INK):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08",
                                fc=fc, ec=ec, lw=1.2))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs,
            fontweight="bold" if bold else "normal", color=tc, wrap=True)


def arrow(ax, x1, y1, x2, y2, c=INK2, lw=1.4, style="-|>", ls="-", rad=0.0):
    ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle=style, mutation_scale=12, color=c, lw=lw,
                                 linestyle=ls, connectionstyle=f"arc3,rad={rad}"))


def canvas(w, h, xl, yl):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_xlim(0, xl); ax.set_ylim(0, yl); ax.axis("off")
    return fig, ax


def save(fig, name):
    fig.savefig(OUT + name, dpi=170, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------- 1. overall approach
fig, ax = canvas(10, 5.4, 20, 10.8)
ax.text(0.2, 10.4, "Phase 1: learn the room (unchanged)", fontsize=11, fontweight="bold", color=BLUE)
ax.text(0.2, 5.0, "Phase 2: use the map in the changed room", fontsize=11, fontweight="bold", color=ORANGE)
ax.add_patch(Rectangle((0.05, 5.7), 19.9, 4.5, fc="none", ec=BLUE, lw=1, ls="--"))
ax.add_patch(Rectangle((0.05, 0.25), 19.9, 4.55, fc="none", ec=ORANGE, lw=1, ls="--"))
p1 = [("Robot explores\n(frontier exploration,\ntele-operation)", LGREY),
      ("LiDAR SLAM\n(slam_toolbox):\npose graph + 5 cm grid", LBLUE),
      ("Depth camera\n3D voxel map\n(log-odds, 3 cm–1 m)", LORANGE),
      ("Merged map\nLiDAR OR furniture\n→ saved", LAQUA),
      ("Map scored against\nthe true room\n(walls, furniture)", LGREY)]
xs = [0.4, 4.4, 8.4, 12.4, 16.2]
for i, (t, c) in enumerate(p1):
    box(ax, xs[i], 6.4, 3.4, 3.0, t, fc=c, fs=8.5)
for i in range(4):
    arrow(ax, xs[i] + 3.4, 7.9, xs[i + 1], 7.9)
p2 = [("Room is changed:\n6 new objects,\nwalking person,\nor wrong start pose", LRED),
      ("Localize on the map\nAMCL (particles)\nor EKF (scan match)", LBLUE),
      ("Nav2 drives a\n3-goal tour\n(planner + MPPI)", LGREY),
      ("Change detector\nnew static / moving\nobjects", LORANGE),
      ("Evaluate with Gazebo\nground truth: pose\nerror, goals, CPU", LAQUA)]
for i, (t, c) in enumerate(p2):
    box(ax, xs[i], 0.9, 3.4, 3.2, t, fc=c, fs=8.5)
for i in range(4):
    arrow(ax, xs[i] + 3.4, 2.5, xs[i + 1], 2.5)
arrow(ax, 14.1, 6.4, 6.1, 4.1, c=INK2, ls="--", rad=0.15)
ax.text(10.9, 5.35, "saved map", fontsize=8.5, color=INK2, style="italic")
save(fig, "paper_fig_approach.png")

# ---------------------------------------------------------------- 2. architecture / TF
fig, ax = canvas(10, 6.4, 20, 12.8)
ax.text(0.2, 12.4, "Sensors", fontsize=10.5, fontweight="bold")
ax.text(5.6, 12.4, "Processing (ROS 2 nodes)", fontsize=10.5, fontweight="bold")
ax.text(15.3, 12.4, "Outputs", fontsize=10.5, fontweight="bold")
for t, y in [("RPLIDAR A2M12\n2D scan, 16.4 cm", 10.2), ("Luxonis OAK-D\nstereo depth 640×400", 7.2), ("Wheel encoders\n+ IMU", 4.2)]:
    box(ax, 0.2, y, 4.2, 1.7, t, fc=LGREY)
box(ax, 5.6, 10.2, 4.4, 1.7, "slam_toolbox (Phase 1)\nor AMCL / EKF localizer\n(Phase 2)", fc=LBLUE)
box(ax, 5.6, 7.2, 4.4, 1.7, "depth_obstacles\n(pixels → 3D points)", fc=LORANGE)
box(ax, 5.6, 4.2, 4.4, 1.7, "robot_localization EKF\n(odometry fusion)", fc=LGREY)
box(ax, 10.8, 7.2, 4.0, 1.7, "furniture mapper +\nnew-object detector", fc=LORANGE)
box(ax, 15.6, 10.2, 4.2, 1.7, "TF  map → odom\n(corrects drift)", fc=LBLUE, bold=True)
box(ax, 15.6, 7.2, 4.2, 1.7, "maps, detections\n(new_objects.json)", fc=LORANGE)
box(ax, 15.6, 4.2, 4.2, 1.7, "TF  odom → base_link\n(smooth, drifts)", fc=LGREY, bold=True)
box(ax, 5.6, 1.2, 14.2, 1.7, "Nav2: costmaps (laser + camera points), Smac planner, MPPI controller  →  wheel commands", fc=LAQUA)
arrow(ax, 4.4, 11.05, 5.6, 11.05); arrow(ax, 4.4, 8.05, 5.6, 8.05); arrow(ax, 4.4, 5.05, 5.6, 5.05)
arrow(ax, 10.0, 11.05, 15.6, 11.05); arrow(ax, 10.0, 5.05, 15.6, 5.05)
arrow(ax, 10.0, 8.05, 10.8, 8.05); arrow(ax, 14.8, 8.05, 15.6, 8.05)
arrow(ax, 17.7, 4.2, 17.7, 2.9); arrow(ax, 12.8, 7.2, 12.8, 2.9)
ax.text(12.95, 4.0, "points", fontsize=8, color=INK2)
ax.text(0.2, 0.2, "Every program uses  T(map→base_link) = T(map→odom) · T(odom→base_link).  The localizer only corrects "
        "map→odom; the odometry EKF gives smooth motion in between.", fontsize=8.5, color=INK2)
save(fig, "paper_fig_architecture.png")

# ---------------------------------------------------------------- 3. side view: laser plane vs furniture
fig, ax = plt.subplots(figsize=(10, 3.9))
ax.set_xlim(-0.2, 5.6); ax.set_ylim(0, 1.15); ax.set_aspect("equal")
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
ax.set_xlabel("distance from robot (m)"); ax.set_ylabel("height (m)")
ax.axhspan(0.03, 1.0, color=LORANGE, alpha=0.55, lw=0)
ax.axhline(0.164, color=BLUE, lw=2)
ax.text(5.58, 0.20, "LiDAR plane\n16.4 cm", color=INK, ha="right", fontsize=9)
ax.text(5.55, 1.03, "camera map band 3 cm – 1 m", color=INK, ha="right", fontsize=9)
ax.add_patch(Rectangle((0.0, 0.05), 0.33, 0.13, fc="#9a9a9a", ec=INK))  # robot
ax.add_patch(Rectangle((0.12, 0.18), 0.05, 0.12, fc="#555555"))     # mast
ax.add_patch(Polygon([[0.17, 0.27], [0.17 + 0.27 / np.tan(np.radians(37)), 0.0], [3.0, 0.0],
                      [3.0, 0.27 + 2.83 * np.tan(np.radians(13))]], closed=True, fc=ORANGE, alpha=0.15, ec=ORANGE, lw=0.8))
ax.text(0.45, 0.62, "OAK-D view\n(pitched 12° down)", fontsize=8, color=INK2)
# low box
ax.add_patch(Rectangle((1.0, 0.0), 0.3, 0.10, fc="#c79a5a", ec=INK)); ax.text(1.15, -0.0, "", fontsize=8)
ax.text(1.15, 0.24, "10 cm box\n(under laser)", ha="center", fontsize=8)
# office chair: base, post, seat, back
cx = 2.1
ax.add_patch(Rectangle((cx - 0.3, 0.02), 0.6, 0.05, fc="#666666"))
ax.add_patch(Rectangle((cx - 0.025, 0.07), 0.05, 0.38, fc="#666666"))
ax.add_patch(Rectangle((cx - 0.25, 0.45), 0.5, 0.07, fc="#444444"))
ax.add_patch(Rectangle((cx + 0.2, 0.52), 0.05, 0.4, fc="#444444"))
ax.text(cx, 1.0, "office chair:\nlaser hits only the post", ha="center", fontsize=8)
# table
tx = 3.3
ax.add_patch(Rectangle((tx, 0.72), 1.4, 0.04, fc="#8b6a43"))
for lx in (tx + 0.05, tx + 1.31):
    ax.add_patch(Rectangle((lx, 0.0), 0.04, 0.72, fc="#8b6a43"))
ax.text(tx + 0.7, 0.82, "table: laser hits only 2–4 thin legs", ha="center", fontsize=8)
for x in (2.1, tx + 0.07, tx + 1.33):
    ax.plot(x, 0.164, "o", ms=6, mfc=BLUE, mec="white", mew=1.5)
ax.set_title("What a 2D laser and the depth camera see of typical office furniture (schematic, to scale)",
             fontsize=10, loc="left")
save(fig, "paper_fig_laser_plane.png")

# ---------------------------------------------------------------- 4. predict / correct (1D)
x = np.linspace(-1, 3, 600)
g = lambda m, s: np.exp(-0.5 * ((x - m) / s) ** 2) / (s * np.sqrt(2 * np.pi))
m0, s0 = 0.0, 0.10
mp, sp = 1.0, np.sqrt(0.10 ** 2 + 0.20 ** 2)
mz, sz = 1.25, 0.12
k = sp ** 2 / (sp ** 2 + sz ** 2); mc = mp + k * (mz - mp); sc = np.sqrt((1 - k) * sp ** 2)
fig, axs = plt.subplots(1, 2, figsize=(10, 3.4), sharey=True)
fig.subplots_adjust(top=0.85, wspace=0.12)
for a in axs:
    for s in ("top", "right"):
        a.spines[s].set_visible(False)
    a.set_xlabel("position x (m)"); a.set_yticks([])
axs[0].plot(x, g(m0, s0), color=INK2, lw=2); axs[0].plot(x, g(mp, sp), color=BLUE, lw=2)
axs[0].annotate("", xy=(0.8, 1.7), xytext=(0.25, 2.6), arrowprops=dict(arrowstyle="-|>", color=INK2))
axs[0].text(-0.15, 3.3, "belief\nat t−1", ha="right", fontsize=9)
axs[0].text(1.45, 1.6, "after moving 1 m:\nwider (motion\nadds noise)", ha="left", fontsize=9)
axs[0].set_title("Prediction: Σ′ = G Σ Gᵀ + R", fontsize=10, loc="left")
axs[1].plot(x, g(mp, sp), color=BLUE, lw=2); axs[1].plot(x, g(mz, sz), color=ORANGE, lw=2)
axs[1].plot(x, g(mc, sc), color=INK, lw=2.4)
axs[1].text(0.55, 0.9, "prediction", fontsize=9, ha="right"); axs[1].text(1.45, 2.9, "measurement\n(scan match)", fontsize=9)
axs[1].text(mc - 0.25, g(mc, sc).max() - 0.6, "corrected belief:\nnarrower,\nbetween both", fontsize=9, ha="right")
axs[1].set_title("Correction: μ = μ′ + K(z − μ′),  K = Σ′ / (Σ′ + Q)", fontsize=10, loc="left")
fig.text(0.01, -0.08, "Illustration with example numbers (1D Kalman filter), not measured data.", fontsize=8, color=INK2)
save(fig, "paper_fig_predict_correct.png")

# ---------------------------------------------------------------- 5. pose graph + sparsity
fig, axs = plt.subplots(1, 2, figsize=(10, 3.9), gridspec_kw={"width_ratios": [1.5, 1]})
a = axs[0]; a.axis("off"); a.set_xlim(-0.6, 5.6); a.set_ylim(-0.8, 3.2); a.set_aspect("equal")
P = [(0, 0), (1.3, 0), (2.6, 0), (3.9, 0), (4.6, 1.2), (3.9, 2.4), (2.6, 2.4), (1.3, 2.3)]
for i in range(len(P) - 1):
    a.plot([P[i][0], P[i + 1][0]], [P[i][1], P[i + 1][1]], color=INK2, lw=1.5)
    mx, my = (P[i][0] + P[i + 1][0]) / 2, (P[i][1] + P[i + 1][1]) / 2
    a.add_patch(Rectangle((mx - 0.07, my - 0.07), 0.14, 0.14, fc=INK))
a.plot([P[7][0], P[1][0]], [P[7][1], P[1][1]], color=RED, lw=2, ls="--")
a.add_patch(Rectangle((1.3 - 0.07, 1.15 - 0.07), 0.14, 0.14, fc=RED))
a.add_patch(Rectangle((-0.5 - 0.07, 0 - 0.07), 0.14, 0.14, fc=INK)); a.plot([-0.5, 0], [0, 0], color=INK2)
for i, (px, py) in enumerate(P):
    a.add_patch(Circle((px, py), 0.22, fc=LBLUE, ec=BLUE, lw=1.5)); a.text(px, py, f"x{i}", ha="center", va="center", fontsize=8)
a.text(-0.55, -0.45, "prior", fontsize=8); a.text(1.45, 1.05, "loop closure", fontsize=8.5, color=INK)
a.text(2.0, -0.6, "■ factor (odometry / scan match)    ○ pose variable (x, y, θ)", fontsize=8, color=INK2, ha="center")
a.set_title("Pose graph: robot drives a loop and recognises x1", fontsize=10, loc="left")
n = 8; L = np.zeros((n, n), bool)
for i in range(n - 1):
    L[i, i] = L[i + 1, i + 1] = L[i, i + 1] = L[i + 1, i] = True
L[7, 1] = L[1, 7] = True
from matplotlib.colors import ListedColormap
b = axs[1]; b.imshow(L, cmap=ListedColormap(["#ffffff", BLUE]))
for k in range(n + 1):
    b.axhline(k - 0.5, color=GRID, lw=0.8); b.axvline(k - 0.5, color=GRID, lw=0.8)
b.add_patch(Rectangle((0.5, 6.5), 1, 1, fc="none", ec=RED, lw=2)); b.add_patch(Rectangle((6.5, 0.5), 1, 1, fc="none", ec=RED, lw=2))
b.set_xticks(range(n)); b.set_yticks(range(n)); b.set_xticklabels([f"x{i}" for i in range(n)], fontsize=8)
b.set_yticklabels([f"x{i}" for i in range(n)], fontsize=8)
b.set_title("Information matrix AᵀA: sparse\n(blue = non-zero 3×3 block; red = loop closure)", fontsize=9.5, loc="left")
save(fig, "paper_fig_pose_graph.png")

# ---------------------------------------------------------------- 6. EKF localizer flow
fig, ax = canvas(10, 5.0, 20, 10)
steps = [(0.2, 7.2, "Odometry increment\nu = o(t−1)⁻¹ ⊕ o(t)", LGREY),
         (4.3, 7.2, "PREDICT\nμ′ = g(u, μ)\nΣ′ = GΣGᵀ + R", LBLUE),
         (8.4, 7.2, "Moved ≥ 5 cm / 0.05 rad\nor 1 s passed?", LGREY),
         (12.5, 7.2, "Scan → 120 points\nsearch window\n±3σ (≤ 0.5 m, ≤ 20°)", LORANGE),
         (16.4, 7.2, "Grid search on\ndistance field\ncoarse → fine", LORANGE),
         (16.4, 3.6, "Inlier fraction\nf ≥ 0.45 ?", LGREY),
         (12.5, 3.6, "χ² gate\nvᵀS⁻¹v ≤ 16.27 ?", LGREY),
         (8.4, 3.6, "CORRECT\nK = Σ′S⁻¹, μ = μ′ + Kv\nΣ = (I − K)Σ′", LBLUE),
         (4.3, 3.6, "Publish TF map→odom\n+ pose with covariance", LAQUA)]
for x0, y0, t, c in steps:
    box(ax, x0, y0, 3.5, 2.3, t, fc=c, fs=8)
arrow(ax, 3.7, 8.35, 4.3, 8.35); arrow(ax, 7.8, 8.35, 8.4, 8.35); arrow(ax, 11.9, 8.35, 12.5, 8.35)
arrow(ax, 16.0, 8.35, 16.4, 8.35); arrow(ax, 18.15, 7.2, 18.15, 5.9)
arrow(ax, 16.4, 4.75, 16.0, 4.75); arrow(ax, 12.5, 4.75, 11.9, 4.75); arrow(ax, 8.4, 4.75, 7.8, 4.75)
ax.text(12.2, 8.6, "yes", fontsize=8.5, color=INK2, ha="center"); ax.text(18.3, 6.4, "z = best pose", fontsize=8.5, color=INK2)
ax.text(16.2, 5.0, "yes", fontsize=8.5, color=INK2); ax.text(12.2, 5.0, "yes", fontsize=8.5, color=INK2)
ax.text(18.15, 2.9, "no → reject match\n(keep prediction)", fontsize=8.5, color=RED, ha="center")
ax.text(14.25, 2.9, "no → reject (outlier)", fontsize=8.5, color=RED, ha="center")
ax.text(10.15, 7.0, "no → publish the prediction only", fontsize=8.5, color=INK2, ha="center", va="top")
ax.text(0.2, 1.4, "Score of a candidate pose ξ:  s(ξ) = mean over points of exp(−D² / 2σ²),  σ = 5 cm, "
        "D = distance from the point to the nearest wall in the map.\n"
        "Measurement noise Q grows when fewer points fit (r = 0.02 m / f).  ′ marks predicted values; v = z − μ′, S = Σ′ + Q.", fontsize=8.5, color=INK2)
save(fig, "paper_fig_ekf_flow.png")

# ---------------------------------------------------------------- 7. wrong start: particles vs EKF window
rng = np.random.default_rng(3)
fig, axs = plt.subplots(1, 2, figsize=(10, 4.3), sharex=True, sharey=True)
true, told = np.array([0.0, 0.0]), np.array([1.0, 0.0])
for a, title in zip(axs, ["AMCL: particles drawn around the given pose", "EKF: one Gaussian + local search window"]):
    a.set_aspect("equal"); a.set_xlim(-1.2, 2.4); a.set_ylim(-1.4, 1.4)
    for s in ("top", "right"):
        a.spines[s].set_visible(False)
    a.set_xlabel("x (m)"); a.set_title(title, fontsize=10, loc="left")
    a.plot(*true, marker="*", ms=16, color=GREEN, mec="white", zorder=5)
    a.plot(*told, marker="X", ms=11, color=INK, mec="white", zorder=5)
    a.text(true[0], true[1] - 0.42, "true pose", ha="center", fontsize=8.5,
           bbox=dict(fc="white", ec="none", alpha=0.85, pad=1))
    a.text(told[0], told[1] + 0.2, "pose the filter\nwas told", ha="center", fontsize=8.5,
           bbox=dict(fc="white", ec="none", alpha=0.85, pad=1))
axs[0].set_ylabel("y (m)")
pts = told + rng.normal(0, 0.5, size=(500, 2))
near = np.linalg.norm(pts - true, axis=1) < 0.3
axs[0].scatter(pts[~near, 0], pts[~near, 1], s=6, color=BLUE, alpha=0.45, lw=0)
axs[0].scatter(pts[near, 0], pts[near, 1], s=10, color=BLUE, alpha=1, lw=0)
axs[0].add_patch(Circle(true, 0.3, fc="none", ec=GREEN, lw=1.5, ls="--"))
axs[0].text(-1.15, -1.3, f"{near.sum()} of 500 particles lie within 0.3 m of the true pose\n→ they win once the robot moves",
            fontsize=8.5)
axs[1].add_patch(Ellipse(told, 2 * 0.5, 2 * 0.5, fc=LBLUE, ec=BLUE, lw=1.5, alpha=0.7))
axs[1].add_patch(Rectangle(told - 0.5, 1.0, 1.0, fc="none", ec=ORANGE, lw=2, ls="--"))
axs[1].text(told[0], told[1] - 0.68, "search window ±0.5 m", ha="center", fontsize=8.5)
axs[1].text(-1.15, -1.3, "true pose lies outside the window → never evaluated;\na wrong local match passes the χ² gate",
            fontsize=8.5)
fig.text(0.01, -0.02, "Illustration with the experiment's numbers (σ = 0.5 m, offset 1.0 m, 500 particles); "
         "particles sampled for this figure.", fontsize=8, color=INK2)
save(fig, "paper_fig_wrong_start.png")

# ---------------------------------------------------------------- 8. failure chain
fig, ax = canvas(10, 3.6, 20, 7.2)
chain = ["Obstacle below\nthe laser plane\n(10 cm box)", "Robot collides\nand gets stuck", "Wheels keep\nturning",
         "Odometry reports\nmotion that did\nnot happen", "Filter predicts with\nwrong motion;\nparticles move away",
         "Scan no longer fits\nthe map anywhere\n→ robot is lost"]
for i, t in enumerate(chain):
    box(ax, 0.1 + i * 3.32, 3.6, 2.9, 2.6, t, fc=LRED if i in (0, 5) else LGREY, fs=7.8)
    if i < 5:
        arrow(ax, 3.0 + i * 3.32, 4.9, 3.42 + i * 3.32, 4.9)
ax.text(0.1, 6.65, "Observed failure path (Section 4.3): the change acts through the MOTION model, not the measurement model",
        fontsize=9.5, fontweight="bold")
box(ax, 0.1, 0.4, 6.2, 2.2, "Fix used: depth camera points in the\ncostmap → robot avoids the box\n(error 4.5 m → 0.1 m)",
    fc=LAQUA, fs=8.5)
box(ax, 6.9, 0.4, 6.2, 2.2, "Planned: slip detection — compare\nwheels with IMU / visual odometry,\nstop when they disagree",
    fc=LBLUE, fs=8.5)
box(ax, 13.7, 0.4, 6.2, 2.2, "Planned: integrity monitor — scan fit,\ninlier fraction, TF age → relocalize\nglobally when lost", fc=LBLUE, fs=8.5)
arrow(ax, 3.2, 2.6, 1.55, 3.6, c=AQUA, lw=2); arrow(ax, 10.0, 2.6, 8.2, 3.6, c=BLUE, lw=2)
arrow(ax, 16.8, 2.6, 18.2, 3.6, c=BLUE, lw=2)
save(fig, "paper_fig_failure_chain.png")
print("ok")

# ---------------------------------------------------------------- hybrid localizer (Step 4.52/4.53)
fig, ax = canvas(11.5, 5.6, 23, 11.2)
ax.text(0.2, 10.8, "Hybrid localizer: precise EKF tracking + second opinions + integrity monitor", fontsize=12, fontweight="bold", va="top")
# sensors
box(ax, 0.3, 7.6, 3.6, 1.4, "Wheel odometry\n(odom → base_link)", LGREY)
box(ax, 0.3, 5.2, 3.6, 1.4, "2D LiDAR scan", LGREY)
box(ax, 0.3, 2.8, 3.6, 1.4, "OAK-D colour +\ndepth image", LGREY)
# EKF
box(ax, 5.2, 6.4, 4.6, 2.6, "EKF tracking\npredict with odometry,\ncorrect with scan matching\n(±0.5 m window, χ² gate)", LBLUE, BLUE, bold=False)
arrow(ax, 3.9, 8.3, 5.2, 8.0); arrow(ax, 3.9, 5.9, 5.2, 7.0)
# AMCL
box(ax, 5.2, 4.2, 4.6, 1.5, "AMCL particle filter\n(runs anyway → /amcl_pose)", LORANGE, ORANGE, fs=8.5)
arrow(ax, 3.9, 5.6, 5.2, 5.0)
arrow(ax, 2.1, 7.6, 2.1, 7.0, style="-"); arrow(ax, 2.1, 7.0, 5.2, 4.9, ls="--")
# ORB
box(ax, 5.2, 1.0, 4.6, 2.6, "ORB relocalizer\nmatch to 53 keyframes\n(13k map points),\nPnP + RANSAC → /orb_pose", LAQUA, AQUA, fs=8.5)
arrow(ax, 3.9, 3.5, 5.2, 2.6)
box(ax, 0.3, 0.6, 3.6, 1.5, "Keyframe database\n(recorded in an\nunchanged-room tour)", "#ffffff", INK2, fs=8)
arrow(ax, 3.9, 1.35, 5.2, 1.6, ls="--")
# monitor
box(ax, 11.2, 3.0, 6.8, 5.6, "", "#f4f0fd", VIOLET)
ax.text(11.5, 8.3, "Integrity monitor (every correction)\n\n1. scan fit of the EKF pose: f_EKF\n2. each other hypothesis, carried to now\n    by odometry, refined by scan matching\n    in ±0.3 m: f_AMCL, f_ORB\n3. > 0.3 m apart and f ≥ f_EKF + 0.15\n    in 3 checks in a row → reset the EKF\n4. health: OK / SUSPECT / LOST", fontsize=8.5, va="top", ha="left")
arrow(ax, 9.8, 7.6, 11.2, 7.2); arrow(ax, 9.8, 4.9, 11.2, 5.2); arrow(ax, 9.8, 2.3, 11.2, 3.6)
arrow(ax, 14.6, 8.6, 14.6, 9.4, style="-"); arrow(ax, 14.6, 9.4, 7.5, 9.4, style="-"); arrow(ax, 7.5, 9.4, 7.5, 9.0, c=VIOLET)
ax.text(10.9, 9.6, "relocalize: EKF := refined pose, fresh covariance", fontsize=8.5, color=VIOLET, ha="center")
box(ax, 18.8, 6.0, 3.9, 1.6, "map → odom TF\n→ Nav2", LBLUE, BLUE)
box(ax, 18.8, 3.4, 3.9, 1.6, "/localization_health\n(OK/SUSPECT/LOST)", "#f4f0fd", VIOLET, fs=8.5)
arrow(ax, 18.0, 6.6, 18.8, 6.8); arrow(ax, 18.0, 4.4, 18.8, 4.2)
save(fig, "paper_fig_hybrid.png")
