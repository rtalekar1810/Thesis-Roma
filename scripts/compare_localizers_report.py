#!/usr/bin/env python3
"""Summary of an AMCL vs EKF comparison run (scripts/compare_localizers.sh).

  compare_localizers_report.py results/loc_compare_<date>

Reads <dir>/<localizer>/<test>_<run>/loc_error.csv, tour.json, cpu.json and writes
  <dir>/summary.md     tables (position / heading error, goals reached, CPU)
  <dir>/errors.png     position error over time, one panel per test, AMCL vs EKF
"""
import csv
import glob
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

TESTS = [("unchanged", "Room unchanged"), ("objects", "6 new objects"), ("randobj", "6 objects, random places"),
         ("person", "Walking person"), ("wrongstart", "Wrong start (1.0 m off)"),
         ("wrongstartB", "Wrong start B (1.0 m, other side)"), ("wrongstartC", "Wrong start C (1.5 m off)"),
         ("kidnap", "Kidnapped (carried to the start after 60 s)")]
LOCS = [("amcl", "AMCL (particle filter)", "#2a6fdb"), ("ekf", "EKF (scan matching)", "#e07b00"),
        ("ukf", "UKF (scan matching)", "#00a37a"), ("hybrid", "Hybrid (EKF + AMCL + monitor)", "#8e44ad"),
        ("hybridorb", "Hybrid + ORB camera", "#c0392b")]


def read_csv(path):
    if not os.path.exists(path):
        return None
    rows = list(csv.DictReader(open(path)))
    if not rows:
        return None
    return {k: np.array([float(r[k]) for r in rows]) for k in ("t_s", "err_m", "yaw_err_deg")}


def stats(runs):
    """runs: list of dicts from read_csv -> pooled statistics"""
    e = np.concatenate([r["err_m"] for r in runs])
    y = np.abs(np.concatenate([r["yaw_err_deg"] for r in runs]))
    final = [float(r["err_m"][-10:].mean()) for r in runs]   # last ~10 s of each run
    return dict(n=len(runs), mean=e.mean(), median=np.median(e), rmse=math.sqrt((e ** 2).mean()),
                p95=np.percentile(e, 95), max=e.max(), over30=100 * (e > 0.30).mean(),
                yaw_mean=y.mean(), yaw_max=y.max(), final=np.mean(final))


def main():
    global TESTS, LOCS
    d = sys.argv[1]
    extra = sys.argv[2:]          # more result dirs to merge in (e.g. the earlier AMCL/EKF runs)
    data, tours, cpu = {}, {}, {}
    for loc, _, _ in LOCS:
        for test, _ in TESTS:
            for run in sorted(sum((glob.glob(os.path.join(x, loc, f"{test}_*")) for x in [d] + extra), [])):
                c = read_csv(os.path.join(run, "loc_error.csv"))
                if c is not None and len(c["t_s"]) > 5:
                    data.setdefault((loc, test), []).append(c)
                tj = os.path.join(run, "tour.json")
                if os.path.exists(tj):
                    tours.setdefault((loc, test), []).extend(json.load(open(tj)))
                cj = os.path.join(run, "cpu.json")
                if os.path.exists(cj) and loc not in cpu:
                    cpu[loc] = json.load(open(cj))

    TESTS = [t for t in TESTS if any((lc[0], t[0]) in data for lc in LOCS)]           # only what was run
    LOCS = [lc for lc in LOCS if any((lc[0], t[0]) in data for t in TESTS)]
    lines = [f"# Localizer comparison: AMCL vs EKF vs UKF ({os.path.basename(d.rstrip('/'))})", "",
             "Position error = distance between the robot's estimate (TF map -> base_link) and its true pose "
             "in Gazebo, logged every second during the whole tour.", "",
             "| Test | Localizer | Runs | Mean (m) | Median (m) | RMSE (m) | 95 % (m) | Max (m) | Time > 0.30 m | "
             "Heading mean / max (deg) | Error at end (m) | Goals really reached |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for test, tname in TESTS:
        for loc, lname, _ in LOCS:
            runs = data.get((loc, test))
            t = tours.get((loc, test), [])
            reached = f"{sum(1 for r in t if r.get('really_arrived'))} of {len(t)}" if t else "–"
            if not runs:
                lines.append(f"| {tname} | {lname} | 0 | – | – | – | – | – | – | – | – | {reached} |")
                continue
            s = stats(runs)
            lines.append(f"| {tname} | {lname} | {s['n']} | {s['mean']:.3f} | {s['median']:.3f} | {s['rmse']:.3f} | "
                         f"{s['p95']:.3f} | {s['max']:.2f} | {s['over30']:.0f} % | {s['yaw_mean']:.1f} / {s['yaw_max']:.0f} | "
                         f"{s['final']:.2f} | {reached} |")
    if cpu:
        lines += ["", "CPU of the localizer itself (% of one core, mean over 120 s while driving):", "",
                  "| Localizer | Program | Mean CPU | Peak CPU | Memory |", "|---|---|---|---|---|"]
        for loc, lname, _ in LOCS:
            if loc not in cpu:
                continue
            for r in cpu[loc]["rows"]:
                if r["group"].split()[0] in (loc.upper(), loc.upper().replace("ORB", "")) and "localizer" in r["group"] or r["group"].startswith(("Nav2", "ORB relocalizer")) and r["cpu_mean"] > 0:
                    lines.append(f"| {lname} | {r['group']} | {r['cpu_mean']:.0f} % | {r['cpu_peak']:.0f} % | {r['mem_mb']} MB |")
        lines.append("")
        lines.append("(With the EKF or UKF, AMCL still runs inside the Nav2 group but does not publish; see the thesis log.)")
    open(os.path.join(d, "summary.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))

    fig, axes = plt.subplots(len(TESTS), 1, figsize=(10, 2.6 * len(TESTS)), sharex=False)
    for ax, (test, tname) in zip(axes, TESTS):
        for loc, lname, col in LOCS:
            for k, r in enumerate(data.get((loc, test), [])):
                ax.plot(r["t_s"], r["err_m"], color=col, lw=1.6 if k == 0 else 1.0, alpha=1.0 if k == 0 else 0.55,
                        label=lname if k == 0 else None)
        ax.axhline(0.30, color="#888888", lw=0.8, ls="--")
        ax.set_title(tname, fontsize=10, loc="left")
        ax.set_ylabel("position error (m)")
        ax.grid(alpha=0.25)
        top = max([float(r["err_m"].max()) for lc, *_ in LOCS for r in data.get((lc, test), [])] + [0.5])
        ax.set_ylim(0, min(top * 1.1, 3.0))
    axes[0].legend(loc="upper right", fontsize=9)
    axes[-1].set_xlabel("time since the start of the tour (s)")
    fig.tight_layout()
    fig.savefig(os.path.join(d, "errors.png"), dpi=130)
    print(f"\nwritten: {d}/summary.md, {d}/errors.png")


if __name__ == "__main__":
    main()
