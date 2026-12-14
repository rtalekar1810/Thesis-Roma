#!/usr/bin/env python3
"""Measure CPU and memory of the running stack, grouped by what each program does.

  cpu_profile.py --seconds 90 --out results/cpu_nav.json [--label nav]

Samples every process once per second (psutil). CPU is in "% of one core" (100 = one core fully
busy; this laptop has 20 hardware threads = 2000). Memory = resident memory (RSS).
Groups say where the program runs on the real robot: SIM = simulation only (not on the robot),
ROBOT = on the Jetson, LAPTOP = on the laptop (viewer, our detectors).
"""
import argparse
import json
import re
import time

import psutil

GROUPS = [  # (group, where it runs on the real robot, regex on the command line)
    ("Simulation: Gazebo + bridges", "SIM", r"ign gazebo|gz sim|ruby .*ign|parameter_bridge|ros_gz|create.*rosbot|gz_bridge"),
    ("Robot drivers + wheel odometry (EKF)", "ROBOT",
     r"controller_manager|ros2_control_node|robot_state_publisher|ekf_node|laser_filters|scan_to_scan_filter_chain|spawner"),
    ("Map building (slam_toolbox)", "ROBOT", r"slam_toolbox"),
    ("Nav2 (AMCL, planner, MPPI controller, costmaps)", "ROBOT",
     r"component_container|nav2_|controller_server|planner_server|bt_navigator|behavior_server|amcl|map_server|"
     r"smoother_server|velocity_smoother|waypoint_follower|lifecycle_manager"),
    ("Camera: depth -> 3D obstacle points", "ROBOT", r"depth_obstacles\.py"),
    ("EKF localizer (instead of AMCL)", "ROBOT", r"ekf_localizer\.py"),
    ("UKF localizer (instead of AMCL)", "ROBOT", r"ukf_localizer\.py"),
    ("HYBRID localizer (EKF + monitor)", "ROBOT", r"hybrid_localizer\.py"),
    ("ORB relocalizer (camera)", "ROBOT", r"orb_relocalizer\.py"),
    ("Camera: 3D furniture mapper", "LAPTOP", r"furniture_mapper\.py"),
    ("New-object detector", "LAPTOP", r"new_object_detector\.py"),
    ("Frontier explorer (mapping only)", "LAPTOP", r"frontier_explorer\.py"),
    ("RViz viewer", "LAPTOP", r"rviz2"),
    ("Test tools (tour, walking person)", "SIM", r"goal_tour\.py|obstacles\.py|track_sampler"),
]
SKIP = r"cpu_profile\.py|ros2 daemon|_ros2_daemon|gnome-terminal|bash -c source|ros2 launch|tee "


def group_of(cmd):
    if re.search(SKIP, cmd):
        return None
    for name, where, rx in GROUPS:
        if re.search(rx, cmd):
            return name
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=int, default=90)
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    procs = {}
    samples = []
    for _ in range(a.seconds + 1):
        cpu = {g[0]: 0.0 for g in GROUPS}
        mem = {g[0]: 0.0 for g in GROUPS}
        for p in psutil.process_iter(["pid", "cmdline"]):
            try:
                cmd = " ".join(p.info["cmdline"] or [])
                g = group_of(cmd)
                if g is None:
                    continue
                if p.pid not in procs:
                    procs[p.pid] = p
                    p.cpu_percent(None)          # first call only starts the measurement
                    continue
                cpu[g] += procs[p.pid].cpu_percent(None)
                mem[g] += p.memory_info().rss / 2 ** 20
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        samples.append(dict(cpu=cpu, mem=mem, total=psutil.cpu_percent(None)))
        time.sleep(1.0)
    samples = samples[2:]                        # the first readings are incomplete
    n = len(samples)
    rows = []
    for name, where, _ in GROUPS:
        c = [s["cpu"][name] for s in samples]
        m = [s["mem"][name] for s in samples]
        rows.append(dict(group=name, where=where, cpu_mean=round(sum(c) / n, 1),
                         cpu_peak=round(max(c), 1), mem_mb=round(max(m))))
    total = sum(s["total"] for s in samples) / n
    res = dict(label=a.label, seconds=n, cores=psutil.cpu_count(), machine_cpu_percent=round(total, 1), rows=rows)
    json.dump(res, open(a.out, "w"), indent=1)
    print(f"\n{a.label}: {n} s, CPU in % of one core (this machine: {psutil.cpu_count()} threads)")
    print(f"{'group':50s} {'runs on':7s} {'mean':>6s} {'peak':>6s} {'memory':>8s}")
    for r in rows:
        if r["cpu_mean"] or r["mem_mb"]:
            print(f"{r['group']:50s} {r['where']:7s} {r['cpu_mean']:6.0f} {r['cpu_peak']:6.0f} {r['mem_mb']:6d} MB")
    for where in ("ROBOT", "LAPTOP", "SIM"):
        c = sum(r["cpu_mean"] for r in rows if r["where"] == where)
        m = sum(r["mem_mb"] for r in rows if r["where"] == where)
        print(f"  total {where:7s}: {c:6.0f} % of one core, {m:6d} MB")
    print(f"  whole machine busy: {total:.0f} % of all {psutil.cpu_count()} threads")


if __name__ == "__main__":
    main()
