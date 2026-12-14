#!/usr/bin/env python3
"""Diagnose why runs end `stuck` or `timeout` (diagnostic tool, not part of the study pipeline).

For each run folder under LOGS_DIR it reports the outcome, where the robot was in its last
stuck window, what the planner was asking for, how Nav2 answered, and whether the goals
were reachable on the ground-truth map. Usage:

    python3 analysis/diagnose_stuck.py logs_diag [--window 60]
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import sys

import numpy as np
import pandas as pd
import yaml
from scipy import ndimage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coverage import GroundTruth  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STATUS = {4: "succeeded", 5: "canceled", 6: "aborted"}
LOG_PATTERNS = {
    "no_valid_path": r"(?i)(no valid path|failed to create plan|planner failed|GridBased.*fail)",
    "goal_rejected": r"(?i)goal (was )?rejected",
    "progress_fail": r"(?i)failed to make progress",
    "collision_ahead": r"(?i)collision ahead|in collision",
    "start_occupied": r"(?i)start(ing)? (cell|point|pose).*(occupied|lethal|collision)",
    "goal_occupied": r"(?i)goal.*(occupied|lethal|in collision|not in a free)",
    "recovery": r"(?i)(running|executing) (spin|backup|wait|clear)",
    "controller_fail": r"(?i)controller.*(fail|abort)",
    "tf_error": r"(?i)(extrapolation|lookup would require|tf.*timeout)",
    "safety_stop": r"(?i)(hazard|cliff|bump|safety)",
}


def load_gt(map_name):
    d = os.path.join(REPO, "maps", map_name)
    return GroundTruth.load(d)


def cell(gt, x, y):
    ox, oy, _ = gt.origin
    c, r = int((x - ox) / gt.resolution), int((y - oy) / gt.resolution)
    return (r, c) if 0 <= r < gt.occupied.shape[0] and 0 <= c < gt.occupied.shape[1] else None


def to_world(start, x, y):
    """SLAM map frame -> Gazebo world frame (analysis/coverage.py: map starts at the spawn pose)."""
    c, s = np.cos(start["yaw"]), np.sin(start["yaw"])
    return c * x - s * y + start["x"], s * x + c * y + start["y"]


def wall_clearance(gt, dist_m, x, y):
    rc = cell(gt, x, y)
    return float(dist_m[rc]) if rc else float("nan")


def read_csv(path):
    try:
        return pd.read_csv(path)
    except (OSError, pd.errors.EmptyDataError):
        return pd.DataFrame()


def scan_logs(run_dir, t_from_wall=None):
    counts = {k: 0 for k in LOG_PATTERNS}
    examples = {}
    for f in glob.glob(os.path.join(run_dir, "stdout", "*.log")):
        with open(f, errors="replace") as fh:
            for line in fh:
                for k, pat in LOG_PATTERNS.items():
                    if re.search(pat, line):
                        counts[k] += 1
                        examples.setdefault(k, f"{os.path.basename(f)}: {line.strip()[:160]}")
    return {k: v for k, v in counts.items() if v}, examples


def diagnose(run_dir, window):
    man = yaml.safe_load(open(os.path.join(run_dir, "manifest.yaml")))
    summ = {}
    sp = os.path.join(run_dir, "summary.json")
    if os.path.exists(sp):
        summ = json.load(open(sp))
    out = {"run": os.path.basename(run_dir), "method": man.get("method"), "map": man.get("map"),
           "outcome": man.get("outcome"), "reason": man.get("reason"),
           "coverage": summ.get("final_coverage"), "distance_m": summ.get("total_distance_m"),
           "sim_s": summ.get("total_time_s"), "rtf": man.get("rtf") or man.get("rtf_measured"),
           "sensors": man.get("sensor_setup_detected")}

    pose = read_csv(os.path.join(run_dir, "pose.csv"))
    goals = read_csv(os.path.join(run_dir, "goals.csv"))
    nav = read_csv(os.path.join(run_dir, "nav2_results.csv"))
    cyc = read_csv(os.path.join(run_dir, "cycles.csv"))
    start = man.get("start_pose")
    if start:   # report every position in the world frame, the frame of gt.yaml and the .sdf
        if not pose.empty:
            pose["x"], pose["y"] = to_world(start, pose["x"], pose["y"])
        if not goals.empty:
            goals["goal_x"], goals["goal_y"] = to_world(start, goals["goal_x"], goals["goal_y"])

    if not nav.empty:
        out["nav2_all"] = {STATUS.get(int(s), str(s)): int(n) for s, n in nav["status"].value_counts().items()}

    if pose.empty:
        return out, {}
    t_end = float(pose["t_ros"].iloc[-1])
    t0 = t_end - window
    last = pose.iloc[-1]
    out["final_xy"] = (round(float(last.x), 2), round(float(last.y), 2))
    w = pose[pose.t_ros >= t0]
    out["moved_in_window_m"] = round(float(np.hypot(w.x - w.x.iloc[0], w.y - w.y.iloc[0]).max()), 3)
    yaw = np.unwrap(w["yaw"].to_numpy())
    out["turned_in_window_rad"] = round(float(np.abs(np.diff(yaw)).sum()), 1) if len(yaw) > 1 else 0.0

    if not nav.empty:
        nw = nav[nav.t_ros >= t0]
        out["nav2_window"] = {STATUS.get(int(s), str(s)): int(n) for s, n in nw["status"].value_counts().items()}
    if not cyc.empty:
        cw = cyc[cyc.t_ros_start >= t0]
        out["cycles_window"] = int(len(cw))
        if "n_frontiers" in cw and len(cw):
            out["frontiers_window_last"] = int(cw["n_frontiers"].iloc[-1])

    gt = load_gt(out["map"])
    if gt is not None:
        free_or_reach = gt.reachable
        dist_m = ndimage.distance_transform_edt(~gt.occupied) * gt.resolution
        out["robot_wall_clearance_m"] = round(wall_clearance(gt, dist_m, last.x, last.y), 2)
        if not goals.empty:
            gw = goals[goals.t_ros >= t0]
            if gw.empty:
                gw = goals.tail(5)
            uniq = gw[["goal_x", "goal_y"]].round(1).drop_duplicates()
            out["goals_window_n"] = int(len(gw))
            out["goals_window_unique"] = int(len(uniq))
            info = []
            for _, g in uniq.tail(5).iterrows():
                rc = cell(gt, g.goal_x, g.goal_y)
                info.append({
                    "goal": (float(g.goal_x), float(g.goal_y)),
                    "dist_from_robot_m": round(float(np.hypot(g.goal_x - last.x, g.goal_y - last.y)), 2),
                    "gt_reachable": bool(free_or_reach[rc]) if (rc and free_or_reach is not None) else None,
                    "gt_wall_clearance_m": round(wall_clearance(gt, dist_m, g.goal_x, g.goal_y), 2),
                })
            out["last_goals"] = info

    counts, examples = scan_logs(run_dir)
    out["log_hits"] = counts
    return out, examples


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs_dir")
    ap.add_argument("--window", type=float, default=60.0, help="seconds (sim) before the end to inspect")
    a = ap.parse_args()
    runs = sorted(d for d in glob.glob(os.path.join(a.logs_dir, "*")) if os.path.isfile(os.path.join(d, "manifest.yaml")))
    for d in runs:
        out, ex = diagnose(d, a.window)
        print("=" * 100)
        for k, v in out.items():
            print(f"{k:24s} {v}")
        for k, v in ex.items():
            print(f"  e.g. {k:16s} {v}")


if __name__ == "__main__":
    main()
