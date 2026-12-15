#!/usr/bin/env python3
"""Demo video: side-by-side replay of recorded ExploreBench runs (Module 22).

Everything drawn comes from the run folders. Nothing is simulated or smoothed into data that was
not recorded:
  maps/map_*.npz   SLAM map snapshots (every 5 s of sim time), drawn in the world frame
  pose.csv         robot pose (10 Hz) -> path and driven distance
  goals.csv        goals the planner sent
  coverage.csv     coverage of the ground-truth reference cells at each snapshot
  power.csv        Jetson board power (VDD_IN), time-aligned through pose.csv (t_wall -> t_ros)
  summary.json     outcome, d_95, t_95
The ground-truth walls (maps/<map>/gt.pgm) are drawn faintly so viewers see what is still unknown.

    python3 scripts/render_replay.py --speed 8 --out demo_replay.mp4 \
        --run nearest=logs/E_nearest_m1_house_p00_15W_... \
        --run mrtsp=logs/E_mrtsp_m1_house_p00_15W_... \
        --run roadmap=logs/E_roadmap_m1_house_p00_15W_...

    # two runs with custom panel titles and colours ("method|title|colour=run dir"):
    python3 scripts/render_replay.py --speed 16 --out before_after.mp4 --title "Before and after" \
        --run "mrtsp|Before: original setup|#C44E52=<part 1 run>" \
        --run "mrtsp|After: with our bug fixes|#55A868=<part 2 run>"

Works from the run folders alone, so no screen recording is needed. power.csv is optional (Block Q
runs have none; the power panel then stays empty). Needs matplotlib and imageio-ffmpeg (bundled
ffmpeg binary, pip install imageio-ffmpeg).
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os

import imageio_ffmpeg
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import matplotlib.transforms as mtransforms  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402

plt.rcParams["animation.ffmpeg_path"] = imageio_ffmpeg.get_ffmpeg_exe()
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
TITLE = {"nearest": "Closest spot first\n(nearest frontier)", "mrtsp": "Plans an efficient order\n(MRTSP)",
         "roadmap": "Plans over a roadmap\n(roadmap-explorer)"}
COLOR = {"nearest": "#4C72B0", "mrtsp": "#DD8452", "roadmap": "#55A868"}


def read_csv(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]} if rows else {}


class Run:
    def __init__(self, spec, d):
        # spec: "method" or "method|panel title|color"
        parts = spec.split("|")
        self.method, self.dir = parts[0], d
        self.title = parts[1].replace("\\n", "\n") if len(parts) > 1 else TITLE[self.method]
        self.color = parts[2] if len(parts) > 2 else COLOR[self.method]
        self.man = yaml.safe_load(open(os.path.join(d, "manifest.yaml")))
        self.summary = json.load(open(os.path.join(d, "summary.json")))
        self.t0 = float(self.summary.get("t_ros_zero", self.man["t_ros_start"]))
        self.t_end = float(self.summary["total_time_s"])
        sp = self.man["start_pose"]
        self.x0, self.y0, self.yaw0 = float(sp["x"]), float(sp["y"]), float(sp["yaw"])
        pose = read_csv(os.path.join(d, "pose.csv"))
        self.pt = pose["t_ros"] - self.t0
        self.pw = pose["t_wall"]
        self.px, self.py = self.to_world(pose["x"], pose["y"])
        step = np.hypot(np.diff(self.px), np.diff(self.py))
        self.pdist = np.concatenate([[0.0], np.cumsum(step)])
        g = read_csv(os.path.join(d, "goals.csv"))
        self.gt_ = g["t_ros"] - self.t0 if g else np.array([])
        self.gx, self.gy = self.to_world(g["goal_x"], g["goal_y"]) if g else (np.array([]), np.array([]))
        c = read_csv(os.path.join(d, "coverage.csv"))
        self.ct, self.cov = c["t_ros"] - self.t0, c["coverage_frac"]
        pf = os.path.join(d, "power.csv")
        p = read_csv(pf) if os.path.isfile(pf) else {}
        if p:
            order = np.argsort(self.pw)
            pt = np.interp(p["t_wall"], self.pw[order], self.pt[order])      # wall -> sim time
            keep = (pt >= 0) & (pt <= self.t_end)
            self.powt, self.powW = pt[keep], p["vdd_in_mW"][keep] / 1000.0
        else:
            self.powt, self.powW = np.array([]), np.array([])
        self.snaps = []
        for f in sorted(glob.glob(os.path.join(d, "maps", "map_*.npz"))):
            z = np.load(f)
            self.snaps.append((float(z["t_ros"]) - self.t0, z))
        self.snaps.sort(key=lambda s: s[0])

    def to_world(self, x, y):
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        return self.x0 + c * x - s * y, self.y0 + s * x + c * y

    def snapshot_rgba(self, z):
        w, h = int(z["width"]), int(z["height"])
        v = z["data"].reshape(h, w).astype(np.int16)
        img = np.zeros((h, w, 4))
        free = (v >= 0) & (v <= 25)
        occ = v >= 65
        img[free] = matplotlib.colors.to_rgba(self.color, 0.28)
        img[occ] = (0.1, 0.1, 0.1, 1.0)
        return img

    def snapshot_transform(self, z, ax):
        # cell frame -> SLAM map frame -> world frame
        tr = (mtransforms.Affine2D().scale(float(z["resolution"])).rotate(float(z["origin_yaw"]))
              .translate(float(z["origin_x"]), float(z["origin_y"]))
              .rotate(self.yaw0).translate(self.x0, self.y0))
        return tr + ax.transData

    def state(self, t):
        t = min(t, self.t_end)
        i = max(0, np.searchsorted(self.pt, t, side="right") - 1)
        j = np.searchsorted(self.ct, t, side="right") - 1
        cov = self.cov[j] if j >= 0 else 0.0
        k = np.searchsorted(self.gt_, t, side="right") - 1
        goal = (self.gx[k], self.gy[k]) if k >= 0 else None
        return i, cov, goal


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="append", required=True, help="method=run_dir (left to right)")
    ap.add_argument("--speed", type=float, default=8.0)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--hold", type=float, default=3.0, help="seconds of video to hold at the end")
    ap.add_argument("--caption", default="Real runs · same house, same start · planner, mapping and "
                                          "navigation on the Jetson Orin Nano (15 W)")
    ap.add_argument("--title", default="Where should the robot go next?  Three planners explore the same unknown house")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    runs = [Run(*spec.split("=", 1)) for spec in a.run]
    map_name = runs[0].man["map"]

    # ground truth walls, world frame
    gtm = yaml.safe_load(open(os.path.join(REPO, "maps", map_name, "gt.yaml")))
    gimg = plt.imread(os.path.join(REPO, "maps", map_name, gtm["image"]))
    gimg = gimg if gimg.ndim == 2 else gimg[..., 0]
    gres, (gox, goy) = float(gtm["resolution"]), gtm["origin"][:2]
    gh, gw = gimg.shape
    walls = np.zeros((gh, gw, 4))
    walls[gimg < (0.35 if gimg.max() <= 1 else 90)] = (0.55, 0.55, 0.55, 0.45)
    gext = [gox, gox + gw * gres, goy, goy + gh * gres]
    ys, xs = np.nonzero(walls[..., 3] > 0)
    pad = 0.6
    xlim = (gox + xs.min() * gres - pad, gox + (xs.max() + 1) * gres + pad)
    ylim = (goy + (gh - ys.max() - 1) * gres - pad, goy + (gh - ys.min()) * gres + pad)

    fig = plt.figure(figsize=(19.2, 10.8), dpi=100, facecolor="white")
    nc = len(runs)
    gs = fig.add_gridspec(2, 2 * nc, height_ratios=[2.5, 1.0], left=0.055, right=0.985, top=0.83,
                          bottom=0.09, hspace=0.30, wspace=0.08)
    fig.text(0.5, 0.955, a.title,
             ha="center", va="center", fontsize=26, weight="bold")
    fig.text(0.5, 0.915, a.caption + f" · replayed at {a.speed:g}× speed",
             ha="center", va="center", fontsize=15, color="#444")
    clock = fig.text(0.5, 0.875, "", ha="center", va="center", fontsize=17, family="monospace",
                     bbox=dict(boxstyle="round,pad=0.3", fc="#eee", ec="none"))

    panels = []
    for col, r in enumerate(runs):
        ax = fig.add_subplot(gs[0, 2 * col:2 * col + 2])
        ax.imshow(walls, extent=gext, origin="upper", interpolation="nearest", zorder=1)
        ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect("equal")
        ax.set_xticks([]); ax.set_yticks([])
        for s in ax.spines.values():
            s.set_color(r.color); s.set_linewidth(3)
        ax.set_title(r.title, fontsize=19, color=r.color, weight="bold")
        trail, = ax.plot([], [], color=r.color, lw=2.2, zorder=4)
        bot, = ax.plot([], [], "o", ms=13, mfc=r.color, mec="black", mew=1.5, zorder=12)
        goal, = ax.plot([], [], "*", ms=22, mfc="gold", mec="black", mew=1.2, zorder=5)
        stat = ax.text(0.5, -0.04, "", transform=ax.transAxes, ha="center", va="top", fontsize=17)
        banner = ax.text(0.5, 0.9, "", transform=ax.transAxes, ha="center", va="center", fontsize=20,
                         weight="bold", color="white", zorder=10,
                         bbox=dict(boxstyle="round,pad=0.5", fc=r.color, ec="none", alpha=0.0))
        panels.append(dict(ax=ax, trail=trail, bot=bot, goal=goal, stat=stat, banner=banner, img=None,
                           snap=-1))

    t_max = max(r.t_end for r in runs)
    axc = fig.add_subplot(gs[1, 0:2 * nc - 2 if nc > 2 else nc])
    axp = fig.add_subplot(gs[1, 2 * nc - 2 if nc > 2 else nc:])
    covlines, powlines = [], []
    for r in runs:
        covlines.append(axc.step([], [], where="post", color=r.color, lw=2.5)[0])
        powlines.append(axp.plot([], [], color=r.color, lw=1.6)[0])
    axc.axhline(95, color="black", ls="--", lw=1)
    axc.text(1, 96.5, "95% mapped = done", va="bottom", fontsize=12)
    axc.set_xlim(0, t_max * 1.12); axc.set_ylim(30, 100)
    axc.set_ylabel("building mapped (%)", fontsize=14); axc.set_xlabel("time (s)", fontsize=13)
    axc.tick_params(labelsize=12)
    pw = [r.powW for r in runs if len(r.powW)]
    pmax = max(x.max() for x in pw) if pw else 1.0
    pmin = min(x.min() for x in pw) if pw else 0.0
    axp.set_xlim(0, t_max); axp.set_ylim(pmin * 0.95, pmax * 1.03)
    axp.set_ylabel("Jetson board power (W)", fontsize=14); axp.set_xlabel("time (s)", fontsize=13)
    axp.tick_params(labelsize=12)
    for x in (axc, axp):
        x.spines["top"].set_visible(False); x.spines["right"].set_visible(False)
    fig.text(0.03, 0.015, "Run folders: " + ", ".join(os.path.basename(r.dir) for r in runs),
             fontsize=9, color="#777")

    dt = a.speed / a.fps
    n = int(math.ceil(t_max / dt)) + int(a.hold * a.fps) + 1
    writer = FFMpegWriter(fps=a.fps, codec="libx264", bitrate=8000, extra_args=["-pix_fmt", "yuv420p"])
    with writer.saving(fig, a.out, dpi=100):
        for f in range(n):
            t = min(f * dt, t_max)
            clock.set_text(f"time since start: {t:4.0f} s")
            for r, p, cl, pl in zip(runs, panels, covlines, powlines):
                tr = min(t, r.t_end)
                i, cov, goal = r.state(tr)
                k = max(0, np.searchsorted([s[0] for s in r.snaps], tr, side="right") - 1)
                if k != p["snap"] and r.snaps:
                    if p["img"] is not None:
                        p["img"].remove()
                    z = r.snaps[k][1]
                    p["img"] = p["ax"].imshow(r.snapshot_rgba(z), origin="lower", interpolation="nearest",
                                              extent=[0, int(z["width"]), 0, int(z["height"])], zorder=2,
                                              transform=r.snapshot_transform(z, p["ax"]))
                    p["snap"] = k
                p["trail"].set_data(r.px[: i + 1], r.py[: i + 1])
                p["bot"].set_data([r.px[i]], [r.py[i]])
                done = t >= r.t_end
                p["goal"].set_data(([goal[0]], [goal[1]]) if goal and not done else ([], []))
                p["stat"].set_text(f"driven {r.pdist[i]:5.1f} m    mapped {100 * cov:3.0f}%")
                if done:
                    if r.summary["outcome"] == "complete":
                        msg = f"95% mapped after {r.summary['d_95']:.1f} m ({r.summary['t_95']:.0f} s)"
                    else:
                        msg = f"Got {r.summary['outcome']} at {100 * r.summary['final_coverage']:.0f}% mapped"
                    p["banner"].set_text(msg)
                    p["banner"].get_bbox_patch().set_alpha(0.92)
                m = r.ct <= tr
                cl.set_data(np.append(r.ct[m], tr), 100 * np.append(r.cov[m], r.cov[m][-1] if m.any() else 0))
                q = r.powt <= tr
                pl.set_data(r.powt[q], r.powW[q])
            writer.grab_frame()
    print(f"wrote {a.out}: {n} frames, {n / a.fps:.1f} s")


if __name__ == "__main__":
    main()
