#!/usr/bin/env python3
"""Build maps/m3_warehouse_lf from maps/m3_warehouse (Part 2, deviation D4).

In the AWS warehouse, collision and visual geometry differ: shelves and a desk block the robot
but are open or invisible to the gpu_lidar (it renders visuals only), and the lidar also sees
past the outer wall in places. The robot then plans into obstacles it cannot see.

This adds, without changing any collision shape:
  * eb_lidar_proxies: visual-only boxes (z 0.05-0.45 m, so the lidar at 0.19 m sees them) over
    every cell where the collision geometry blocks the robot at any body height but the visual
    geometry is invisible to the lidar. Computed with world_to_gt.py (collision geometry at each
    body height vs visual geometry at lidar height), merged into rectangles.
  * eb_perimeter_*: solid boxes exactly over the outer wall cells of the ground truth.
Then it rebuilds the ground truth of the new map with world_to_gt.py.

    python3 maps/tools/make_lidar_fix_world.py        # from the repo root; needs maps/tools deps
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "analysis"))
from coverage import GroundTruth  # noqa: E402

SRC, DST = "m3_warehouse", "m3_warehouse_lf"
INSIDE_X, INSIDE_Y = 6.85, 10.3          # inner faces of the outer wall in the ground truth
GT_TOOL = os.path.join(REPO, "maps", "tools", "world_to_gt.py")


def gt_from(cfg_changes, workdir):
    """Run world_to_gt on a copy of the source map with changed gt_config values."""
    src = os.path.join(REPO, "maps", SRC)
    os.makedirs(workdir)
    shutil.copy(os.path.join(src, f"{SRC}.sdf"), workdir)
    os.symlink(os.path.join(src, "aws_world"), os.path.join(workdir, "aws_world"))
    cfg = yaml.safe_load(open(os.path.join(src, "gt_config.yaml")))
    cfg.update(cfg_changes)
    yaml.safe_dump(cfg, open(os.path.join(workdir, "gt_config.yaml"), "w"))
    subprocess.run([sys.executable, GT_TOOL, "."], cwd=workdir, check=True)
    return GroundTruth.load(workdir)


def rectangles(mask):
    left, out = mask.copy(), []
    H, W = mask.shape
    for i in range(H):
        j = 0
        while j < W:
            if not left[i, j]:
                j += 1
                continue
            k = j
            while k < W and left[i, k]:
                k += 1
            h = 1
            while i + h < H and left[i + h, j:k].all():
                h += 1
            left[i:i + h, j:k] = False
            out.append((i, j, h, k - j))
            j = k
    return out


def box_model(name, x, y, sx, sy):
    g = f"<geometry><box><size>{sx} {sy} 2.0</size></box></geometry>"
    return (f'\n    <model name="{name}"><static>true</static><pose>{x} {y} 1.0 0 0 0</pose><link name="link">'
            f'<collision name="collision">{g}</collision><visual name="visual">{g}'
            '<material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material></visual></link></model>')


def main():
    src_cfg = yaml.safe_load(open(os.path.join(REPO, "maps", SRC, "gt_config.yaml")))
    vis = GroundTruth.load(os.path.join(REPO, "maps", SRC))
    with tempfile.TemporaryDirectory() as tmp:
        body = np.zeros_like(vis.occupied)
        for h in src_cfg["body_heights"]:
            g = gt_from({"lidar_geometry": "collision", "lidar_height": h}, os.path.join(tmp, f"h{h}"))
            assert g.occupied.shape == vis.occupied.shape
            body |= g.occupied
    R, (ox, oy) = vis.resolution, vis.origin[:2]
    H, W = vis.occupied.shape
    X, Y = ox + (np.arange(W) + .5) * R, oy + (np.arange(H) + .5) * R
    inside = (np.abs(Y)[:, None] < INSIDE_Y) & (np.abs(X)[None, :] < INSIDE_X)
    rects = rectangles(body & ~vis.occupied & inside)
    visuals = "\n".join(
        f'<visual name="lp{n}"><pose>{ox + (j + w / 2) * R:.3f} {oy + (i + h / 2) * R:.3f} 0.25 0 0 0</pose>'
        f'<geometry><box><size>{w * R:.3f} {h * R:.3f} 0.4</size></box></geometry>'
        '<material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material></visual>'
        for n, (i, j, h, w) in enumerate(rects))

    s = open(os.path.join(REPO, "maps", SRC, f"{SRC}.sdf")).read()
    s = s.replace(f'<world name="{SRC}">', f'<world name="{DST}">', 1)
    add = ('\n    <model name="eb_lidar_proxies"><static>true</static><pose>0 0 0 0 0 0</pose><link name="link">\n'
           + visuals + '\n    </link></model>'
           + box_model("eb_perimeter_east", 6.925, 0, 0.15, 21.0) + box_model("eb_perimeter_west", -6.925, 0, 0.15, 21.0)
           + box_model("eb_perimeter_north", 0, 10.4, 14.0, 0.2) + box_model("eb_perimeter_south", 0, -10.4, 14.0, 0.2))
    s = s.replace("</world>", add + "\n  </world>", 1)
    hdr = ("<!-- DIAGNOSTIC VARIANT of maps/m3_warehouse (lidar fix). eb_lidar_proxies: visual-only boxes (no collision, "
           "z 0.05-0.45 m) over every cell where the original collision geometry blocks the robot at any body height "
           "(0.05-0.33 m) but the lidar (0.19 m, visual geometry) sees nothing, computed by world_to_gt (collision at each "
           "body height vs visual). eb_perimeter_*: solid boxes over the outer wall. -->")
    s = s.replace("?>", "?>\n" + hdr, 1)

    dst = os.path.join(REPO, "maps", DST)
    os.makedirs(dst, exist_ok=True)
    if not os.path.lexists(os.path.join(dst, "aws_world")):
        os.symlink(os.path.join("..", SRC, "aws_world"), os.path.join(dst, "aws_world"))
    open(os.path.join(dst, f"{DST}.sdf"), "w").write(s)
    cfg = open(os.path.join(REPO, "maps", SRC, "gt_config.yaml")).read()
    open(os.path.join(dst, "gt_config.yaml"), "w").write(re.sub(r"^world: .*$", f"world: {DST}.sdf", cfg, count=1, flags=re.M))
    shutil.copy(os.path.join(REPO, "configs", "start_poses", f"{SRC}.yaml"),
                os.path.join(REPO, "configs", "start_poses", f"{DST}.yaml"))
    print(f"{len(rects)} proxy boxes; rebuilding the ground truth")
    subprocess.run([sys.executable, GT_TOOL, "."], cwd=dst, check=True)


if __name__ == "__main__":
    main()
