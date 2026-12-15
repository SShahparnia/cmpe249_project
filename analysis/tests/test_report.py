"""Tests for analysis/fill_report.py and scripts/render_replay.py (Module 22)."""
import os
import subprocess
import sys
import tempfile
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "analysis"))
sys.path.insert(0, HERE)
import fake_logs  # noqa: E402
import fill_report  # noqa: E402
import make_figures  # noqa: E402

# The keys the final report uses, one of each kind (the report itself is kept outside the repo).
TEMPLATE_TEXT = """
{{inputs.n_runs|int}} {{inputs.logs_digest}} {{inputs.runs_per_block.Q|int}} {{inputs.invalid_runs|int}}
{{q1.mrtsp.m1_house.median_diff|f1}} {{q1.roadmap.m3_warehouse.p_holm|p}} {{q1.mrtsp.m2_office.n_censored|int}}
{{q2.nearest.m1_house.7W.latency_p95_s|ms}} {{q2.roadmap.m1_house.15W.deadline_miss_rate|pct}}
{{h2.mrtsp.7W.slope|f2}} {{q3.break_even.m1_house.7W.mrtsp.k_star_J_per_m|f2}}
{{distance_metric.block_q_censored_d95_fraction|pct}} {{outcome_counts.Q.m1_house.mrtsp.laptop.complete|int}}
{{part2.q1.mrtsp.m3_warehouse_lf.median_rel|pct}} {{part2.q2.roadmap.m3_warehouse_lf.7W.latency_p95_s|ms}}
{{part2.outcome_counts.E.m2_office.nearest.15W.stuck|int}} {{part2.q3.break_even.m1_house.15W.mrtsp.h3_supported}}
"""


class TestFill(unittest.TestCase):
    def test_formats(self):
        self.assertEqual(fill_report.fmt(0.1234, "pct"), "12.3%")
        self.assertEqual(fill_report.fmt(0.01234, "ms"), "12.3 ms")
        self.assertEqual(fill_report.fmt(0.0004, "p"), "< 0.001")
        self.assertEqual(fill_report.fmt(None, "f2"), "n/a")
        self.assertEqual(fill_report.fmt(True, None), "yes")

    def test_extra_numbers_namespace(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name, val in (("a.json", 1.0), ("b.json", 2.0)):
                with open(os.path.join(tmp, name), "w") as f:
                    f.write('{"x": {"y": %s}}' % val)
            tpl, out = os.path.join(tmp, "t.md"), os.path.join(tmp, "o.md")
            with open(tpl, "w") as f:
                f.write("{{x.y|f1}} {{part2.x.y|f1}}")
            rc = fill_report.main(["--numbers", os.path.join(tmp, "a.json"), "--template", tpl, "--out", out,
                                   "--extra", "part2=" + os.path.join(tmp, "b.json")])
            self.assertEqual(rc, 0)
            with open(out) as f:
                self.assertEqual(f.read(), "1.0 2.0")

    def test_missing_keys_are_reported(self):
        text, missing = fill_report.fill("a {{x.y|f1}} b {{z}}", {"x": {"y": 1.234}})
        self.assertEqual(text, "a 1.2 b **MISSING(z)**")
        self.assertEqual(missing, ["z"])

    def test_template_fills_completely_from_pipeline(self):
        with tempfile.TemporaryDirectory() as tmp:
            logs = os.path.join(tmp, "logs")
            os.makedirs(logs)
            study = {"mrtsp": -0.15, "roadmap": -0.05}   # the three study methods (#33 template)
            fake_logs.make_block(logs, "Q", poses=range(6), effects=study, seed=21)
            fake_logs.make_block(logs, "E", poses=range(4), power_modes=("7W", "15W"), effects=study, seed=22)
            for pm in ("7W", "15W"):
                fake_logs.make_idle(logs, pm, 5.0)
            numbers = make_figures.build(logs, os.path.join(tmp, "out"))
            # Part 2 (Section 5.5): same blocks on m3_warehouse_lf, loaded as fill_report --extra part2=...
            logs2 = os.path.join(tmp, "logs2")
            os.makedirs(logs2)
            maps2 = ["m1_house", "m2_office", "m3_warehouse_lf"]
            fake_logs.make_block(logs2, "Q", poses=range(6), effects=study, maps=maps2, seed=23)
            fake_logs.make_block(logs2, "E", poses=range(4), power_modes=("7W", "15W"), effects=study,
                                 maps=maps2, seed=24)
            for pm in ("7W", "15W"):
                fake_logs.make_idle(logs2, pm, 5.0)
            numbers["part2"] = make_figures.build(logs2, os.path.join(tmp, "out2"))
            text, missing = fill_report.fill(TEMPLATE_TEXT, numbers)
            self.assertEqual(missing, [], f"template keys not produced by make_figures: {missing}")
            self.assertNotIn("{{", text)


def _fake_replay_run(root, name, power):
    """Smallest run folder render_replay.py reads: manifest, summary, pose, goals, coverage, one map."""
    import numpy as np
    d = os.path.join(root, name)
    os.makedirs(os.path.join(d, "maps"))
    with open(os.path.join(d, "manifest.yaml"), "w") as f:
        yaml.safe_dump({"map": "m1_house", "start_pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "t_ros_start": 10.0}, f)
    with open(os.path.join(d, "summary.json"), "w") as f:
        f.write('{"t_ros_zero": 10.0, "total_time_s": 20.0, "outcome": "complete", "t_95": 19.0, '
                '"d_95": 4.0, "final_coverage": 0.96}')
    with open(os.path.join(d, "pose.csv"), "w") as f:
        f.write("t_wall,t_ros,x,y,yaw\n" + "".join(f"{1000 + t},{10 + t},{0.2 * t},0,0\n" for t in range(21)))
    with open(os.path.join(d, "goals.csv"), "w") as f:
        f.write("t_wall,t_ros,cycle_id,goal_x,goal_y\n1001,11,0,3.0,0.0\n")
    with open(os.path.join(d, "coverage.csv"), "w") as f:
        f.write("t_ros,distance_m,coverage_frac\n10,0,0.4\n20,2,0.7\n30,4,0.96\n")
    if power:
        with open(os.path.join(d, "power.csv"), "w") as f:
            f.write("t_wall,vdd_in_mW\n" + "".join(f"{1000 + t},{6000 + 10 * t}\n" for t in range(21)))
    w = h = 40
    np.savez(os.path.join(d, "maps", "map_00000.npz"), data=np.zeros(w * h, np.int8), width=w, height=h,
             resolution=0.05, origin_x=-1.0, origin_y=-1.0, origin_yaw=0.0, t_ros=15.0, t_wall=1005.0, map_stamp=15.0)
    return d


class TestReplayVideo(unittest.TestCase):
    def test_renders_two_runs(self):
        try:
            import imageio_ffmpeg  # noqa: F401
        except ImportError:
            self.skipTest("needs imageio-ffmpeg")
        with tempfile.TemporaryDirectory() as tmp:
            a = _fake_replay_run(tmp, "E_mrtsp_m1_house_p00_15W_x", power=True)
            b = _fake_replay_run(tmp, "Q_nearest_m1_house_p00_laptop_x", power=False)
            out = os.path.join(tmp, "demo.mp4")
            subprocess.check_call([sys.executable, os.path.join(REPO, "scripts", "render_replay.py"),
                                   "--speed", "20", "--fps", "5", "--hold", "0.2", "--out", out,
                                   "--run", "mrtsp=" + a, "--run", "nearest|Closest spot|#4C72B0=" + b],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.assertGreater(os.path.getsize(out), 1000)


if __name__ == "__main__":
    unittest.main()
