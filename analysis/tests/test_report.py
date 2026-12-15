"""Tests for analysis/fill_report.py and scripts/make_demo_video.py (Module 22)."""
import os
import shutil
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


@unittest.skipUnless(shutil.which("ffmpeg"), "needs ffmpeg")
class TestDemoVideo(unittest.TestCase):
    def test_side_by_side(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = []
            for i, method in enumerate(("nearest", "mrtsp")):
                rid = fake_logs.make_run(tmp, "E", method, "m1_house", 0, "7W", 6.0, seed=i)
                run = os.path.join(tmp, rid)
                with open(os.path.join(run, "manifest.yaml")) as f:
                    t0 = float(yaml.safe_load(f)["t_wall_start"])
                vid = os.path.join(tmp, f"{method}.mp4")
                subprocess.check_call(["ffmpeg", "-loglevel", "error", "-f", "lavfi", "-i",
                                       "testsrc=size=320x240:rate=10", "-t", "40", "-pix_fmt", "yuv420p", vid])
                args += ["--run", run, "--video", vid, "--video-start", str(t0 - 2.0)]
            out = os.path.join(tmp, "demo.mp4")
            subprocess.check_call([sys.executable, os.path.join(REPO, "scripts", "make_demo_video.py"), *args,
                                   "--out", out], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.assertGreater(os.path.getsize(out), 10_000)
            with open(out + ".txt") as f:
                self.assertIn("E_nearest_m1_house_p00_7W", f.read())


if __name__ == "__main__":
    unittest.main()
