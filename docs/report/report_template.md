<!--
Report template (Module 22). Do not type numbers by hand: every number is a double-brace placeholder
(a numbers.json path and an optional format, see analysis/fill_report.py), filled by `python3 analysis/fill_report.py` after `python3 analysis/make_figures.py`.
Edit the prose here; never edit docs/report/report.md (it is generated). Prose marked TODO is written
once the results are in. Paths below assume Block E power modes 7W and MAXN_SUPER: rename the keys to
the modes chosen in docs/power_modes.md.
-->

# ExploreBench: Is Information-Aware Frontier Selection Worth Its Compute on an Embedded Robot?

Shervan Shahparnia, Joey Manivong, Aaron Sam · CMPE 249, Fall 2026

## Abstract

TODO (written last). State the question, the setup (3 planners, 3 maps, TurtleBot 4 in Gazebo, Jetson Orin Nano), and the three findings with their numbers: Q1 (`d_95` difference), Q2 (latency, energy), Q3 (break-even `k*`).

## 1. Research question

Does choosing frontiers with information-aware planners (MRTSP, roadmap-explorer) instead of nearest-frontier make exploration shorter enough to pay for their extra computation, when that computation runs on an embedded board? Figure 1 is the answer in one picture.

![Figure 1: d_95 vs. planner energy above idle, Block E](../../analysis/out/fig_q3_pareto.png)

Pre-registered hypotheses (`docs/preregistration.md`, tag `prereg-v1`): H1 (quality), H2 (compute grows with the number of frontiers), H3 (trade-off).

## 2. Related work

TODO, from `docs/literature.md` (11 works). The gap: no surveyed work reports exploration quality and embedded compute/energy as one trade-off.

## 3. Methods compared

Three planners behind one harness, each the authors' or a maintained implementation pinned to one commit (`docs/baseline_provenance.md`): `nearest` (m-explore-ros2, `gain_scale = 0`), `mrtsp` (frontier_exploration_ros2, greedy MRTSP, a third-party implementation of Liu et al. 2025, mapped in `docs/mrtsp_mapping.md`), `roadmap` (roadmap-explorer, the adaptive frontier roadmap of FIT-SLAM 2, Saravanan et al.; information gain plus a TSP-style ordering of frontiers). ARiADNE (ARiADNE-ROS-Planner) was the planned third method; it failed the pre-set fallback rule on `m3_warehouse` and was replaced by roadmap-explorer on 2026-11-29, before `prereg-v1` (`docs/baseline_provenance.md`). Common rules in `docs/common_rules.md`: same SLAM, Nav2, robot, sensors, replanning rate and timeout for every method; each method keeps its own goal-commitment logic.

## 4. Experimental protocol

- Maps: M1 AWS small house, M2 office corridor (ours), M3 AWS small warehouse, converted to Ignition Fortress; ground truth rasterized from the world geometry (`maps/`).
- Start poses: 20 per map, seed 249, ≥ 0.35 m clearance, ≥ 1.5 m apart (`configs/start_poses/`).
- Blocks: Q (quality, laptops): {{inputs.runs_per_block.Q|int}} runs; E (energy, Jetson): {{inputs.runs_per_block.E|int}} runs; invalid runs rerun: {{inputs.invalid_runs|int}}.
- Metrics and statistics exactly as pre-registered: `d_95`, energy above idle, decision latency; bootstrap CI of the median paired difference, Wilcoxon, Holm across maps.

### 4.1 Two parts: Part 1 on WSL as pre-registered, Part 2 on native Ubuntu with fixes

<!-- Numbers in this subsection are diagnostic counts quoted from docs/deviations_part2.md and the run
folders it names (logs_diag/, logs_fix/, logs_verify/), and Part 1 counts from analysis/out/numbers.json
at commit 89a0752; they are not results of the analysis pipeline, so they are not placeholders. -->

**Part 1** is the study exactly as pre-registered (`prereg-v1`). The sim machine was a Windows 11 PC (RTX 3060) running ROS 2 in WSL2 (Ubuntu 22.04). Gazebo rendered on the CPU (`LIBGL_ALWAYS_SOFTWARE=1`). With WSL's GPU driver the TB4 depth camera crashed Gazebo (`docs/sim_setup.md`), and with CPU rendering the stock sensor rates ran far below real time. The sensor rates were therefore cut for every machine: camera removed, lidar and hazard sensors at 10 Hz (`docs/common_rules.md`, option D). Most Part 1 runs did not finish. In Block Q, 29 of 135 runs reached 95% coverage, 98 were stuck and 8 timed out. None of the 45 office runs completed, and most `d_95` pairs in Section 5.1 of Part 1 are censored.

**Platform switch.** Part 2 runs on the same PC, booted into native Ubuntu 22.04 (24 threads, 62 GB). The ROS 2 Humble, Ignition Fortress and TurtleBot 4 stack and the option D sensor rates are unchanged; every manifest records the detected sensor setup. What changed with the platform:

- Gazebo now renders on the RTX 3060 instead of the CPU.
- The WSL-specific workarounds for the Jetson link are gone. These were mirrored networking, a Hyper-V firewall rule, a USB-C interface that was renamed on every Jetson reboot, a keep-alive so Windows did not stop the distro (and its SSH server) when idle, and `ros2 --no-daemon` (`docs/jetson_setup.md` §4). The Jetson now reaches the PC directly over USB-C (192.168.55.100) with key-only SSH on port 2222. Gazebo started by the Jetson renders on the logged-in desktop's display.
- Block Q ran as three parallel slots on the one PC, each isolated by its own `ROS_DOMAIN_ID` (50–52) and Gazebo partition (`scripts/run_batch.py --slot`). Block E still runs one run at a time.

**The platform was not what got runs stuck.** Before changing anything, pose 0 of every map and method was rerun on Ubuntu with the Part 1 configuration (`logs_diag/`). Only 2 of 9 runs completed and 7 got stuck, the same pattern as Part 1. Each stuck run was then traced to its cause (`analysis/diagnose_stuck.py`: robot motion, goals, Nav2 results and log errors in the last window). The causes were defects in the planners' code, their configuration, Nav2 and the warehouse world, listed below. Every change is a deviation from `prereg-v1` (`docs/deviations_part2.md`, D1–D4).

**What made each method work.**

| Method | Failure in Part 1 configuration | Change in Part 2 |
|---|---|---|
| `nearest` (m-explore-ros2) | A frontier whose centroid lies in already-known space stays open after its goal is reached. explore_lite reselects it immediately; each success resets its progress timer, and its blacklist only acts on an active goal, so the robot stands still "succeeding" (770 SUCCEEDED results while moving 5 mm in one office run). | Patch: if the selected frontier is the goal just reached (within 1 cm), blacklist it and replan (`methods/patches/m-explore-ros2-unblock-reached-goal.patch`). |
| `mrtsp` (frontier_exploration_ros2) | Its goal-preemption logic cancelled a goal once the frontier's visible gain was "exhausted", then reselected the same frontier (44 of 45 cancels in one debug run). | Package options: `goal_preemption_enabled: false`, `frontier_suppression_enabled: true` (`configs/methods/mrtsp.yaml`). Turning preemption off alone was not enough. |
| `roadmap` (roadmap-explorer) | Two problems. (1) While a goal is active, every behaviour-tree tick re-sent it to Nav2 as a goal update. Nav2's default tree skips all recovery behaviours while the goal is being updated, so a robot pinned against a wall was never backed out. (2) The tree ticked at about 14 Hz, so Nav2 replanned at about 12 Hz. | Patch: do not re-send a goal within 1 cm of the last one (`methods/patches/roadmap-explorer-unchanged-goal.patch`), the rule the other two methods already follow. Config: `bt_sleep_ms: 1000` (package default 70), matching the common 1 s replanning period. |
| all methods (Nav2, `configs/nav2.yaml`) | The DWB controller output exactly zero forward speed for 60 s with the goal 1.33 m away and no hazard active. Part 1 had also tightened the planner tolerance to 0.1 m (against the nearest deadlock that the patch above now fixes at its source); with 0.1 m, nearest alternated between goals inside walls. | Regulated Pure Pursuit controller instead of DWB, with DWB's speed limits (0.26 m/s, 1.0 rad/s); planner `tolerance` 0.5 m and a stateful goal checker, back to the TB4 defaults. |

**What changed in the maps.** M1 house and M2 office are unchanged. M3 warehouse is replaced by `m3_warehouse_lf` (`maps/tools/make_lidar_fix_world.py`, which reproduces it byte for byte). In the AWS warehouse, the collision geometry and the visual geometry differ. Our GPU lidar sees only visual geometry, so the robot was blocked by shelves and a desk that its lidar could not see, and some lidar rays passed through the outer wall. The fix leaves the collision geometry as it was and adds two things:

- visual-only boxes over every cell where the collision geometry blocks the robot at any body height but the lidar sees nothing;
- solid boxes over the outer wall.

At start pose 1, the share of rays within 0.1 m of the ground truth rose from 70% to 87%, and hits outside the building fell from 35 to 0. A first attempt that reused the collision meshes as visuals did not work: the meshes are single-sided and stayed invisible to the lidar. The reachable area changes from 235.5 to 232.5 m², and all 20 start poses remain valid. Because of this change, Part 1 and Part 2 warehouse numbers are not directly comparable.

**Tried and rejected.**
- A lighter SLAM setting (update only after 0.1 m or 0.1 rad of motion) made three failing warehouse runs worse.
- The stock TB4 Nav2 configuration alone, without the method fixes, still got roadmap stuck in the office.

**Verification before the rerun.** We ran 21 runs with the final fix set (`logs_verify/`). 13 of them reached 95% coverage, and all 21 passed 60%, so none is censored for the `d_60` fallback metric. Only then were Blocks Q and E rerun, with schedules regenerated from the same seeds and the new warehouse world.

**Infrastructure fix during Block E (not a deviation).** With Gazebo on the PC and the stack on the Jetson, the harness never stopped the remote Gazebo at the end of a run. Its launch line backgrounded the whole `cd && source && export && setsid …` chain, so the saved pid belonged to a subshell, not to Gazebo's process group. The leftover sim then shared the next run's Gazebo partition and slowed it to RTF 0.05. Fixed in `harness/run.py` (PR #35). The two runs affected were invalid and were rerun. Part 1's Block E had a related failure, an orphan Gazebo after a `/clock` stall (`docs/run_log.md`, 2026-11-30), which was handled then by cleaning the sim PC before every run.

## 5. Results

### 5.1 Q1: exploration quality (Block Q)

![Figure 2: coverage vs. distance](../../analysis/out/fig_q1_coverage.png)

| map | MRTSP vs nearest: median Δd_95 (95% CI) | rel. | Holm p | roadmap vs nearest: median Δd_95 (95% CI) | rel. | Holm p |
|-----|----|----|----|----|----|----|
| M1 house | {{q1.mrtsp.m1_house.median_diff|f1}} m ({{q1.mrtsp.m1_house.ci_low|f1}}, {{q1.mrtsp.m1_house.ci_high|f1}}) | {{q1.mrtsp.m1_house.median_rel|pct}} | {{q1.mrtsp.m1_house.p_holm|p}} | {{q1.roadmap.m1_house.median_diff|f1}} m ({{q1.roadmap.m1_house.ci_low|f1}}, {{q1.roadmap.m1_house.ci_high|f1}}) | {{q1.roadmap.m1_house.median_rel|pct}} | {{q1.roadmap.m1_house.p_holm|p}} |
| M2 office | {{q1.mrtsp.m2_office.median_diff|f1}} m ({{q1.mrtsp.m2_office.ci_low|f1}}, {{q1.mrtsp.m2_office.ci_high|f1}}) | {{q1.mrtsp.m2_office.median_rel|pct}} | {{q1.mrtsp.m2_office.p_holm|p}} | {{q1.roadmap.m2_office.median_diff|f1}} m ({{q1.roadmap.m2_office.ci_low|f1}}, {{q1.roadmap.m2_office.ci_high|f1}}) | {{q1.roadmap.m2_office.median_rel|pct}} | {{q1.roadmap.m2_office.p_holm|p}} |
| M3 warehouse | {{q1.mrtsp.m3_warehouse.median_diff|f1}} m ({{q1.mrtsp.m3_warehouse.ci_low|f1}}, {{q1.mrtsp.m3_warehouse.ci_high|f1}}) | {{q1.mrtsp.m3_warehouse.median_rel|pct}} | {{q1.mrtsp.m3_warehouse.p_holm|p}} | {{q1.roadmap.m3_warehouse.median_diff|f1}} m ({{q1.roadmap.m3_warehouse.ci_low|f1}}, {{q1.roadmap.m3_warehouse.ci_high|f1}}) | {{q1.roadmap.m3_warehouse.median_rel|pct}} | {{q1.roadmap.m3_warehouse.p_holm|p}} |

Censored pairs (timeout or stuck, total distance used): MRTSP M1 {{q1.mrtsp.m1_house.n_censored|int}}, M2 {{q1.mrtsp.m2_office.n_censored|int}}, M3 {{q1.mrtsp.m3_warehouse.n_censored|int}}; roadmap M1 {{q1.roadmap.m1_house.n_censored|int}}, M2 {{q1.roadmap.m2_office.n_censored|int}}, M3 {{q1.roadmap.m3_warehouse.n_censored|int}}.

TODO: interpretation (H1 per map and method).

### 5.2 Q2: compute and energy on the Jetson (Block E)

![Figure 3: decision latency](../../analysis/out/fig_q2_latency.png)

| method | p95 latency, M1, 7W | p95 latency, M1, 15W | deadline misses, M1, 7W | energy above idle, M1, 7W |
|--------|----|----|----|----|
| nearest | {{q2.nearest.m1_house.7W.latency_p95_s|ms}} | {{q2.nearest.m1_house.15W.latency_p95_s|ms}} | {{q2.nearest.m1_house.7W.deadline_miss_rate|pct}} | {{q2.nearest.m1_house.7W.energy_above_idle_J_median|f0}} J |
| mrtsp | {{q2.mrtsp.m1_house.7W.latency_p95_s|ms}} | {{q2.mrtsp.m1_house.15W.latency_p95_s|ms}} | {{q2.mrtsp.m1_house.7W.deadline_miss_rate|pct}} | {{q2.mrtsp.m1_house.7W.energy_above_idle_J_median|f0}} J |
| roadmap | {{q2.roadmap.m1_house.7W.latency_p95_s|ms}} | {{q2.roadmap.m1_house.15W.latency_p95_s|ms}} | {{q2.roadmap.m1_house.7W.deadline_miss_rate|pct}} | {{q2.roadmap.m1_house.7W.energy_above_idle_J_median|f0}} J |

(Full table for every map: `analysis/out/tables/block_e_energy.csv`.)

### 5.3 H2: does decision time grow with the number of frontiers?

![Figure 4: latency vs. n_frontiers](../../analysis/out/fig_h2_scaling.png)

Log-log slope of latency on `n_frontiers` (95% cluster-bootstrap CI), low power mode: nearest {{h2.nearest.7W.slope|f2}} ({{h2.nearest.7W.ci_low|f2}}, {{h2.nearest.7W.ci_high|f2}}), MRTSP {{h2.mrtsp.7W.slope|f2}} ({{h2.mrtsp.7W.ci_low|f2}}, {{h2.mrtsp.7W.ci_high|f2}}), roadmap {{h2.roadmap.7W.slope|f2}} ({{h2.roadmap.7W.ci_low|f2}}, {{h2.roadmap.7W.ci_high|f2}}). `n_frontiers` counts clusters for nearest and MRTSP and frontier cells for roadmap, so slopes are compared within a method.

### 5.4 Q3: the trade-off

![Figure 5: mission energy vs. k_loco](../../analysis/out/fig_q3_break_even.png)

Break-even `k*` on M1 at 7W: MRTSP {{q3.break_even.m1_house.7W.mrtsp.k_star_J_per_m|f2}} J/m (CI {{q3.break_even.m1_house.7W.mrtsp.k_star_ci.0|f2}} to {{q3.break_even.m1_house.7W.mrtsp.k_star_ci.1|f2}}), roadmap {{q3.break_even.m1_house.7W.roadmap.k_star_J_per_m|f2}} J/m. Information-aware selection pays off when the robot's locomotion cost exceeds `k*`; a negative `k*` means it also used less board energy, so it wins at any `k_loco` (MRTSP dominates on M1 at 7W: {{q3.break_even.m1_house.7W.mrtsp.dominates}}). TODO: compare with the cited `k_loco` range for a TurtleBot-class base.

## 6. Threats to validity

1. **Simulated locomotion.** Distance comes from Gazebo; real wheel slip, battery state and motor efficiency are not modelled, and `k_loco` is modelled, not measured (next item).
2. **Modelled `k_loco`.** Mission energy uses a locomotion cost per metre from the literature (TODO: source), swept over a range rather than measured on our robot.
3. **Third-party MRTSP.** We evaluate this implementation of MRTSP (frontier_exploration_ros2, greedy solver), not the paper's code. Every difference from Liu et al. 2025 is listed in `docs/mrtsp_mapping.md`.
4. **Single board.** One Jetson Orin Nano unit, two power modes, one fan profile, no `jetson_clocks`; unit-to-unit variation is not measured.
5. **Gazebo version and world port.** ROS 2 Humble with Ignition Gazebo Fortress (not Jazzy/Harmonic as first proposed). The AWS worlds were written for Gazebo Classic and converted by us (`maps/tools/convert_aws_world.py`); the lidar is a GPU ray sensor that sees visual geometry, so ground truth uses the visual meshes at lidar height.
6. **Simulation speed and sensors.** Sensor setup (`docs/common_rules.md`) and the measured real-time factor of every run (manifests); nearest's planning timer runs on the wall clock, so at RTF < 1 it replans more often per simulated second.
7. **Start condition.** The TB4 sim spawns the robot docked; the dock is removed before the run (`docs/common_rules.md` rule 5).
8. **Deviations after `prereg-v1` (Part 2).** Part 2 changes two method implementations (patches), two method configurations, the Nav2 controller and tolerances, and the warehouse world (Section 4.1, `docs/deviations_part2.md` D1–D4). Each fix was chosen by diagnosing Part 1 failures, so Part 2 is not confirmatory in the pre-registered sense. Part 1 is reported unchanged next to it. Platform and fixes changed together, but the Part 1 configuration also got stuck on the new platform (Section 4.1), so the fixes, not the platform, explain the difference. Warehouse results are not comparable across the parts, because the world changed. In Part 2 Block Q, the three parallel slots ran the warehouse slightly below real time (per-run RTF in the manifests). nearest's planning timer runs on the wall clock (item 6), so it replanned slightly more often per simulated second there.

## 7. Conclusion

TODO.

## Appendix A. Architecture

Harness (`harness/run.py`): sim → SLAM + Nav2 → recorder → planner, one process group each; outcomes decided by the monitor (`docs/log_format.md` §0.5). Block E layout: Gazebo on the laptop, everything else on the Jetson. Run data: `logs/` archive (link and checksum in the README).

## Appendix B. Reproducing every number

```bash
python3 analysis/make_figures.py && python3 analysis/fill_report.py
```

Inputs: {{inputs.n_runs|int}} runs, logs digest `{{inputs.logs_digest}}`.
