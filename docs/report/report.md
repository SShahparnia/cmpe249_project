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
- Blocks (Part 1; Part 2 counts are in Section 5.5): Q (quality, laptops): 135 runs; E (energy, Jetson): 90 runs; invalid runs rerun: 9.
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

Sections 5.1 to 5.4 are Part 1 (WSL, as pre-registered, `m3_warehouse`, figures in `analysis/out/`). Section 5.5 is Part 2 (native Ubuntu with fixes D1–D4, `m3_warehouse_lf`, figures in `analysis/out_part2/`).

### 5.1 Q1: exploration quality (Block Q)

![Figure 2: coverage vs. distance](../../analysis/out/fig_q1_coverage.png)

| map | MRTSP vs nearest: median Δd_95 (95% CI) | rel. | Holm p | roadmap vs nearest: median Δd_95 (95% CI) | rel. | Holm p |
|-----|----|----|----|----|----|----|
| M1 house | -0.1 m (-2.9, 1.8) | -0.7% | 1 | 4.8 m (-1.9, 7.2) | 44.2% | 0.416 |
| M2 office | -0.2 m (-9.1, 9.2) | -6.5% | 1 | -11.4 m (-16.4, -6.0) | -73.3% | 0.0767 |
| M3 warehouse | -6.1 m (-15.2, 17.3) | -19.0% | 1 | 1.3 m (-30.0, 29.8) | 2.5% | 0.762 |

Censored pairs (timeout or stuck, total distance used): MRTSP M1 9, M2 15, M3 15; roadmap M1 15, M2 15, M3 14.

TODO: interpretation (H1 per map and method).

### 5.2 Q2: compute and energy on the Jetson (Block E)

![Figure 3: decision latency](../../analysis/out/fig_q2_latency.png)

| method | p95 latency, M1, 7W | p95 latency, M1, 15W | deadline misses, M1, 7W | energy above idle, M1, 7W |
|--------|----|----|----|----|
| nearest | 28.7 ms | 13.1 ms | 0.0% | 15 J |
| mrtsp | 84.3 ms | 37.7 ms | 0.0% | 4 J |
| roadmap | 2627.2 ms | 1104.1 ms | 22.3% | 38 J |

(Full table for every map: `analysis/out/tables/block_e_energy.csv`.)

### 5.3 H2: does decision time grow with the number of frontiers?

![Figure 4: latency vs. n_frontiers](../../analysis/out/fig_h2_scaling.png)

Log-log slope of latency on `n_frontiers` (95% cluster-bootstrap CI), low power mode: nearest 0.47 (0.22, 0.85), MRTSP 0.25 (-0.03, 0.41), roadmap 0.34 (-0.13, 0.77). `n_frontiers` counts clusters for nearest and MRTSP and frontier cells for roadmap, so slopes are compared within a method.

### 5.4 Q3: the trade-off

![Figure 5: mission energy vs. k_loco](../../analysis/out/fig_q3_break_even.png)

Break-even `k*` on M1 at 7W: MRTSP -8551.71 J/m (CI -22909.00 to n/a), roadmap 64.01 J/m. Information-aware selection pays off when the robot's locomotion cost exceeds `k*`; a negative `k*` means it also used less board energy, so it wins at any `k_loco` (MRTSP dominates on M1 at 7W: yes). TODO: compare with the cited `k_loco` range for a TurtleBot-class base.

### 5.5 Part 2 results (native Ubuntu, fixes D1–D4, `m3_warehouse_lf`)

<!-- Every number in this section is a placeholder filled from analysis/out_part2/numbers.json, passed to
fill_report.py as `--extra part2=analysis/out_part2/numbers.json`. Part 2 logs: Block Q from logs/ (PC),
Block E and idle baselines from the Jetson (logs_jetson/). -->

Part 2 reran Blocks Q and E with the fixes of Section 4.1. Inputs: 227 runs (Block Q 135, Block E 90, invalid and rerun 2), 5 idle baselines, logs digest `4c2084873d2e274c`. Only 43.0% of Block Q runs are censored for `d_95` (Part 1: 78.5%), so the pre-registered switch rule keeps `d_95` as the primary distance in Part 2 (Part 1 had to fall back to `d_60`). The warehouse world changed (`m3_warehouse_lf`), so warehouse rows are not comparable with Part 1.

**Outcomes per cell** (complete / stuck / timeout):

| map | method | Block Q (15 poses) | Block E 7W (5 poses) | Block E 15W (5 poses) |
|-----|--------|----|----|----|
| M1 house | nearest | 15 / 0 / 0 | 2 / 3 / 0 | 5 / 0 / 0 |
| M1 house | mrtsp | 15 / 0 / 0 | 5 / 0 / 0 | 5 / 0 / 0 |
| M1 house | roadmap | 13 / 2 / 0 | 3 / 2 / 0 | 5 / 0 / 0 |
| M2 office | nearest | 10 / 5 / 0 | 2 / 3 / 0 | 5 / 0 / 0 |
| M2 office | mrtsp | 15 / 0 / 0 | 4 / 1 / 0 | 4 / 1 / 0 |
| M2 office | roadmap | 5 / 10 / 0 | 0 / 5 / 0 | 2 / 3 / 0 |
| M3 warehouse (lf) | nearest | 2 / 6 / 7 | 0 / 3 / 2 | 1 / 1 / 3 |
| M3 warehouse (lf) | mrtsp | 1 / 7 / 7 | 1 / 0 / 4 | 1 / 2 / 2 |
| M3 warehouse (lf) | roadmap | 1 / 14 / 0 | 1 / 4 / 0 | 1 / 4 / 0 |

**Q1, exploration quality (Block Q).**

![Figure 6: Part 2 coverage vs. distance](../../analysis/out_part2/fig_q1_coverage.png)

| map | MRTSP vs nearest: median Δd_95 (95% CI) | rel. | Holm p | censored | roadmap vs nearest: median Δd_95 (95% CI) | rel. | Holm p | censored |
|-----|----|----|----|----|----|----|----|----|
| M1 house | -9.3 m (-16.9, -5.1) | -41.8% | < 0.001 | 0 / 15 | -0.6 m (-13.2, 2.3) | -2.6% | 0.375 | 2 / 15 |
| M2 office | 2.1 m (-17.7, 10.9) | 3.1% | 0.489 | 5 / 15 | -37.2 m (-52.9, -14.8) | -51.8% | 0.0201 | 12 / 15 |
| M3 warehouse (lf) | -7.5 m (-44.7, 1.6) | -9.2% | 0.0707 | 14 / 15 | 2.9 m (-17.4, 19.9) | 3.0% | 0.639 | 14 / 15 |

Censored pairs use the total distance driven, so a method that gets stuck early looks short. Read the table with the outcome counts above:

- MRTSP on M1 is the clearest result of the study. It completed every run, as did nearest, with a median relative change in `d_95` of -41.8% (Holm p < 0.001, no censored pairs), so H1 holds for MRTSP on M1 (supported: yes).
- MRTSP on M2 completed every run but is not shorter than nearest (Holm p 0.489). The 5 censored pairs come from nearest's stuck runs.
- roadmap on M2 is formally significant (Holm p 0.0201), but 12 of 15 pairs are censored, mostly roadmap getting stuck. The shorter distance is the result of stopping early, not of better exploration, so we do not count it as support for H1.
- roadmap on M1 does not differ from nearest (Holm p 0.375).
- On `m3_warehouse_lf` almost every pair is censored for both methods (MRTSP 14, roadmap 14 of 15). Only 1 or 2 of 15 runs per method reach 95% within the time limit, so Q1 cannot be answered there.

**Q2, compute on the Jetson (Block E).** Decision latency and the share of cycles that missed the 1 s replanning period:

| map | method | p95 latency 7W | p95 latency 15W | deadline misses 7W | deadline misses 15W |
|-----|--------|----|----|----|----|
| M1 house | nearest | 39.0 ms | 15.0 ms | 0.0% | 0.0% |
| M1 house | mrtsp | 80.5 ms | 54.7 ms | 0.0% | 0.0% |
| M1 house | roadmap | 5063.4 ms | 1243.3 ms | 45.9% | 8.3% |
| M2 office | nearest | 22.8 ms | 9.2 ms | 0.0% | 0.0% |
| M2 office | mrtsp | 54.3 ms | 27.9 ms | 0.0% | 0.0% |
| M2 office | roadmap | 882.1 ms | 341.8 ms | 2.9% | 0.0% |
| M3 warehouse (lf) | nearest | 57.1 ms | 24.2 ms | 0.0% | 0.0% |
| M3 warehouse (lf) | mrtsp | 92.4 ms | 57.4 ms | 0.0% | 0.0% |
| M3 warehouse (lf) | roadmap | 4166.0 ms | 2110.5 ms | 38.8% | 22.0% |

![Figure 7: Part 2 decision latency](../../analysis/out_part2/fig_q2_latency.png)

nearest and MRTSP stay far below the 1 s period at both power modes and never miss a deadline. roadmap is the expensive method:

- At 7W, its p95 latency is 5063.4 ms on M1 and 4166.0 ms on the warehouse.
- It misses 45.9% of its deadlines on M1 at 7W.
- 15W helps but does not remove the misses (8.3% on M1, 22.0% on the warehouse).

Energy per run (full table: `analysis/out_part2/tables/block_e_energy.csv`) scales with how long the run lasted. Stuck runs end early, so energy is compared only through the paired Q3 analysis below and with that caveat.

**H2, latency vs. number of frontiers** (log-log slope, 95% cluster-bootstrap CI):

| method | 7W | 15W |
|--------|----|----|
| nearest | 0.54 (0.34, 0.71) | 0.71 (0.58, 0.82) |
| mrtsp | 0.19 (0.03, 0.37) | -0.02 (-0.15, 0.28) |
| roadmap | 0.21 (-0.09, 0.53) | 0.57 (0.18, 0.90) |

![Figure 8: Part 2 latency vs. n_frontiers](../../analysis/out_part2/fig_h2_scaling.png)

**Q3, the trade-off** (distance `d_95_or_total`, break-even `k*` in J/m, paired by pose, 5 pairs per cell; H3 needs the upper CI bound below `k_loco` = 39.3 J/m):

| map | mode | MRTSP `k*` (CI) | MRTSP H3 | roadmap `k*` (CI) | roadmap H3 |
|-----|------|----|----|----|----|
| M1 house | 7W | -191.0 (-233.3, n/a) | no | -74.7 (-1864.4, n/a) | no |
| M1 house | 15W | -40.7 (-55.5, -35.8) | yes | -31.0 (-52.2, n/a) | no |
| M2 office | 7W | -131.5 (-195.7, n/a) | no | -45.7 (-207.9, -6.8) | yes |
| M2 office | 15W | -69.9 (-69.9, n/a) | no | -29.0 (-33.3, n/a) | no |
| M3 warehouse (lf) | 7W | 0.8 (-331.0, n/a) | no | -191.3 (-547.0, -145.3) | yes |
| M3 warehouse (lf) | 15W | -120.0 (-736.5, n/a) | no | -344.1 (-551.3, n/a) | no |

![Figure 9: Part 2 d_95 vs. energy above idle](../../analysis/out_part2/fig_q3_pareto.png)

`k*` is negative in almost every cell. The information-aware method then used less board energy over the mission and drove less, because board energy is dominated by mission length. Two cautions apply:

- With 5 pairs, most upper CI bounds cannot be computed (n/a), so H3 is supported in only a few cells.
- A method that gets stuck early also uses less energy. The supported roadmap cells (M2 at 7W, warehouse at 7W) are cells where roadmap was stuck in most runs, so they are not evidence for H3.

The one H3 result backed by complete runs is MRTSP on M1 at 15W: `k*` = -40.7 J/m, CI (-55.5, -35.8), all 10 runs complete.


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
python3 analysis/make_figures.py                                                # Part 1 -> analysis/out
python3 analysis/make_figures.py --logs <part2 logs> --out analysis/out_part2   # Part 2: Block Q from logs/, Block E + idle from the Jetson
python3 analysis/fill_report.py --extra part2=analysis/out_part2/numbers.json
```

Inputs: 261 runs, logs digest `62f913b5d1d59375`.
