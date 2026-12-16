# ExploreBench

**A Controlled Comparison of Frontier-Selection Strategies for Autonomous Exploration and Mapping, with Embedded Deployment on the NVIDIA Jetson Orin Nano**

CMPE 249 Intelligent Autonomous Systems, Fall 2026

**Repository:** https://github.com/SShahparnia/cmpe249_project

**Demo Video:** https://youtu.be/xNpGFbMdGI8 (Demo Video also in Results full folder)

**Full Results:** https://drive.google.com/drive/folders/1Lt4Aq3uxdBl7fRcPm6WB6OP8BQ-QuTXx?usp=drive_link (must have sjsu email to view)

---

## Team members

- **Shervan Shahparnia**: project lead. Initial code framework; Jetson setup and container; Part 1 debugging and fixes; all of Part 2 (native Ubuntu rerun, diagnosis of the stuck runs, fixes D1–D4, both blocks rerun, analysis and report).
- **Joey Manivong** (Part 1): simulation and evaluation code. Map worlds and ground truth (M1 house, M2 office, M3 warehouse), start poses, run orchestrator, power logger, batch runner, pilot and analysis pipeline, pre-registration draft, WSL2 simulation tests.
- **Aaron Sam** (Part 1): exploration planners. Literature notes, nearest and MRTSP configurations, the Bookstore baseline benchmark, the planning-cycle timing patches, the baseline provenance table and the ARiADNE adapter.

**Contributions.** Shervan Shahparnia was the primary developer for Part 2 and was responsible for debugging and fixing issues in Part 1. After Shervan set up the initial code Framework, Joey and Aaron completed it.

---

## Selected track

**System** (primary). Integration of autonomy components with ROS 2, Nav2, `slam_toolbox`, Gazebo, and a Jetson target, evaluated as a real-time pipeline.

**Deployment** (secondary). Decision latency and power characterization of each strategy on the Jetson Orin Nano at its 7 W and 15 W power modes.

---

## Abstract

Autonomous exploration, which means mapping an unknown environment with no human in the loop, underpins search-and-rescue robots, warehouse inventory systems, and inspection drones. The decision such a robot makes repeatedly is *where to go next*. Information-aware frontier selection promises shorter exploration paths than the nearest-frontier default, but it costs more computation, and on an embedded board computation costs energy.

We ask one systems question: **is the extra compute and energy of information-aware exploration worth its path and coverage gain on a Jetson Orin Nano?** We compare three published open-source planners behind one harness, `nearest` (m-explore-ros2), `mrtsp` (frontier_exploration_ros2) and `roadmap` (roadmap-explorer), on three structurally different maps with randomized start poses, in ROS 2 Humble and Ignition Gazebo Fortress with identical SLAM and Nav2 settings for every method. Block Q (sim PC) measures exploration quality (path length to 95% coverage, `d_95`, with a pre-registered switch to `d_60` if most runs are censored). Block E runs SLAM, Nav2 and the planner on the Jetson at 7 W and 15 W and measures decision latency and planner energy above idle. The main result is a quality vs. energy Pareto trade-off with an energy break-even against a TurtleBot-class locomotion cost. Hypotheses, metrics and tests are fixed in advance in [`docs/preregistration.md`](docs/preregistration.md).

Our contribution is not a new exploration algorithm. It is a rigorous, reproducible, embedded-aware comparison of existing ones, plus an open-source harness that makes future comparisons cheap.

The plan changed after the TA's feedback on the original proposal (fewer, better-designed runs; one systems question; published baselines). [`docs/PROJECT_PROPOSAL.md`](docs/PROJECT_PROPOSAL.md) Section 0 records what changed and why.

---

## Results at a glance

The study ran in two parts. Every number below is in `analysis/out*/numbers.json` and the reports.

| | Part 1: as pre-registered | Part 2: with fixes D1–D4 |
|---|---|---|
| Sim machine | desktop PC (below), Windows 11 + WSL2 (Ubuntu 22.04), CPU rendering | the same PC, native Ubuntu 22.04, GPU rendering |
| Embedded board | Jetson Orin Nano 8 GB, 7 W and 15 W | the same board |
| Runs | 261 (27 pilot, 135 Block Q, 90 Block E; 9 invalid, rerun) | 227 (135 Block Q, 90 Block E; 2 invalid, rerun) |
| Block Q outcomes | 29 complete, 98 stuck, 8 timeout | 77 complete, 44 stuck, 14 timeout |
| Q1: shorter exploration? | no method, on any map (primary metric `d_60`) | **MRTSP on the house: −41.8% `d_95`** (median 13.4 m vs 22.0 m, Holm p < 0.001); office and warehouse not shorter |
| Q2: compute on the Jetson | nearest and MRTSP ≤ 84 ms p95, no deadline misses; roadmap p95 2627 ms at 7 W on the house | nearest and MRTSP ≤ 92 ms p95, no misses; roadmap p95 5063 ms at 7 W on the house, 45.9% of deadlines missed |
| Q3: worth it? | not interpretable (energy follows when a run got stuck) | board energy ≈ mission length (r = 0.99); MRTSP on the house at 15 W uses less energy and drives less (k* = −40.7 J/m, H3 supported) |
| Results | [`analysis/out/`](analysis/out/) (logs digest `62f913b5d1d59375`) | [`analysis/out_part2/`](analysis/out_part2/) (logs digest `4c2084873d2e274c`) |

What changed between the parts, and why, is in [`docs/deviations_part2.md`](docs/deviations_part2.md):

- **D1 (planner patches):** a nearest-frontier reached-goal loop, and roadmap-explorer re-sending goals so that Nav2's recoveries never ran.
- **D2 (planner configuration):** MRTSP's self-cancelling goal preemption, and roadmap-explorer's 14 Hz tick.
- **D3 (Nav2):** Regulated Pure Pursuit instead of a stalling DWB; TB4 default tolerances.
- **D4 (warehouse):** `m3_warehouse_lf`, a world with lidar-visible obstacles.

The final report (Part 1 and Part 2) is submitted separately. Every number in it comes from these two `numbers.json` files and the run tables next to them.

---

## Assignment 1 deliverables

| Req. | Deliverable | Location |
|---|---|---|
| **A** | GitHub repo and README (title, team, abstract, track) | this file |
| **B** | Literature and SOTA survey: 10 papers, 2023 to 2026 | [`docs/LITERATURE_SURVEY.md`](docs/LITERATURE_SURVEY.md) |
| **C** | Project proposal document (submitted on Canvas) | [`docs/PROJECT_PROPOSAL.md`](docs/PROJECT_PROPOSAL.md) · `CMPE249_Assignment1_Proposal.docx` |
| **D** | AI novelty and feasibility audit | [`docs/AI_NOVELTY_AUDIT.md`](docs/AI_NOVELTY_AUDIT.md) |

---

## Study design

| | |
|---|---|
| Methods | `nearest` (m-explore-ros2, `gain_scale` 0), `mrtsp` (frontier_exploration_ros2, greedy MRTSP ordering), `roadmap` (roadmap-explorer). ARiADNE was reproduced against its paper but ends exploration early in our stack, so the pre-set fallback `roadmap` replaces it ([`docs/ariadne_log.md`](docs/ariadne_log.md), [`docs/baseline_provenance.md`](docs/baseline_provenance.md)). |
| Maps | `m1_house` (AWS small house), `m2_office` (our generator), `m3_warehouse` (AWS small warehouse, Part 1) / `m3_warehouse_lf` (the same world with lidar-visible obstacles, Part 2; `maps/tools/make_lidar_fix_world.py`) ([`maps/`](maps/)) |
| Start poses | `configs/start_poses/<map>.yaml` (seed 249, frozen) |
| Block P (pilot) | 27 runs on the sim PC; sets the sample size and the open parameters ([`docs/pilot_report.md`](docs/pilot_report.md)) |
| Block Q (quality) | sim PC, 3 methods × 3 maps × 15 poses = 135 runs |
| Block E (energy) | Jetson (Gazebo on the sim machine), 3 methods × 3 maps × 5 poses × {7W, 15W} = 90 runs, plus idle-stack baselines |
| Shared rules | one SLAM / Nav2 configuration for every method, common replanning period and minimum frontier size ([`docs/common_rules.md`](docs/common_rules.md), [`configs/common.yaml`](configs/common.yaml)) |
| Outcomes | `complete`, `timeout`, `stuck` (data; the last two censored), `invalid` (infrastructure failure, rerun) ([`docs/preregistration.md`](docs/preregistration.md) Section 4) |

---

## Platform

| Machine | Stack | Setup |
|---|---|---|
| Sim machine: Ubuntu 22.04 (Part 2) | ROS 2 Humble, Ignition Gazebo Fortress, TurtleBot 4 sim, `slam_toolbox`, Nav2, CycloneDDS | [`docs/sim_setup.md`](docs/sim_setup.md) |
| Sim machine: Windows 11 (Part 1) | the same stack in WSL2 Ubuntu 22.04 (mirrored networking) | [`docs/jetson_setup.md`](docs/jetson_setup.md) Section 4 |
| Jetson Orin Nano 8 GB | JetPack 7 (L4T R39.2, Ubuntu 24.04); ROS 2 Humble in a container with host networking (`docker/jetson/`, `scripts/jetson/ros.sh`); power from the INA3221 rails in sysfs | [`docs/jetson_setup.md`](docs/jetson_setup.md), [`docs/power_modes.md`](docs/power_modes.md) |

Hardware used for every reported result: one desktop sim PC (AMD Ryzen 9 5900X, 64 GB DDR4, NVIDIA RTX 3060 12 GB), dual-booted Windows 11 for Part 1 and Ubuntu 22.04 for Part 2, and one NVIDIA Jetson Orin Nano 8 GB developer kit.

Humble (not Jazzy) so that the sim machines and the Jetson run the same ROS distribution and package versions. The board offers only the 7W and 15W modes (no Super configuration).

---

## Reproducing the results

### 1. Clone (every machine)

```bash
git clone --recursive https://github.com/SShahparnia/cmpe249_project.git
cd cmpe249_project
scripts/apply_patches.sh        # our patches on top of the pinned submodules in methods/
```

### 2. Install and build

Sim machine (Ubuntu 22.04 or WSL2):

```bash
bash scripts/sim/setup_sim_pc.sh       # ROS 2 Humble desktop, TB4 sim, slam_toolbox, Nav2, CycloneDDS
colcon build --base-paths harness methods \
  --packages-up-to explore_lite frontier_exploration_ros2 roadmap_explorer \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The setup script adds `source <repo>/scripts/ros_env.sh` to `~/.bashrc` (`ROS_DOMAIN_ID=49`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`; sources `install/setup.bash` once built).

Jetson (JetPack 7, Ubuntu 24.04, which has no ROS 2 Humble packages): build and use the Humble container ([`docs/jetson_setup.md`](docs/jetson_setup.md) Section 2):

```bash
bash scripts/jetson/ros.sh build        # ~10-15 min
bash scripts/jetson/ros.sh up
bash scripts/jetson/ros.sh exec "colcon build --base-paths harness methods --packages-up-to explore_lite frontier_exploration_ros2 roadmap_explorer --cmake-args -DCMAKE_BUILD_TYPE=Release"
bash scripts/jetson/ros.sh shell        # ROS env sourced; run the commands below in here
```

On the Jetson, colcon C++ builds need `MAKEFLAGS=-j2` and `--parallel-workers 1` (no swap; the board hangs otherwise).

### 3. Sim machine <-> Jetson link (Block E only)

Direct link (USB-C, or Ethernet with static IPs), unicast DDS peers (`EB_IFACE`, `EB_PEERS` in `scripts/ros_env.sh`), passwordless ssh from the Jetson to the sim machine, and chrony. Check with `bash scripts/jetson/link_test.sh`. Details and the WSL firewall rule: [`docs/jetson_setup.md`](docs/jetson_setup.md) Section 4.

### 4. Check one run

```bash
python3 harness/run.py --block Q --method mrtsp --map m1_house --pose 0 --power-mode laptop --dry-run   # commands only
python3 harness/run.py --block Q --method mrtsp --map m1_house --pose 0 --power-mode laptop
```

Each run writes `logs/<run_id>/` (manifest, poses, maps, planning cycles, Nav2 results, power, `summary.json`), format in [`docs/log_format.md`](docs/log_format.md). Exit code 0 = data outcome, 2 = invalid.

### 5. Run the blocks

```bash
# Block Q, on the sim machines (one --machine name per machine)
python3 scripts/make_schedule.py --block Q --poses 15 --seed 7 --machines pc-a,pc-b
python3 scripts/run_batch.py configs/schedules/Q.csv --machine pc-a

# Block Q as parallel slots on one PC (how Part 2 ran it). Slot k gets ROS_DOMAIN_ID 49+k and its own
# Gazebo partition; slots 1-3 keep domain 49 free for the Jetson. Start them ~20 s apart.
python3 scripts/make_schedule.py --block Q --poses 15 --seed 7 --machines ubuntu-0,ubuntu-1,ubuntu-2
for k in 1 2 3; do
  python3 scripts/run_batch.py configs/schedules/Q.csv --machine ubuntu-$((k-1)) --slot $k > logs/slot$k.out 2>&1 &
  sleep 20
done

# Block E, on the Jetson, one session per power mode (full checklist: docs/block_e_procedure.md)
python3 scripts/make_schedule.py --block E --poses 5 --power-modes 7W,15W
bash scripts/idle_baseline.sh 15W --sim-ssh <sim-host>
python3 scripts/run_batch.py configs/schedules/E_15W.csv --machine jetson -- --jetson --sim-ssh <sim-host>
bash scripts/idle_baseline.sh 15W --sim-ssh <sim-host>
python3 scripts/status.py
```

`run_batch.py` skips cells that already have a data outcome and reruns `invalid` ones (at most 2 extra attempts). Every invalid run and rerun is logged in [`docs/run_log.md`](docs/run_log.md). Set the power mode on the Jetson host with `sudo nvpmodel -m <id>` before a session (IDs in [`docs/power_modes.md`](docs/power_modes.md)); `harness/run.py` refuses to run if the mode does not match. Never run `jetson_clocks`.

### 6. Analysis

```bash
pip install -r analysis/requirements.txt
python3 analysis/make_figures.py --logs logs --out analysis/out    # every figure + analysis/out/numbers.json
python3 analysis/fill_report.py --template <report.md with {{path}} placeholders> --out <filled.md> \
    [--extra part2=analysis/out_part2/numbers.json]                # optional: fill a report from numbers.json
python -m pytest analysis/tests harness/tests scripts/tests
```

`make_figures.py` is deterministic (fixed bootstrap seeds, sorted inputs): deleting `analysis/out/` and running it again gives the same numbers on any machine. Every number in the final report comes from `numbers.json`. `scripts/render_replay.py` renders the demo video: a side-by-side replay of recorded runs (map snapshots, path, coverage, Jetson power), straight from the run folders.

---

### 7. Training, evaluation and inference

- **Training: none.** All three study planners are classical (frontier clustering, TSP-style ordering, roadmap search) and have no learned weights. ARiADNE, the one learned planner, was only reproduced with its authors' released checkpoint ([`docs/ariadne_log.md`](docs/ariadne_log.md)). It is not a study method, so nothing is trained here.
- **Inference: one planner, one run.** `harness/run.py --block <P|Q|E> --method <nearest|mrtsp|roadmap> --map <map> --pose <i> --power-mode <laptop|7W|15W>` (`laptop` is the label for runs with no Jetson, kept for log compatibility) launches Gazebo, SLAM, Nav2, the planner, the recorder and (with `--jetson`) the power logger. It stops at an outcome and writes `logs/<run_id>/`. `python3 analysis/coverage.py logs/<run_id>` recomputes coverage offline, and `python3 analysis/diagnose_stuck.py <logs dir>` explains how runs ended.
- **Evaluation: the blocks.** `scripts/make_schedule.py` builds the schedules (Part 2: [`configs/schedules/`](configs/schedules/), `Q.csv`, `E_7W.csv`, `E_15W.csv`). `scripts/run_batch.py` runs them (section 5). `analysis/make_figures.py` turns the run folders into `numbers.json`, figures and tables (section 6).

### 8. How code and logs map to the reported results

| Reported in the report | Produced by | Data |
|---|---|---|
| Outcomes per method and map | `harness/run.py` (monitor decides the outcome) → `analysis/load.py` | `numbers.json` → `inputs.outcomes`, `outcome_counts`; `tables/block_q_runs.csv` |
| Q1 / H1: `d_95` (or `d_60`), paired bootstrap, Wilcoxon, Holm | `analysis/coverage.py`, `analysis/q1_quality.py`, `analysis/stats.py` | `numbers.json` → `q1`, `distance_metric`; `fig_q1_coverage.png` |
| Q2: decision latency, deadline misses, energy above idle | `harness/recorder.py` (cycles), power logger, `analysis/energy.py`, `analysis/q2_compute.py` | `numbers.json` → `q2`; `tables/block_e_energy.csv`; `fig_q2_latency.png` |
| H2: latency vs. number of frontiers | `analysis/h2_scaling.py` | `numbers.json` → `h2`; `fig_h2_scaling.png` |
| Q3 / H3: Pareto and break-even `k*` | `analysis/q3_tradeoff.py` | `numbers.json` → `q3`; `fig_q3_pareto.png`, `fig_q3_break_even.png` |
| Every number in the final report | `analysis/fill_report.py` (`{{path}}` placeholders) | `analysis/out/numbers.json`, `analysis/out_part2/numbers.json` |

Part 1 = `analysis/out/` (from `logs/` on the WSL machine and the Jetson). Part 2 = `analysis/out_part2/`, built from a folder that joins `logs/Q_*` (sim PC) with the Jetson's `logs/E_*` and `logs/idle_*`:

```bash
python3 analysis/make_figures.py --logs <part2 logs> --out analysis/out_part2
python3 analysis/fill_report.py --extra part2=analysis/out_part2/numbers.json
```

The raw run folders are git-ignored. They are published as three archives (674 MB in total, SHA-256 checksums included) at **[Google Drive: ExploreBench raw logs](https://drive.google.com/drive/folders/1Lt4Aq3uxdBl7fRcPm6WB6OP8BQ-QuTXx?usp=sharing)**:

| Archive | Contents | Rebuilds |
|---|---|---|
| `explorebench_part1_logs.tar.gz` (478 MB) | Part 1: the WSL2 sim PC's `logs/` (pilot, Block Q, sim side of Block E) and the Jetson's `logs/` (Block E with power data, idle baselines) | `analysis/out/numbers.json` (digest `62f913b5d1d59375`) |
| `explorebench_part2_logs.tar.gz` (151 MB) | Part 2: Block Q from the Ubuntu sim PC; Block E 7W/15W and idle baselines from the Jetson | `analysis/out_part2/numbers.json` (digest `4c2084873d2e274c`) |
| `explorebench_part2_diagnostics.tar.gz` (45 MB) | `logs_diag/`, `logs_fix/`, `logs_verify/`: the runs behind `docs/deviations_part2.md` (not study data) | `docs/deviations_part2.md` |

`README_logs.md` in the same folder shows how to rebuild each `numbers.json` from the extracted folders. Rebuilding Part 1 from its archive was checked on 2026-12-15: it gives the same logs digest and the same Q1 and Q2 results as the committed file. `inputs.logs_digest` in each `numbers.json` identifies the exact set of runs and outcomes it was computed from, and the committed `tables/*.csv` hold one row per run.

---

## Repository layout

```
methods/      planner submodules pinned to one commit each; our changes go in methods/patches/
harness/      run orchestrator (run.py), recorder, power logger, launch files, ROS 2 packages
maps/         world files + ground-truth grids (m1_house, m2_office, m3_warehouse, m3_warehouse_lf)
configs/      common params, Nav2 / SLAM params, per-method params, start poses, schedules
analysis/     coverage, energy, statistics, figures, report filler; out/ = Part 1 results, out_part2/ = Part 2 results
scripts/      setup helpers, schedules, batch runner, Jetson and Mac helpers
docker/       Jetson container (Humble on JetPack 7)
docs/         setup notes, pre-registration, rules, log format, run log, provenance, Part 2 deviations
logs/         run outputs (git-ignored)
```

Key documents: [`docs/preregistration.md`](docs/preregistration.md) (hypotheses, metrics, tests), [`docs/common_rules.md`](docs/common_rules.md), [`docs/log_format.md`](docs/log_format.md), [`docs/block_e_procedure.md`](docs/block_e_procedure.md), [`docs/power_modes.md`](docs/power_modes.md), [`docs/baseline_provenance.md`](docs/baseline_provenance.md), [`docs/benchmark_runs.md`](docs/benchmark_runs.md), [`docs/run_log.md`](docs/run_log.md), [`docs/pilot_report.md`](docs/pilot_report.md).

Pinned planners:

| Submodule | Repo | Branch | Commit |
|-----------|------|--------|--------|
| `methods/m-explore-ros2` | robo-friends/m-explore-ros2 | main | `326cf8a` |
| `methods/frontier_exploration_ros2` | mertgulerx/frontier_exploration_ros2 | main | `11864e4` |
| `methods/roadmap-explorer` | suchetanrs/roadmap-explorer | main (Humble tested) | `203ff26` |

ARiADNE (marmotlab/ARiADNE `ea8bc6a`, ARiADNE-ROS-Planner `c41b4c9`) was reproduced and then dropped for roadmap-explorer ([`docs/ariadne_log.md`](docs/ariadne_log.md)); its submodules and adapter were removed from the repo after the study.

Pinned worlds (Module 10; models used unchanged, world files converted to Fortress in `maps/<map>/<map>.sdf`):

| Submodule | Repo | Branch | Commit |
|-----------|------|--------|--------|
| `maps/m1_house/aws_world` | aws-robotics/aws-robomaker-small-house-world | ros2 | `ff9631c` |
| `maps/m3_warehouse/aws_world` | aws-robotics/aws-robomaker-small-warehouse-world | ros2 (1.0.5) | `ee0af73` |
