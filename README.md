# ExploreBench

**A Controlled Comparison of Frontier-Selection Strategies for Autonomous Exploration and Mapping, with Embedded Deployment on the NVIDIA Jetson Orin Nano**

CMPE 249 Intelligent Autonomous Systems, Fall 2026

**Repository:** https://github.com/SShahparnia/cmpe249_project

---

## Team members

- **Shervan Shahparnia**: simulation and infrastructure; evaluation and Jetson deployment
- **Joey Manivong**: simulation and infrastructure; exploration algorithms
- **Aaron Sam**: exploration algorithms; evaluation and Jetson deployment

Each subsystem has two owners and each member owns two subsystems, so no component has a single point of failure.

---

## Selected track

**System** (primary). Integration of autonomy components with ROS 2, Nav2, `slam_toolbox`, Gazebo, and a Jetson target, evaluated as a real-time pipeline.

**Deployment** (secondary). Decision latency and power characterization of each strategy on the Jetson Orin Nano at its 7 W and 15 W power modes.

---

## Abstract

Autonomous exploration, which means mapping an unknown environment with no human in the loop, underpins search-and-rescue robots, warehouse inventory systems, and inspection drones. The decision such a robot makes repeatedly is *where to go next*. Information-aware frontier selection promises shorter exploration paths than the nearest-frontier default, but it costs more computation, and on an embedded board computation costs energy.

We ask one systems question: **is the extra compute and energy of information-aware exploration worth its path and coverage gain on a Jetson Orin Nano?** We compare three published open-source planners behind one harness, `nearest` (m-explore-ros2), `mrtsp` (frontier_exploration_ros2) and `roadmap` (roadmap-explorer), on three structurally different maps with randomized start poses, in ROS 2 Humble and Ignition Gazebo Fortress with identical SLAM and Nav2 settings for every method. Block Q (laptops) measures exploration quality (path length to 95% coverage, `d_95`, with a pre-registered switch to `d_60` if most runs are censored). Block E runs SLAM, Nav2 and the planner on the Jetson at 7 W and 15 W and measures decision latency and planner energy above idle. The main result is a quality vs. energy Pareto trade-off with an energy break-even against a TurtleBot-class locomotion cost. Hypotheses, metrics and tests are fixed in advance in [`docs/preregistration.md`](docs/preregistration.md).

Our contribution is not a new exploration algorithm. It is a rigorous, reproducible, embedded-aware comparison of existing ones, plus an open-source harness that makes future comparisons cheap.

The plan changed after the TA's feedback on the original proposal (fewer, better-designed runs; one systems question; published baselines). [`docs/PROJECT_PROPOSAL.md`](docs/PROJECT_PROPOSAL.md) Section 0 records what changed and why.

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
| Maps | `m1_house` (AWS small house), `m2_office` (our generator), `m3_warehouse` (AWS small warehouse) ([`maps/`](maps/)) |
| Start poses | `configs/start_poses/<map>.yaml` (seed 249, frozen) |
| Block P (pilot) | 27 runs on laptops; sets the sample size and the open parameters ([`docs/pilot_report.md`](docs/pilot_report.md)) |
| Block Q (quality) | laptops, 3 methods × 3 maps × 15 poses = 135 runs |
| Block E (energy) | Jetson (Gazebo on the sim machine), 3 methods × 3 maps × 5 poses × {7W, 15W} = 90 runs, plus idle-stack baselines |
| Shared rules | one SLAM / Nav2 configuration for every method, common replanning period and minimum frontier size ([`docs/common_rules.md`](docs/common_rules.md), [`configs/common.yaml`](configs/common.yaml)) |
| Outcomes | `complete`, `timeout`, `stuck` (data; the last two censored), `invalid` (infrastructure failure, rerun) ([`docs/preregistration.md`](docs/preregistration.md) Section 4) |

---

## Platform

| Machine | Stack | Setup |
|---|---|---|
| Sim machine: Ubuntu 22.04 laptop | ROS 2 Humble, Ignition Gazebo Fortress, TurtleBot 4 sim, `slam_toolbox`, Nav2, CycloneDDS | [`docs/sim_setup.md`](docs/sim_setup.md) |
| Sim machine: Mac | the same stack in a container (OrbStack or Docker Desktop), `scripts/mac/sim.sh` | [`docs/mac_setup.md`](docs/mac_setup.md) |
| Sim machine: Windows | the same stack in WSL2 Ubuntu 22.04 (mirrored networking) | [`docs/jetson_setup.md`](docs/jetson_setup.md) Section 4 |
| Jetson Orin Nano 8 GB | JetPack 7 (L4T R39.2, Ubuntu 24.04); ROS 2 Humble in a container with host networking (`docker/jetson/`, `scripts/jetson/ros.sh`); power from the INA3221 rails in sysfs | [`docs/jetson_setup.md`](docs/jetson_setup.md), [`docs/power_modes.md`](docs/power_modes.md) |

Humble (not Jazzy) so that the sim machines and the Jetson run the same ROS distribution and package versions. The board offers only the 7W and 15W modes (no Super configuration).

---

## Reproducing the results

### 1. Clone (every machine)

```bash
git clone --recursive https://github.com/SShahparnia/cmpe249_project.git
cd cmpe249_project
scripts/setup_git_hooks.sh      # once per clone: enables .githooks/
scripts/apply_patches.sh        # our patches on top of the pinned submodules in methods/
```

### 2. Install and build

Sim machine (Ubuntu 22.04 laptop or WSL2):

```bash
bash scripts/laptop/setup_laptop.sh     # ROS 2 Humble desktop, TB4 sim, slam_toolbox, Nav2, CycloneDDS
colcon build --base-paths harness methods \
  --packages-up-to explore_lite frontier_exploration_ros2 roadmap_explorer \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The setup script adds `source <repo>/scripts/ros_env.sh` to `~/.bashrc` (`ROS_DOMAIN_ID=49`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`; sources `install/setup.bash` once built). On a Mac use `scripts/mac/sim.sh build` / `up` / `shell` instead ([`docs/mac_setup.md`](docs/mac_setup.md)).

Jetson (JetPack 7): `scripts/jetson/setup_jetson.sh` targets JetPack 6 and stops on JetPack 7. Build and use the Humble container instead ([`docs/jetson_setup.md`](docs/jetson_setup.md) Section 2):

```bash
bash scripts/jetson/ros.sh build        # ~10-15 min
bash scripts/jetson/ros.sh up
bash scripts/jetson/ros.sh exec "colcon build --base-paths harness methods --packages-up-to explore_lite frontier_exploration_ros2 roadmap_explorer --cmake-args -DCMAKE_BUILD_TYPE=Release"
bash scripts/jetson/ros.sh shell        # ROS env sourced; run the commands below in here
```

On the Jetson, colcon C++ builds need `MAKEFLAGS=-j2` and `--parallel-workers 1` (no swap; the board hangs otherwise).

### 3. Sim machine <-> Jetson link (Block E only)

Direct link (Ethernet via `scripts/set_static_ip.sh`, or the USB-C link), unicast DDS peers (`EB_IFACE`, `EB_PEERS` in `scripts/ros_env.sh`), passwordless ssh from the Jetson to the sim machine, and chrony. Check with `bash scripts/jetson/link_test.sh`. Details and the WSL firewall rule: [`docs/jetson_setup.md`](docs/jetson_setup.md) Section 4.

### 4. Check one run

```bash
python3 harness/run.py --block Q --method mrtsp --map m1_house --pose 0 --power-mode laptop --dry-run   # commands only
python3 harness/run.py --block Q --method mrtsp --map m1_house --pose 0 --power-mode laptop
```

Each run writes `logs/<run_id>/` (manifest, poses, maps, planning cycles, Nav2 results, power, `summary.json`), format in [`docs/log_format.md`](docs/log_format.md). Exit code 0 = data outcome, 2 = invalid.

### 5. Run the blocks

```bash
# Block Q, on the sim machines (one --machine name per laptop)
python3 scripts/make_schedule.py --block Q --poses 15 --seed 7 --machines laptop-a,laptop-b
python3 scripts/run_batch.py configs/schedules/Q.csv --machine laptop-a

# Block E, on the Jetson, one session per power mode (full checklist: docs/block_e_procedure.md)
python3 scripts/make_schedule.py --block E --poses 5 --power-modes 7W,15W
bash scripts/idle_baseline.sh 15W --sim-ssh <sim-host>
python3 scripts/run_batch.py configs/schedules/E_15W.csv --machine jetson -- --jetson --sim-ssh <sim-host>
bash scripts/idle_baseline.sh 15W --sim-ssh <sim-host>
python3 scripts/status.py
```

`run_batch.py` skips cells that already have a data outcome and reruns `invalid` ones (at most 2 extra attempts). Every invalid run and rerun is logged in [`docs/run_log.md`](docs/run_log.md). Set the power mode on the Jetson host with `sudo nvpmodel -m <id>` before a session (IDs in [`docs/power_modes.md`](docs/power_modes.md)); `harness/run.py` refuses to run if the mode does not match. Never run `jetson_clocks`.

### 6. Analysis and report

```bash
pip install -r analysis/requirements.txt
python3 analysis/make_figures.py --logs logs --out analysis/out    # every figure + analysis/out/numbers.json
python3 analysis/fill_report.py                                     # docs/report/report_template.md -> docs/report/report.md
python -m pytest analysis/tests harness/tests scripts/tests
```

`make_figures.py` is deterministic (fixed bootstrap seeds, sorted inputs): deleting `analysis/out/` and running it again gives the same numbers on any machine. Every number in the report comes from `numbers.json`. `scripts/archive_logs.sh` packs `logs/` (git-ignored) with a checksum for upload; `scripts/make_demo_video.py` builds the side-by-side demo video.

---

## Repository layout

```
methods/      planner submodules pinned to one commit each; our changes go in methods/patches/
harness/      run orchestrator (run.py), recorder, power logger, launch files, ROS 2 packages
maps/         world files + ground-truth grids (m1_house, m2_office, m2_office_2x, m3_warehouse)
configs/      common params, Nav2 / SLAM params, per-method params, start poses, schedules
analysis/     coverage, energy, statistics, figures, report filler
scripts/      setup helpers, schedules, batch runner, Jetson and Mac helpers
docker/       Jetson (Humble on JetPack 7) and Mac sim containers
docs/         setup notes, pre-registration, rules, log format, run log, provenance, report
logs/         run outputs (git-ignored)
```

Key documents: [`docs/preregistration.md`](docs/preregistration.md) (hypotheses, metrics, tests), [`docs/common_rules.md`](docs/common_rules.md), [`docs/log_format.md`](docs/log_format.md), [`docs/block_e_procedure.md`](docs/block_e_procedure.md), [`docs/power_modes.md`](docs/power_modes.md), [`docs/baseline_provenance.md`](docs/baseline_provenance.md), [`docs/benchmark_runs.md`](docs/benchmark_runs.md), [`docs/run_log.md`](docs/run_log.md), [`docs/pilot_report.md`](docs/pilot_report.md). Build instructions per module: [`instructions.md`](instructions.md).

Pinned planners:

| Submodule | Repo | Branch | Commit |
|-----------|------|--------|--------|
| `methods/m-explore-ros2` | robo-friends/m-explore-ros2 | main | `326cf8a` |
| `methods/frontier_exploration_ros2` | mertgulerx/frontier_exploration_ros2 | main | `11864e4` |
| `methods/roadmap-explorer` | suchetanrs/roadmap-explorer | main (Humble tested) | `203ff26` |
| `methods/ARiADNE` | marmotlab/ARiADNE | new_version | `ea8bc6a` |
| `methods/ARiADNE-ROS-Planner` | marmotlab/ARiADNE-ROS-Planner | humble (ROS 2 port) | `c41b4c9` |

ARiADNE is kept for the baseline reproduction ([`docs/ariadne_log.md`](docs/ariadne_log.md)); it is not one of the three study methods.

Pinned worlds (Module 10; models used unchanged, world files converted to Fortress in `maps/<map>/<map>.sdf`):

| Submodule | Repo | Branch | Commit |
|-----------|------|--------|--------|
| `maps/m1_house/aws_world` | aws-robotics/aws-robomaker-small-house-world | ros2 | `ff9631c` |
| `maps/m3_warehouse/aws_world` | aws-robotics/aws-robomaker-small-warehouse-world | ros2 (1.0.5) | `ee0af73` |
