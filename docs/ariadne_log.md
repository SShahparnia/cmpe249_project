# ARiADNE log (Module 7)

> **Removed after the study.** ARiADNE was dropped for roadmap-explorer (decision below). Its submodules (`methods/ARiADNE`, `methods/ARiADNE-ROS-Planner`), `harness/ariadne_adapter`, `configs/methods/ariadne.yaml`, its timing patch and `scripts/jetson/ariadne_infer_bench.py` were deleted in PR #38; paths below refer to the repo before that.

Owners: Joey, Aaron. Hard deadline: **end of Week 4.** If Step A or Step C fails, switch to `roadmap` and record it in [baseline_provenance.md](baseline_provenance.md). Do not keep debugging ARiADNE in Week 5.

## Hours

| Date | Who | Hours | What |
|------|-----|-------|------|
| 2026-11-23 | Aaron | TODO | Code reading: ROS version, interfaces, checkpoint, training vs. deployment params. Wrote `harness/ariadne_adapter` and the timing patch (not built or run yet). |

## Step A: does the model work? (authors' Python environment)

Findings from reading the repos (2026-11-23):

- The pinned `methods/ARiADNE` is the **`new_version`** branch. It has training code (`driver.py`, `runner.py`, `worker.py`, `env.py`) and 5,663 training maps in `maps/`, but **no test script and no checkpoint**.
- The only checkpoint is in the ROS planner: `methods/ARiADNE-ROS-Planner/src/rl_planner/rl_planner/model/checkpoint.pth` (51 MB, key `policy_model`).
- The README of `new_version` says the original implementation is on the `main` branch. The test script the instructions expect may be there. **TODO:** check `main` for a test driver and test set, and decide which code and checkpoint pair Step A uses. The pair has to match: the ROS checkpoint may not load into the `main` branch model.
- Python requirements (README): PyTorch, `scikit-image`, `matplotlib`, `ray`, `tensorboard`; the ROS planner README uses Python 3.10.12 and the CPU torch wheel.

Step A run 2026-11-29 (Shervan, with Claude Code) on the Jetson (15W) in the Humble container, in an isolated venv (`logs/venv_ariadne`, not committed):

| Item | Value |
|------|-------|
| Code and checkpoint | `marmotlab/ARiADNE` branch `main` @ `8d726ad` (has `test_driver.py`, the test maps and its own checkpoint `model/ae_clean/checkpoint.pth`), unpacked with `git archive` outside the pinned submodule, which stays at `new_version` |
| Python / PyTorch versions | Python 3.10.12, torch 1.12.0 (CPU, aarch64), ray 2.2.0, scikit-image 0.19.3, scikit-learn 1.2.0, numpy 1.23.5. README pins Python 3.10.8 and ray 2.1.0; ray 2.1.0 has no aarch64 wheel, and ray only parallelises episodes. |
| Changes to the authors' test | `test_parameter.py`: `NUM_META_AGENT` 16 -> 6 (cores on the board), `SAVE_LENGTH` True. Nothing else. |
| Test episodes | 100 (`NUM_TEST`), the first 100 maps of `DungeonMaps/test` in the driver's reverse-sorted order; this mixed folder corresponds to the paper's "random" set (the driver's comment names the other sets easy / medium / complex) |
| Our mean trajectory length | **1151.6 (sd 352.3)** |
| Paper's mean trajectory length | 1204 (sd 378), Table I, random set (Cao et al., ICRA 2023, arXiv 2301.11575) |
| Within ~10%? | **Yes: -4.4%. Step A passes.** |
| Runtime | 6 min 7 s wall for 100 episodes |

Caveat: this validates the original ARiADNE model (`main`). The planner we benchmark, ARiADNE-ROS-Planner, ships its own checkpoint trained with the newer code (`new_version`); Step C checks that one in our stack.

## Step B: does it run on the Jetson?

| Item | Value |
|------|-------|
| PyTorch wheel for our JetPack | JetPack 7 (L4T R39.2): CPU wheel `torch 2.14.1+cpu` (aarch64, download.pytorch.org) in the Humble container (`docker/jetson/Dockerfile`), same build type as the sim machine. No CUDA. |
| Checkpoint load time | 0.36 s (1.45 M parameters, +68 MB RSS) |
| Inference time per step | Policy forward pass, synthetic graphs (`scripts/jetson/ariadne_infer_bench.py`, 30 reps), median / p95 ms. 15W (6 threads): 100 nodes 30.2 / 40.6; 300 nodes 56.5 / 59.5; 1000 nodes 242.6 / 253.0. 7W (4 threads): 100 nodes 45.5 / 47.6; 300 nodes 91.1 / 99.6; 1000 nodes 451.6 / 517.5 (checkpoint load 0.54 s). Whole planning cycle (graph update + policy) still to come from `PlanningCycle` in a real run. |
| Memory used | Peak RSS 350 MB at 1000 nodes (from `getrusage`, not jtop; jtop is not available on JetPack 7) |

Step B measured 2026-11-29 (Shervan, with Claude Code). Pass: the policy loads and runs on the Jetson CPU well inside the 1 s replanning period.

Known blocker, already handled in our launch: the authors' `rl_planner.launch.py` preloads `/usr/lib/x86_64-linux-gnu/libstdc++.so.6`, which does not exist on aarch64.

## Step C: does it run in our ROS 2 stack?

- [x] ROS version: **ROS 2 Humble** (`humble` branch). No port needed.
- [x] Inputs and outputs listed (see [baseline_provenance.md](baseline_provenance.md)).
- [x] Adapter written: `harness/ariadne_adapter`; built and run 2026-11-29 (sim PC and Jetson container).
- [ ] Map-resolution decision recorded (0.4 m downsample vs. raw 0.05 m).
- [ ] Run on the default TB4 world until the map is mostly covered. **Not passed** with the draft `configs/methods/ariadne.yaml` (below).

Step C runs, 2026-11-29 (Shervan, with Claude Code):

1. **Full stack, sim PC:** `harness/run.py --method ariadne --map m3_warehouse --pose 0` (the AWS warehouse: open, like the default TB4 world, and it has ground truth), draft `ariadne.yaml` (0.4 m map, `node_resolution` 2.0, `min_utility` 3, `sensor_range` 12), proposed Nav2/SLAM config. The planner loads its own checkpoint, builds its graph, and its waypoints reach Nav2 through the adapter: 25 planning cycles, 3 waypoints, 6.4 m driven, decision time median 66 ms (p95 100) with 26-125 frontier cells. Then, about 25 s sim in, it logs "Exploration Completed" at **45% coverage** and stops; the run ends `stuck` (no planning cycle for 60 s). Logs: `~/eb_logs/stepC/` on the sim PC.
2. **Planner alone on the Jetson (15W), no simulator:** a feeder script (2D ray-cast lidar on `maps/m2_office/gt.pgm`, robot driven to each waypoint) on a spare ROS domain. With the draft config the planner declares "Exploration Completed" at its first decision: the start room's exits are narrow doors, its graph has 2 nodes 2 m apart, 14 of 15 frontier cells are out of line of sight, and a node with `<= min_utility` visible frontier cells gets zero utility. With `node_resolution` 1.0 and `min_utility` 1 it explores (11% -> 56% of free space, 92 cycles; **whole planning cycle median 368 ms, p95 425**, against 30-57 ms for the policy forward pass alone), then **crashes** (`Exception in RL Planner: ...`, the planner catches it and exits; first reported here as "stops early", corrected 2026-11-29). The feeder's ray casting shares the CPU, so 368 ms is slightly high.
3. **Tuning attempt, full stack, sim PC** (option D sensor rates, RTF ~1): `node_resolution` 1.0, `min_utility` 1, `m3_warehouse` pose 0: the planner crashed after 19 cycles with `Exception in RL Planner: 'NoneType' object has no attribute 'data'` (a graph-node lookup `nodes_dict.find(coords)` returned nothing), 38% coverage, decision median 282 ms. Both 1.0 m runs crashed; the authors' 2.0 m never did. Likely cause: node spacing must be a whole number of 0.4 m map cells (2.0 = 5 cells, 1.0 = 2.5). Rerun with `node_resolution` 1.2 (3 cells), same pass rule (>= 2 of 3 runs on `m3_warehouse` poses 0-2 reach 80% coverage). Logs: `~/eb_logs/ariadne_tune/`, `~/eb_logs/ariadne_tune12/`.
4. **Tuning attempt, `node_resolution` 1.2, `min_utility` 1** (2026-11-29, 15:02-15:20, no crashes):

   | Pose | Outcome | Coverage | Sim time | Distance | Cycles | Median decision |
   |---|---|---|---|---|---|---|
   | 0 | planner declared "Exploration Completed" | 38% | 91 s | 7.9 m | 30 | 176 ms |
   | 1 | planner declared "Exploration Completed" | 37% | 104 s | 8.3 m | 43 | 108 ms |
   | 2 | **complete** | 95% | 76 s | 13.6 m | 58 | 304 ms |

   **1 of 3 runs reached 80%: the pre-set rule fails.** The early stop depends on the start pose: from pose 2 most of the open warehouse is visible at once; from poses 0 and 1 the planner sees too few frontiers with positive utility and ends exploration. Reported as a finding (fragile to the start pose with our 12 m lidar and indoor maps), not tuned further, per the Week 4 deadline.

Reading: the authors' parameters assume large open spaces and a 20 m sensor. With our 12 m lidar, 0.4 m cells and indoor maps the graph is too coarse to see frontiers through doorways, and the planner ends exploration early. Options for the Module 7 decision: tune (denser graph, lower `min_utility`, or the raw 0.05 m map; a departure from the trained setup that must be reported), or the planned `roadmap` fallback.

## Decision

| Date | Decision | Reason | Who |
|------|----------|--------|-----|
| 2026-11-29 | **DECIDED: roadmap** (Shervan; Joey and Aaron confirm in the prereg-v1 acknowledgement) | Step A pass (-4.4%), Step B pass, Step C fail: with the authors' parameters the planner ends at 45%; tuned (1.2 m, min_utility 1) 1 of 3 runs reach 80% against the pre-set 2 of 3 | Shervan |
