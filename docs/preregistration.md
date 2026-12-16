# Pre-registration (Module 18)

> **Pilot values filled in 2026-11-29** (Shervan, from `docs/pilot_report.md` Section 3b). `k_loco` decided 2026-12-01 (Section 9). To freeze: all three members reply "acknowledged" in the team channel, then tag (Section 10).
>
> Hypothesis wording: the final proposal (`docs/PROJECT_PROPOSAL.md` Section 0) states the question and names H1-H3 but not their exact text; the wording below is the reference text, adopted 2026-11-29.
>
> After the tag, nothing in this file, `configs/`, `maps/`, `analysis/` (statistics code) or the method patches changes. Any later change is a deviation, reported as such.

## 1. Hypotheses and the test for each

| | Hypothesis | Data | Test that confirms or rejects it |
|---|---|---|---|
| **H1** (quality) | Information-aware frontier selection (`mrtsp`, `roadmap`) explores with a shorter path than nearest-frontier: lower `d_95` than `nearest` from the same start pose, on each map. | Block Q, laptops | Per map and method: paired differences `d_95[method] − d_95[nearest]` over poses. Two-sided Wilcoxon signed-rank; Holm correction across the 3 maps (separately for each method). H1 holds for a method on a map when the Holm-adjusted p < 0.05 **and** the bootstrap 95% CI of the median difference lies below 0. |
| **H2** (compute) | A planner's decision time grows with the number of frontiers, most steeply for `mrtsp` (O(n²) matrix), and the growth is larger at the low power mode. | Block E, Jetson | Per method and power mode: slope of log(latency) on log(`n_frontiers`) over all planning cycles (`cycles.csv`), with a 95% CI from a cluster bootstrap over runs. H2 holds for a method when the CI excludes 0. Steeper for `mrtsp`: the slope difference CI excludes 0. Low vs high power mode: same, between modes. |
| **H3** (trade-off) | The information-aware methods' extra compute energy is small next to the locomotion energy their shorter paths save, so for a TurtleBot-class base they use less mission energy than `nearest` (break-even `k*` below a realistic `k_loco`). | Block E, Jetson | Per map, method and power mode: `k* = dE / dD` with `dE = E_board[info] − E_board[nearest]`, `dD = d[nearest] − d[info]` (medians over poses; Section 2), and a bootstrap 95% CI over poses. H3 holds when the upper end of the CI of `k*` lies below the smallest realistic `k_loco` for a TurtleBot-class base (`K_LOCO_MIN` in `analysis/q3_tradeoff.py`, with its citation; Section 2). If `dD ≤ 0`, there is no break-even and H3 is rejected for that cell. |

Q1, Q2 and Q3 in the report correspond to H1, H2 and H3.

## 2. Primary metrics (formulas)

| Metric | Formula | Source |
|--------|---------|--------|
| `d_95` | path length (m) from the planner start until GT coverage first reaches 0.95, linearly interpolated between map snapshots. Path length = sum of steps between consecutive 10 Hz poses, ignoring moves under 1 cm from the last counted point. | `analysis/coverage.py` → `summary.json` |
| `d_60` | same as `d_95` with threshold 0.60. Reported next to `d_95` everywhere; replaces it as the Pareto-figure x-axis under the rule in Section 5. | `analysis/coverage.py` → `summary.json` |
| Coverage | known GT reference cells / all GT reference cells. Reference = reachable free cells + obstacle cells bordering them (`maps/<map>/gt_reachable.npy`). SLAM cell known if value 0 or ≥ 65. | `analysis/coverage.py` |
| Planner energy above idle | `E_run − P_idle · (t1 − t0)`; `E_run` = trapezoid integral of `VDD_IN` over the planner's active window [t0, t1] (manifest `t_wall_start`, `t_wall_end`); `P_idle` = mean `VDD_IN` of the idle-stack baseline of the same session and power mode. | `analysis/energy.py` |
| Decision latency | `wall_end − wall_start` of each `PlanningCycle`; reported as median and p95 per run, then median over runs. | `cycles.csv` |
| Deadline-miss rate | fraction of planning cycles with latency > `replan_period_s`. | `cycles.csv` |
| Mission energy | `E_mission = E_board + k_loco · d`, with `k_loco` = whole-robot energy per metre of a TurtleBot-class base, swept over **0-60 J/m**; `K_LOCO_MIN` = **39.3 J/m** (Section 9). | `analysis/q3_tradeoff.py` |

## 3. Secondary metrics

`t_95` (s, sim time, same interpolation as `d_95`); final coverage; oscillation count with **X = 1.0 m** (a goal switch farther than X while the current goal was neither reached nor aborted); planner CPU time (last − first `utime + stime` of the planner process in `procs.csv`, s); GPU utilization (mean of `gpu.csv`); per-run real-time factor.

## 4. Termination and outcomes

Every run ends with exactly one outcome (`docs/log_format.md` Section 0.5), decided by `harness/run.py` from `configs/common.yaml`:

| Outcome | Rule | Counts as data? |
|---------|------|-----------------|
| `complete` | live coverage ≥ 0.95 (run continues 5 s sim, then stops) | yes |
| `timeout` | sim time since the planner start > `timeout_sim_s` = **1200 s** | yes (censored) |
| `stuck` | planner exited, or no planning cycle for 60 s sim time, or the robot stayed within 0.1 m of one spot for 60 s sim time while cycles continued (`stuck_no_motion_sim_s`, `stuck_min_motion_m`), before 0.95 | yes (censored) |
| `invalid` | sim / SLAM / Nav2 / recorder / power logger died, `/clock` stalled 10 s wall, impossible pose jump (> 1 m between samples), Nav2 not ready | no: rerun (Section 8) |

A run is never marked `invalid` because the method did badly.

## 5. Timeouts and stuck runs in the statistics

For the paired tests, a censored run's `d_95` is replaced by its **total distance** at the end of the run (`d_95_or_total` in `analysis/load.py`) and the pair is flagged. This is conservative for the censored method (its true `d_95` is at least that long). The number of censored runs per (method, map, power mode) cell is reported next to every test. `t_95` is treated the same way with total time.

**`d_60` switch rule (fixed before any Block Q/E data):** if more than half of all Block Q runs are censored for `d_95`, the Pareto figure and the H3 trade-off use `d_60` instead of `d_95` (same censoring rule, same tests), and `d_95` is reported as a secondary result. The fraction of censored runs is reported either way. Reason: in the Block E pilot (2026-11-29) every planner run was stuck at 66-80% coverage, and with mostly censored runs a `d_95` comparison measures distance-before-stuck, not exploration efficiency.

## 6. Run counts

| Block | Where | Methods | Maps | Poses (indices) | Power modes | Runs |
|-------|-------|---------|------|-----------------|-------------|------|
| P (pilot) | laptops | 3 | 3 | 0–2 | `laptop` | 27, not part of the results |
| Q (quality) | laptops | 3 | 3 | 0–14 (pilot: 15 poses, ablation dropped) | `laptop` | 135 |
| E (energy) | Jetson (Gazebo on the laptop) | 3 | 3 | 0–4 | `7W` and `15W` (`docs/power_modes.md`) | 90 |
| A (ablation) | Jetson | 3 | `m2_office_2x` | 0–4 | high (and low if time) | dropped (pilot rule) |

Poses come from `configs/start_poses/<map>.yaml` (seed 249, frozen). Run order is shuffled with a fixed seed (`scripts/make_schedule.py --seed 7`).

## 7. Analysis

- Paired unit: (map, pose[, power mode]). Effect: median of the paired differences.
- **Bootstrap 95% CI** of the median difference: resample poses with replacement, 10,000 resamples, percentile interval, seed 249 (`analysis/stats.py`, `bootstrap_ci`).
- **Wilcoxon signed-rank**, two-sided, zero differences dropped (`scipy.stats.wilcoxon`, `zero_method="wilcox"`).
- **Holm** correction across the 3 maps, separately for each method and metric.
- H2 slopes: OLS of log latency on log `n_frontiers`; CI by bootstrap over runs (cycles within a run are not independent).
- Software: `analysis/make_figures.py` rebuilds every number in `analysis/out/numbers.json` and every figure from `logs/`. **Commit: not tagged.** The `prereg-v1` tag in Section 10 was never created, and the acknowledgement table there was never filled in. Part 1 ran from a working tree at `e08b22e` with uncommitted changes: all 266 Part 1 manifests (P, Q, E) record `commit: e08b22e…` and `dirty: true`. Those changes were merged into `main` on 2026-12-01 (PRs #18-#31). The protocol as run is therefore `main` after those merges, not a tagged commit. Report this as a limitation.

## 8. Invalid runs

Rerun with the same pose. At most 2 reruns per cell (method, map, pose, power mode). If all three attempts are invalid, the cell is reported as missing, and that pose is dropped from every paired test on that map and power mode (for all methods). Every invalid run and rerun gets a row in `docs/run_log.md`.

## 9. Decisions to settle before the tag

| Decision | Where | Status |
|----------|-------|--------|
| `replan_period_s`, `timeout_sim_s`, oscillation X, Block Q size | `docs/pilot_report.md` → `configs/common.yaml` | **DECIDED** (Shervan, 2026-11-29): 1.0 s, 1200 s, 1.0 m, 15 poses per map with the ablation dropped (detectable effect ≈ 45% at 80% power; reported). Reasons in pilot report 3b |
| Sensor setup (camera, lidar and hazard rates) | `docs/common_rules.md`, `configs/common.yaml` | **DECIDED** (Shervan, 2026-11-29): camera removed, lidar 10 Hz, cliff/IR 10 Hz (option D), every sim machine; `sensor_setup` in `configs/common.yaml` |
| MRTSP solver (`greedy` vs `dp`) | `docs/baseline_provenance.md` | **DECIDED** (Shervan, 2026-11-29): greedy |
| ARiADNE map resolution (0.4 m vs raw), or the roadmap fallback | `docs/baseline_provenance.md` | **DECIDED** (Shervan, 2026-11-29): roadmap fallback (`docs/ariadne_log.md`) |
| Block E power modes | `docs/power_modes.md` | **DECIDED** (Shervan, 2026-11-29): 7W (ID 1) and 15W (ID 0), the only two modes on the board |
| Nav2 deadlock fix: NavFn `tolerance` 0.1 and goal checker `stateful: False` (TB4 defaults 0.5 / True) | `configs/nav2.yaml` | **DECIDED** (Shervan, 2026-11-29): adopted. Batch 3 (`nearest`, `m2_office` poses 0-9, option D rates): proposed median coverage 77% / 27 m, 0 invalid; stock 65% / 10 m, 3 invalid (stock also had loop closure on) |
| Nav2 composed in one process (`harness/launch/nav2_composed.launch.py`) with the costmaps' scan topic absolute (`/scan`) | `harness/run.py`, `configs/nav2.yaml` | **DECIDED** (Shervan, 2026-11-29): needed for Block E at RTF ~1 (the per-process `/clock` and `/tf` fan-out over USB made Windows reset the RNDIS link). Same servers and parameters; composition is nav2_bringup's own default. Every machine uses it. A first version without the absolute `/scan` left the costmaps without lidar; those runs are set aside (`docs/jetson_setup.md` 6b) |
| SLAM loop closure off (`do_loop_closing: false`) | `configs/slam_toolbox.yaml` | **DECIDED** (Shervan, 2026-11-29): off for every run; false closures in `m2_office`; report as a threat to validity |
| No-motion stuck rule (60 s, 0.1 m) | `configs/common.yaml`, `harness/run.py` | **DECIDED** (Shervan, 2026-11-29): kept; it only ends runs that are already censored, earlier |
| Secondary coverage threshold | Sections 2, 5 | **DECIDED** (Shervan, 2026-11-29): `d_95` primary, `d_60` secondary, switch rule in Section 5 |
| `k_loco` range and its source | Section 2, `analysis/q3_tradeoff.py` | **DECIDED** (Shervan, 2026-12-01, before any Block E analysis was run): `k_loco` is **whole-robot** energy per metre (drive plus the base's electronics). `K_LOCO_MIN` = **39.3 J/m**: Mokhtari et al. 2024, *Low-power Energy Management Module for Ambiently Powered Robotic Swarms* (Univ. Antwerp / imec), TurtleBot3 Burger power model fitted to measured power (MAPE 3.5%), example of 1255 J over 145.3 s from (10, −7) to (−10, 7); path between 24.4 m (straight line) and 32.0 m (145.3 s at the Burger's 0.22 m/s maximum) gives 39.3-51.4 J/m, lower end taken. Includes the TurtleBot3's Raspberry Pi, which slightly overlaps the compute energy in `E_board` (reported as a limitation; it favours H3). Sweep widened from 0-30 to 0-60 J/m so `K_LOCO_MIN` lies inside it. Lower values (e.g. drive-only, for which no citable number was found) are covered by the sweep and the break-even figure. Haji Ali Mohamadi et al. 2025 (doi:10.1002/rob.22470) could not be accessed (paywall) |
| Hypothesis wording | Section 1 | **DECIDED** (Shervan, 2026-11-29): Section 1 text (the proposal names H1-H3 without exact text) |

## 10. Freezing

```bash
git add docs/preregistration.md configs/ docs/pilot_report.md
git commit -m "Pre-registration v1"
git tag -a prereg-v1 -m "Protocol frozen"
git push origin prereg-v1
```

| member | acknowledged (date) |
|--------|---------------------|
| Shervan | |
| Joey | |
| Aaron | |
