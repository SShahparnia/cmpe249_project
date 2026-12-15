# Part 2: deviations from prereg-v1 (Ubuntu rerun, 2026-12-13)

Part 1 is the study as pre-registered (`prereg-v1`), run on WSL: 29 of 135 Block Q runs complete,
98 stuck, 8 timeout, and none of the 45 office runs complete (`analysis/out/numbers.json`).
Part 2 reruns the study on native Ubuntu 22.04 after diagnosing why runs got stuck. Every change
below is a deviation from `prereg-v1` (preregistration.md, line 7). Each applies to all methods
or fixes a defect in one method's code or configuration. Part 1 results stay as they are; the
report presents both parts.

All evidence is from runs on the Ubuntu machine. Run folders are in `logs_diag/`, `logs_fix/` and
`logs_verify/` (not committed, like `logs/`). `analysis/diagnose_stuck.py <logs dir>` prints the
per-run diagnosis quoted here.

## D1. Method code patches

| Patch | Defect (evidence) | Fix |
|---|---|---|
| `methods/patches/m-explore-ros2-unblock-reached-goal.patch` (nearest) | A frontier whose centroid lies in known space stays open after its goal is reached. explore_lite reselects it at once; each SUCCEEDED resets the progress timer, and the blacklist only acts on an active goal. Office run `logs_diag/…200102`: 770 SUCCEEDED results while the robot moved 5 mm. | If the selected frontier is the goal just reached (within 1 cm), blacklist it and replan. |
| `methods/patches/roadmap-explorer-unchanged-goal.patch` (roadmap) | While a goal is active, every BT tick re-publishes it on Nav2's `goal_update` topic. Nav2's default BT (`navigate_to_pose_w_replanning_and_recovery.xml`) skips all recoveries while `GoalUpdated` is true, so a robot pinned at a wall was never backed out. | Do not re-publish a goal within 1 cm of the last one sent (the rule the other methods already follow, common_rules.md). |

## D2. Method configuration

| File | Change | Evidence |
|---|---|---|
| `configs/methods/mrtsp.yaml` | `goal_preemption_enabled: false`, `frontier_suppression_enabled: true` (package options) | `logs_fix/…203854` (debug log): 44 of 45 cancels were "visible reveal gain exhausted … deferring reselection", then the same frontier was reselected. Preemption off alone still stuck (`…204222`); with suppression on, office pose 0 completed (`…204247`, 95.7%). |
| `configs/methods/roadmap.yaml` | `explorationBT.bt_sleep_ms: 1000` (package 70) | The BT ticked at about 14 Hz, so Nav2 replanned at about 12 Hz (bag `logs_fix/bags/roadmap_office_p0`). 1000 ms equals the common 1 s replan period. |

## D3. Nav2 (`configs/nav2.yaml`, all methods)

* NavFn `tolerance` 0.1 → **0.5** and `general_goal_checker.stateful` False → **True**: back to the
  TB4 defaults. Part 1 changed them (2026-11-29) against the nearest deadlock, which D1 now fixes at
  its source. With 0.1, nearest alternated between frontier goals inside walls (GT-unreachable) and
  each new goal reset the progress timer (`logs_fix/…203736`).
* `FollowPath`: **Regulated Pure Pursuit** instead of DWB, with DWB's speed limits (0.26 m/s,
  1.0 rad/s). In `logs_fix/…204500` DWB output exactly 0 m/s forward speed for the last 60 s with the
  goal 1.33 m away; commands reached the wheels and no hazard was active.

## D4. Warehouse world: `m3_warehouse_lf` replaces `m3_warehouse`

Built by `maps/tools/make_lidar_fix_world.py`, which reproduces the committed world byte for byte.
Collision geometry is unchanged. The script adds:

* visual-only boxes over every cell where the collision geometry blocks the robot at any body
  height but the lidar sees nothing (shelves, a desk);
* solid boxes over the outer wall.

Evidence (a scan at start pose 1 against the ground truth):
* Rays within 0.1 m of the ground truth rose from 70% to 87%.
* Hits outside the building fell from 35 to 0.
* An earlier version that copied the collision meshes as visuals had no effect: 130 rays still
  passed through them, most likely because single-sided mesh faces are culled.

Reachable area is 232.5 m² (`m3_warehouse`: 235.5 m²). All 20 start poses remain valid.

## Tried and rejected

* `slam_toolbox` with `minimum_travel_distance`/`heading` 0.1 (stock 0.0/0.0). SLAM stopped
  dropping scans in the warehouse, but three cells that had failed did worse: 64.6% → 18.9%,
  76.4% → 25.5% and 90.5% → 66.5%. SLAM stays at the stock config.
* Stock TB4 Nav2 alone, without D1 to D3: roadmap office pose 0 still got stuck (35.7%,
  `logs_fix/…205012`).

## Verification (`logs_verify/`, final fix set, 3 parallel slots)

| Map | nearest | mrtsp | roadmap |
|---|---|---|---|
| m1_house p1, p2 | complete 96.4%, complete 96.6% | complete 96.6%, complete 97.1% | complete 98.1%, complete 96.9% |
| m2_office p1, p2 | complete 95.9%, stuck 91.4% | complete 95.0%, stuck 95.0% | complete 97.1%, complete 97.5% |
| m3_warehouse_lf p1, p2, p3 | stuck 64.6%, complete 96.4%, stuck 87.5% | stuck 83.8%, complete 95.0%, stuck 90.5% | stuck 76.4%, complete 95.3%, stuck 90.6% |

* **Overall:** 13 of 21 runs complete, and every run passed 60% coverage, so none is censored for
  d_60. Part 1 completed 21% of runs, and 20.7% were censored for d_60.
* **The two office "stuck" runs** ended at 91–95% with only frontiers inside walls left.
* **Warehouse caveat:** the warehouse simulation runs below real time with 3 parallel slots (mean
  RTF 0.62–0.97; house and office 1.00).

## Infrastructure notes (not deviations: no change to what a run measures)

* **Remote sim stop bug (Block E, fixed 2026-12-14).** `harness/run.py` started the remote Gazebo as
  `cd … && source … && export … && setsid ros2 launch … & echo $! > pidfile`. `&&` binds tighter
  than `&`, so the whole chain ran in a background subshell and the pid file held that subshell's
  pid, not the launch's process group: the end-of-run stop signalled nothing and every sim started
  with `--sim-ssh` kept running on the sim PC. Fixed by ending the setup chain with `;` before
  `setsid`, plus a backstop that kills any sim-PC process whose environment carries the run's
  `EB_RUN_ID`. Tested from the Jetson container: the pid file now holds the launch's process group
  and nothing is left after the stop, also with the pid file removed (backstop alone).
  Consequences:
  * the Jetson smoke run of 2026-12-13 23:51 left a headless `m1_house` sim (domain 49, its own
    Gazebo partition) running on the sim PC for the whole of Block Q (~70% of one core). Block Q used
    domains 50–52 and partitions `eb_slot1..3`, so it was not connected to Q's runs; it only took CPU.
    All 135 Q runs were valid; house/office RTF 1.00, warehouse 0.90–0.94.
  * the first Block E 7W session (2026-12-14 08:23) was stopped after its first run
    (`E_roadmap_m1_house_p03_7W_20261214-083351`, invalid, RTF ~0.05: the idle-baseline sim was still
    running in the same partition) and the start of the second (`E_nearest_m1_house_p03_7W_20261214-085407`,
    interrupted by hand). The first idle baseline (`idle_7W_20261214-082825`) itself is valid (RTF 1.00;
    its sim stayed up only after it ended). The session was restarted after the fix.
