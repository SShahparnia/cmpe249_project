# Run log

Every invalid run, rerun, and anything odd seen in the daily check (Modules 16, 19). One row per event.

| date | who | run_id | what happened | action |
|------|-----|--------|---------------|--------|
| 2026-11-30 | Shervan (Claude Code) | Q_nearest_m2_office_p03_laptop_20261130-005141 | no outcome: sim PC lost power mid-run (Block Q row 23) | Block Q resumed at 01:01 with run_batch (skips cells with data); analysis/load.py now treats a run with no outcome as invalid |
| 2026-11-30 | Shervan (Claude Code) | Q_nearest_m2_office_p03_laptop_20261130-102443 | rerun 1 of row 24 | outcome stuck |
| 2026-11-30 | Shervan (Claude Code) | (Block E 15W, no run) | Block E start check never passed: remote `pgrep -f scratchpad/blockQ.sh` over ssh matched its own shell, so E waited 10:29 to 18:03 after Q finished | pattern changed to `[s]cratchpad/blockQ.sh`; no data affected |
| 2026-11-30 | Shervan (Claude Code) | (sim PC) | WSL shut down when idle after Block Q, taking sshd (port 2222) with it | hidden keep-alive `wsl.exe -d Ubuntu-22.04 -- sleep 86400` started from Windows; no data affected |
| 2026-11-30 | Shervan (Claude Code) | E_nearest_m1_house_p03_15W_20261130-183154 | no outcome: Jetson unplugged at 18:32 (rebooted mid-run) | 15W session restarted per procedure (settle, idle baseline); cell rerun at 22:16 |
| 2026-11-30 | Shervan (Claude Code) | E_roadmap_m3_warehouse_p00_15W_20261130-185042 | invalid: /clock did not advance for 10 s wall | rerun with the same pose |
| 2026-11-30 | Shervan (Claude Code) | E_mrtsp_m3_warehouse_p00_15W_20261130-185242 | invalid: RuntimeError: Nav2 not ready after 91 s wall (RTF ~0.88) | rerun with the same pose |
| 2026-11-30 | Shervan (Claude Code) | E_nearest_m3_warehouse_p00_15W_20261130-185427 | invalid: RuntimeError: Nav2 not ready after 102 s wall (RTF ~0.87) | rerun with the same pose |
| 2026-11-30 | Shervan (Claude Code) | E_nearest_m2_office_p01_15W_20261130-185745 | invalid: RuntimeError: sim exited while waiting for Nav2 | rerun with the same pose |
| 2026-11-30 | Shervan (Claude Code) | E_mrtsp_m2_office_p01_15W_20261130-185806 | invalid: RuntimeError: sim exited while waiting for Nav2 | rerun with the same pose |
| 2026-11-30 | Shervan (Claude Code) | E_roadmap_m2_office_p01_15W_20261130-185831 | invalid: RuntimeError: sim exited while waiting for Nav2 | rerun with the same pose |
| 2026-11-30 | Shervan (Claude Code) | E_nearest_m1_house_p03_15W_20261130-221658 | rerun 1 of row 1 | outcome stuck |
| 2026-11-30 | Shervan (Claude Code) | E_roadmap_m3_warehouse_p00_15W_20261130-222055 | rerun 1 of row 3 | outcome stuck |
| 2026-11-30 | Shervan (Claude Code) | E_mrtsp_m3_warehouse_p00_15W_20261130-222612 | rerun 1 of row 4 | outcome stuck |
| 2026-11-30 | Shervan (Claude Code) | E_nearest_m3_warehouse_p00_15W_20261130-222942 | rerun 1 of row 5 | outcome timeout |
| 2026-11-30 | Shervan (Claude Code) | E_nearest_m2_office_p01_15W_20261130-225112 | rerun 1 of row 6 | outcome stuck |
| 2026-11-30 | Shervan (Claude Code) | E_mrtsp_m2_office_p01_15W_20261130-225320 | rerun 1 of row 7 | outcome stuck |
| 2026-11-30 | Shervan (Claude Code) | E_roadmap_m2_office_p01_15W_20261130-225548 | rerun 1 of row 8 | outcome stuck |
| 2026-11-30 | Shervan (Claude Code) | E_nearest_m2_office_p03_15W_20261130-225834 | rerun 1 of row 9 | outcome stuck |
| 2026-11-30 | Shervan (Claude Code) | E_nearest_m2_office_p03_15W_20261130-190139 | no outcome: batch stopped by hand during the orphan-sim cascade below | cell rerun at 22:58 (row above) |
| 2026-11-30 | Shervan (Claude Code) | (Block E 15W rows 3-8) | cause of the invalid runs above: a /clock stall left an orphan Gazebo on the sim PC; each later run started another sim on top (WSL load ~63) and the USB link lost its DHCP address | killed all ROS on the sim PC (`killall_ros.sh --keep-config`), `ipconfig /renew` on the USB adapter; added logs/clean_then_run.py (`run_batch --runner`): kills local ROS and checks the sim PC is clean before every run; resumed with EB_RESUME=1 (skips settle and idle baseline 1, already done). No invalid runs after this |
| 2026-12-01 | Shervan (Claude Code) | (Block E 7W) | session 02:29-06:38, 45/45 cells, 0 invalid; idle baselines 02:37 and 06:32; end temp 48.1 C | none |
