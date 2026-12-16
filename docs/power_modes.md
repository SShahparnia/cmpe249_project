# Jetson power modes (Module 2, step 2)

Generated with `python3 scripts/jetson/parse_nvpmodel.py /etc/nvpmodel.conf` and **checked by hand against the raw file and sysfs**. Do not assume mode IDs; they differ between JetPack releases.

The `name` column is the exact string used as `power_mode` in run IDs and CSVs (Section 0.1).

Board: NVIDIA Jetson Orin Nano Developer Kit (8 GB), L4T R39.2 (JetPack 7), `/etc/nvpmodel.conf` -> `/etc/nvpmodel/nvpmodel_p3767_0003.conf` (the non-Super configuration).

| Mode ID | Name | CPU cores online | Max CPU freq (MHz) | Max GPU freq (MHz) | Default? | Needs reboot to switch? |
|---|---|---|---|---|---|---|
| 0 | 15W | 6 | 1510 (conf `MAX_FREQ -1` = no cap; hardware max from `cpuinfo_max_freq`) | 625 (conf: no cap; `17000000.gpu` devfreq max) | yes | **yes** (`nvpmodel -m` reboots the board) |
| 1 | 7W | 4 | 960 | 408 | | **yes**; after the reboot sysfs shows CPUs 0-3 online, `scaling_max_freq` 960000, GPU devfreq max 408000000 |

Switching reboots the board, so the container (`scripts/jetson/ros.sh up`) has to be started again afterwards, and each Block E session starts with a fresh boot. Let the board settle about 2 minutes (load average below 1) before any idle measurement.

Measured power (INA3221 `VDD_IN`, sysfs, 5 min each, 2026-11-29):

| Mode | Idle (mW) | Full CPU load (mW) | Load - idle (mW) |
|---|---|---|---|
| 15W | 4527 (sd 40) | 7437 (sd 79), `stress-ng --cpu 6` | 2910 |
| 7W | 4376 (sd 58) | 5374 (sd 27), `stress-ng --cpu 4` (4 cores online) | 998 |

Only these two modes are defined. The 25 W / `MAXN_SUPER` modes in the original proposal need the Super configuration (`nvpmodel_p3767_0003_super.conf`), which is not enabled on this board.

Switch with `sudo nvpmodel -m <id>`, check with `nvpmodel -q` (on the host, not in the container; sudo needs the `sjsujetson` password).

## Chosen for Block E

| Role | Mode ID | Name | Reason |
|------|---------|------|--------|
| Lowest power | 1 | 7W | only low-power mode on the board; 4 of 6 cores, CPU capped at 960 MHz |
| Highest power | 0 | 15W | highest mode available without the Super configuration |

Verified by: Claude Code session with Shervan, 2026-11-29, L4T R39.2.

Confirmed by: Shervan, 2026-12-16 (read-only re-check on the board, no mode switch). L4T R39.2. `/etc/nvpmodel.conf` -> `nvpmodel_p3767_0003.conf`. `nvpmodel -q`: `15W`. Online CPUs `0-5`. `scaling_max_freq` = `cpuinfo_max_freq` = 1510400. GPU devfreq max 624750000. `parse_nvpmodel.py` lists the same two modes (7W: 4 cores, 960 MHz CPU, 408 MHz GPU). The 7W sysfs values were not re-read because that needs a mode-switch reboot. The 2026-11-29 reading above stands, and `harness/run.py` checked `nvpmodel -q` before every 7W run.
