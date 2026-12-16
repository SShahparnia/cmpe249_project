# Jetson setup (Module 2)

Goal: someone can set up the board from this page without asking questions.

## 1. Board as delivered (no re-flash)

The board came pre-flashed with **JetPack 7**, not the JetPack 6 that the original build plan assumed. We kept it (Section 3 of the proposal plans JetPack 7 on Ubuntu 24.04) and run ROS 2 Humble in a container instead of re-flashing.

| Item | Value |
|------|-------|
| Board | NVIDIA Jetson Orin Nano Developer Kit (8 GB), from `/proc/device-tree/model` |
| JetPack | 7.x (L4T R39.2), Ubuntu 24.04.4 LTS |
| L4T (`cat /etc/nv_tegra_release`) | `# R39 (release), REVISION: 2.0, GCID: 45755727, BOARD: generic, EABI: aarch64, DATE: Mon Jun 1 2026`; `nvidia-l4t-core 39.2.0-20260601141651` |
| nvpmodel config | `nvpmodel_p3767_0003.conf` (non-Super): modes 15W (ID 0, default) and 7W (ID 1), see [power_modes.md](power_modes.md) |
| Storage device | NVMe, Crucial `CT1000P310SSD8`, 1 TB (root on `/dev/nvme0n1p1`) |
| Hostname / user | `sjsujetson-66` / `sjsujetson` (in the `sudo` and `docker` groups; sudo needs the password) |
| Date / who | 2026-11-29, Shervan |

## 2. Software: ROS 2 Humble in a container

JetPack 7 is Ubuntu 24.04, which has no ROS 2 Humble packages, so a native install (as on JetPack 6 / 22.04) is not possible. Instead, SLAM, Nav2, the planners, the recorder and the power logger run in a Humble arm64 container with host networking, host PID and host IPC. Same ROS distro and package versions as the sim machine (`docs/common_rules.md` rule 1). The board needs internet for the first build (Wi-Fi or Ethernet).

```bash
git clone --recursive https://github.com/SShahparnia/cmpe249_project.git ~/cmpe249_project
cd ~/cmpe249_project
bash scripts/apply_patches.sh
bash scripts/jetson/ros.sh build      # ~10-15 min: ros:humble-ros-base-jammy + Nav2, slam_toolbox, TB4 nav, CPU torch
bash scripts/jetson/ros.sh up         # container cmpe249-jetson, EB_IFACE=l4tbr0 (USB-C link) by default
bash scripts/jetson/ros.sh exec "colcon build --base-paths harness methods --packages-up-to explore_lite frontier_exploration_ros2 roadmap_explorer --cmake-args -DCMAKE_BUILD_TYPE=Release"
bash scripts/jetson/ros.sh shell      # interactive shell, ROS env sourced
```

Image notes (`docker/jetson/Dockerfile`):
- `OPENBLAS_CORETYPE=ARMV8` and pip `numpy==1.26.4`: on arm64 the torch wheel bundles its own OpenBLAS, which clashes with apt numpy 1.21's system OpenBLAS ("numpy fails sanity check" once torch is imported). numpy 1.26 is still 1.x, so the apt extensions (ROS messages, scipy, pandas, skimage) keep working.
- pip's torch pulls a newer `setuptools` into `/usr/local`; it is removed again because it breaks colcon's `ament_python` builds on Humble. Same fix on the sim machine (`pip uninstall setuptools` from `~/.local`).
- CPU PyTorch (as in the ARiADNE-ROS-Planner README and on the sim machine). A CUDA build for JetPack 7 would need NVIDIA's aarch64 wheels; not used.
- `nvpmodel`, `jetson_clocks` and `tegrastats` are host tools: run them on the host, not in the container.
- jtop (`jetson-stats`) is not installed; power comes from sysfs (Section 6).

## 3. Clocks and fan

- **Never run `jetson_clocks` during experiments.** It locks clocks at max and overrides the power mode.
- Fan as found, used for **every** block: `/etc/nvfancontrol.conf` `FAN_DEFAULT_CONTROL close_loop`, `FAN_DEFAULT_PROFILE quiet`, `FAN_DEFAULT_GOVERNOR cont`; `nvfancontrol` active.

## 4. Network

The sim machine connects over the **USB-C cable** (no Ethernet adapter needed): the Jetson is `192.168.55.1` on `l4tbr0`, the PC gets `192.168.55.100`. Internet (image build, NTP) comes over Wi-Fi.

- Jetson: `EB_IFACE=l4tbr0` (set by `scripts/jetson/ros.sh up`).
- Sim machine on Windows/WSL2: `.wslconfig` with `networkingMode=mirrored`; the USB-C link is `eth1` or `eth2` inside WSL (**the name changes when the Jetson reboots**, so `~/.profile` looks it up by its address 192.168.55.100 instead of hardcoding it).
- **Windows Hyper-V firewall** blocks inbound traffic to WSL by default in mirrored mode, so the Jetson cannot reach WSL until this rule is added (admin PowerShell, once):
  ```powershell
  New-NetFirewallHyperVRule -Name "ExploreBench-Jetson-UDP" -DisplayName "ExploreBench: ROS 2 DDS from Jetson (USB-C)" -Direction Inbound -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol UDP -RemoteAddresses 192.168.55.0/24 -Action Allow
  ```
- **Use unicast peers on both ends** (`scripts/ros_env.sh`): `EB_PEERS="192.168.55.100 192.168.55.1"`. `scripts/jetson/ros.sh up` sets it in the container. On WSL, pinning DDS to `eth2` *without* peers breaks the sim's own local traffic (multicast loopback on `eth2` does not work under mirrored networking; Gazebo's `/clock` never arrives), while `EB_IFACE=eth2` + `EB_PEERS` works for both the local sim and the Jetson.

### Block E: the Jetson starts Gazebo on the sim PC over SSH (`harness/run.py --sim-ssh simpc`)

Set up once (2026-11-29):

- WSL: `openssh-server` on **port 2222**, key login only, one user (`/etc/ssh/sshd_config.d/90-explorebench.conf`); the Jetson's key `~/.ssh/id_ed25519_simpc` is in WSL's `authorized_keys` with `from="192.168.55.1"`.
- Windows (admin PowerShell, once): a second Hyper-V firewall rule for TCP 2222 from the Jetson only:
  ```powershell
  New-NetFirewallHyperVRule -Name "ExploreBench-Jetson-SSH" -DisplayName "ExploreBench: SSH 2222 from Jetson (USB-C)" -Direction Inbound -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol TCP -LocalPorts 2222 -RemoteAddresses 192.168.55.0/24 -Action Allow
  ```
- Jetson `~/.ssh/config`: `Host simpc` -> `192.168.55.100`, port 2222, user on WSL, `IdentityFile ~/.ssh/id_ed25519_simpc`, `UpdateHostKeys no` (the container mounts `~/.ssh` read-only).
- WSL `~/.profile`, for SSH sessions only (so local runs keep working with the cable unplugged): `EB_IFACE` = whichever interface holds 192.168.55.100 (`ip -o -4 addr show | awk '$4 ~ /^192\.168\.55\.100\// {print $2; exit}'`; a hardcoded `eth2` broke the first 7W pilot after a Jetson reboot renamed the link to `eth1`: the sim's DDS failed with `rmw_create_node: failed to create domain`), `EB_PEERS=...`, and **WSLg's display** (`DISPLAY=:0`, `WAYLAND_DISPLAY=wayland-0`, `XDG_RUNTIME_DIR=/run/user/<uid>`). Without a display, Gazebo's software OpenGL renderer aborts in OGRE (`RenderSystem_GL`, exit code 134) when started over SSH, and Nav2 on the Jetson then waits forever.
- The container mounts the host's `/var/lib/nvpmodel` and `/etc/nvpmodel.conf` read-only, so `run.py` can check the active power mode (`current_power_mode()`; `nvpmodel` itself is a host-only tool).

Every session:

- **Keep the WSL distro running** (`wsl -d Ubuntu-22.04 -- sleep infinity` in a spare window): WSL stops an idle distro after a while, which also stops its SSH server, and the Jetson can no longer start the sim.
- Check from the Jetson: `docker exec cmpe249-jetson ssh simpc 'bash -lc "echo \$DISPLAY \$EB_IFACE"'` prints `:0 eth1` (or `eth2`); an empty interface means the USB link is down. **Run this after every Jetson reboot** (e.g. a power-mode switch).
- Known WSL issue under mirrored networking: `ros2` CLI commands that go through the ROS 2 daemon hang; use `--no-daemon` (e.g. `ros2 topic list --no-daemon`). Nodes and `harness/run.py` are not affected.
- A wired Ethernet link instead of USB-C needs static IPs on both ends (e.g. 192.168.249.1/24 and .2/24 with NetworkManager); the study used the USB-C link.

## 5. Time sync (Section 0.3)

The board keeps time with NTP over Wi-Fi (`timedatectl`: synchronized, NTP active). **Without internet it boots at 1970** (no NTP source), which breaks the shared `t_wall` clock, so keep Wi-Fi up during Block E or set up chrony between the two machines.

**What the study did:** Wi-Fi stayed up and the board kept plain NTP (`systemd-timesyncd`). chrony was never installed on the Jetson. As a result, `chrony_offset_s` is `null` in every Block E manifest: all 98 Part 1 runs (2026-11-30 and 2026-12-01) and all 92 Part 2 runs (2026-12-14). No run was affected, because the recorder and the power logger both run on the Jetson (`docs/log_format.md`), so `t_wall` and the power samples come from one clock. The sim PC runs on `/clock` (sim time). On 2026-12-16 `timedatectl` on the board showed `System clock synchronized: yes`, `NTP service: active`. The `chrony` checkbox in `docs/block_e_procedure.md` was not met; report this as a deviation.

## 6. Power-logging smoke test (steps 6-8)

jtop is not available on JetPack 7 here, so the smoke test uses the logger's sysfs source (INA3221 at `/sys/bus/i2c/drivers/ina3221/1-0040/hwmon/hwmon4/`, rails `VDD_IN`, `VDD_CPU_GPU_CV`, `VDD_SOC`):

```bash
# inside the container (scripts/jetson/ros.sh shell)
python3 harness/power_logger.py --out logs/power_smoke_X/idle   --source sysfs --duration 300
stress-ng --cpu 6 --timeout 300s & python3 harness/power_logger.py --out logs/power_smoke_X/stress --source sysfs --duration 300
python3 scripts/plot_power_smoke.py logs/power_smoke_X/idle/power.csv logs/power_smoke_X/stress/power.csv --out docs/figures/power_smoke.png
```

Results (2026-11-29, 15W mode, board otherwise idle):

| phase | rows | median dt (ms) | achieved rate (Hz) | mean VDD_IN (mW) | sd (mW) |
|---|---|---|---|---|---|
| idle | 2856 | 104.7 | 9.5 | 4527 | 40 |
| stress | 2835 | 104.6 | 9.6 | 7437 | 79 |

- Rail names (sysfs labels): `VDD_IN`, `VDD_CPU_GPU_CV`, `VDD_SOC`.
- Power mode during the test: 15W (ID 0).
- Achieved rate 9.5 Hz: close enough to 10 Hz, so Block E uses `--power-source sysfs`.
- Stress minus idle: +2910 mW, clearly separated.
- Figure: [`figures/power_smoke.png`](figures/power_smoke.png)

Repeated at **7W** (same day, after the mode-switch reboot and 2 min settling; `stress-ng --cpu 4`, since only 4 cores are online):

| phase | rows | median dt (ms) | achieved rate (Hz) | mean VDD_IN (mW) | sd (mW) |
|---|---|---|---|---|---|
| idle | 2851 | 104.9 | 9.5 | 4376 | 58 |
| stress | 2813 | 105.9 | 9.4 | 5374 | 27 |

Stress minus idle: +998 mW. Figure: [`figures/power_smoke_7W.png`](figures/power_smoke_7W.png). Switching modes reboots the board ([power_modes.md](power_modes.md)).

## 6b. Block E pilot (2026-11-29, 15W and 7W, `m2_office` pose 1, one run each; pilot data, not results)

Gazebo on the sim PC (WSL, software rendering), SLAM + Nav2 + planner + recorder + power logger (sysfs) on the Jetson; proposed config (`configs/nav2.yaml`, `slam_toolbox.yaml`, `common.yaml` as of 2026-11-29), 400 s sim cap.

| Run | Outcome | Coverage | Distance | Mean VDD_IN | Above idle stack | Planning cycles | Median decision | RTF |
|---|---|---|---|---|---|---|---|---|
| idle stack (`--method none`) | baseline (ended at ~3 min by the now-fixed stuck rule) | n/a | n/a | 5172 mW | n/a | n/a | n/a | 0.32 |
| `nearest` | stuck (deadlock: goal reached, frontier never cleared) | 66% | 18.7 m | 6042 mW | +870 mW | 5101 | 4.7 ms | 0.27 |
| `mrtsp` | stuck (oscillation: active goal pre-empted every ~2 s, robot jitters in place) | 80% | 21.2 m | 5517 mW | +345 mW | 69 | 16.7 ms | 0.31 |

The bare board idles at 4527 mW (Section 6), so SLAM + Nav2 with the robot still cost about +650 mW.

7W (same setup; the first attempt was invalid because the reboot renamed the WSL USB interface, see Section 4):

| Run | Outcome | Coverage | Distance | Mean VDD_IN | Above idle stack | Planning cycles | Median decision | RTF |
|---|---|---|---|---|---|---|---|---|
| idle stack (`--method none`) | baseline, full 300 s | n/a | n/a | 5048 mW | n/a | n/a | n/a | 0.32 |
| `nearest` | stuck (no motion for 60 s sim while cycling) | 70% | 15.1 m | 5398 mW | +350 mW | 2105 | 8.8 ms | 0.31 |
| `mrtsp` | stuck (no motion for 60 s sim while cycling) | 80% | 14.9 m | 5302 mW | +254 mW | 53 | 18.0 ms | 0.32 |

**Check at the new sensor rates (2026-11-29 15:38, 15W, option D, RTF ~1, composed Nav2):**

| Run | Outcome | Coverage | Distance | Mean VDD_IN | Above idle stack | Planning cycles | Median decision | RTF |
|---|---|---|---|---|---|---|---|---|
| idle stack | baseline, full 300 s | n/a | n/a | 5844 mW | n/a | n/a | n/a | 0.99 |
| `nearest` | stuck at 1.1 m: DWB "No valid trajectories ... Trajectory Hits Obstacle" (174x), "Controller patience exceeded" | 21% | 1.1 m | 5930 mW | +86 mW | 72 | 1.8 ms | 0.97 |
| `mrtsp` | stuck: same goal sent, cancelled by preemption and re-sent every ~3 s (54x) | 35% | 4.9 m | 6184 mW | +340 mW | 55 | 4.9 ms | 0.99 |

- The idle stack draws ~0.7 W more than at RTF 0.32 (SLAM and Nav2 process 3x the messages per wall second). Stack CPU on the Jetson: ~1.6-1.7 of 6 cores (Nav2 container 0.75, recorder 0.55, SLAM 0.25), so the board is not saturated.
- **USB link resets (fixed):** the first attempt at 15:13 was invalid ("Nav2 not ready after 168 s"): Windows reset the RNDIS adapter twice (System log, NDIS event 10400 "Remote NDIS Compatible Device has begun resetting", 15:13:51 and 15:15:18); the Jetson's kernel log shows no USB event, so it is the Windows driver. None at RTF 0.32 earlier. Cause: every ROS process on the Jetson gets its own copy of `/clock` and `/tf`, and at RTF ~1 that packet rate is 3x higher. Fix: Nav2 composed into one process (`harness/launch/nav2_composed.launch.py`, used by `run.py` on every machine). The check above ran with no reset.
- **The two planner rows above are not valid (found 16:20).** Composed Nav2 passed the TurtleBot 4 launch's scan remaps only to the loaded servers, not to the costmap nodes they create, so both costmaps subscribed to `/local_costmap/scan` and `/global_costmap/scan`, which nothing publishes: **no lidar in the costmaps**. The same 21% / 1.1 m `nearest` run happened on the PC with composed Nav2, so it was not the Jetson. Fixed in `configs/nav2.yaml` (`topic: /scan`, absolute, same topic as the remap gave); verified in a live run (`/scan` subscribers: slam_toolbox, global_costmap, local_costmap; `nearest` pose 1 then drove 11.3 m to 70%). Every composed run before the fix is set aside (`logs/_set_aside_composed_noscan_20261129/` on the sim PC). The idle row stands (no planner, costmaps not involved in the power reading's validity, but it must be repeated with the fixed stack anyway for a matching session). The Block E check is to be repeated.

**Repeat with the fixed stack (2026-11-29 18:59, 15W, option D, composed Nav2 with `/scan`):**

| Run | Outcome | Coverage | Distance | Mean VDD_IN | Above idle stack | Planning cycles | Median decision | RTF |
|---|---|---|---|---|---|---|---|---|
| idle stack | baseline, full 300 s | n/a | n/a | 5883 mW | n/a | n/a | n/a | 0.99 |
| `nearest` | stuck (no motion 60 s) | 78% | 14.8 m | 6354 mW | +471 mW | 871 | 4.9 ms | 0.99 |
| `mrtsp` | stuck (no motion 60 s) | 82% | 30.0 m | 6236 mW | +353 mW | 60 | 10.9 ms | 0.99 |

Same pose on the sim PC in Block P: `nearest` 79% / 20.2 m, `mrtsp` 80% / 22.3 m, so the Jetson split now behaves like the PC. No USB adapter reset during the check. Median decision times are close to the PC's Block P medians (nearest 4.9 vs 4.1 ms, mrtsp 10.9 vs 12.6 ms; one run each, so within noise). Next for Block E: rebuild the image with roadmap's dependencies (`docker/jetson/Dockerfile`), build roadmap-explorer in the container, then the 7W/15W sessions.

mrtsp oscillation check (2026-11-29): the package's own `config/params.yaml` uses `map_processing_rate_hz: 1.0` (same as ours, from `replan_period_s`) with `goal_preemption_enabled: true` and `goal_preemption_min_interval_s: 2.0`, which matches the ~2 s goal switching. The oscillation is the authors' default behaviour, not an artefact of our replanning rate; no config change.

Reading (n = 1 per cell, not a result): 7W costs less above the idle stack for both planners (nearest +870 -> +350 mW, mrtsp +345 -> +254 mW), and decisions take about twice as long (nearest 4.7 -> 8.8 ms) but stay far below the 1 s replanning period. **No run reached 95% coverage at either mode.** The preregistration (Section 5) already handles censored runs: `d_95` is replaced by total distance and the pair is flagged. But if most runs are censored, that comparison measures how far a planner drives before it gets stuck, not how efficiently it explores. Whether to add a lower threshold (e.g. `d_60`) is a team decision (preregistration Section 9).

## 7. ARiADNE on the Jetson (Module 7 Step B)

Measured in the container (CPU torch 2.14.1; the benchmark script was removed with the ARiADNE code), policy forward pass on synthetic graphs, median (p95) ms:

| Mode | threads | load | 100 nodes | 300 nodes | 1000 nodes | peak RSS |
|---|---|---|---|---|---|---|
| 15W | 6 | 0.36 s | 30 (41) | 57 (60) | 243 (253) | 350 MB |
| 7W | 4 | 0.54 s | 46 (48) | 91 (100) | 452 (518) | 351 MB |

Details in [ariadne_log.md](ariadne_log.md).
