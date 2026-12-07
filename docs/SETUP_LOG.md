# UARC setup log (2026-11-17, laptop `desktop-c57rndd`)

## Phase 1 — host audit (measured)
| Item | Value |
|---|---|
| Windows | 11 Pro, build 26300 (26H2) |
| CPU | Intel i7-13650HX, 14 cores / 20 logical |
| RAM | 63.7 GB |
| GPU | **NVIDIA GeForce RTX 3050 6GB Laptop GPU** (6144 MiB). Not a 3050 Ti/4 GB. Driver 581.86 (Windows) |
| iGPU | Intel UHD Graphics |
| Disk C: | 211 GB free of 953 GB |
| Virtualization | Hypervisor present (WSL2 working) |
| WSL | 3.0.5, kernel 6.18.58.1, WSLg 1.0.79 |
| Existing distros | `Ubuntu` = **Ubuntu 26.04.1** (left untouched), `docker-desktop` |
| Existing ROS/Gazebo/PX4 | none |

## Decisions
* Ubuntu 26.04 is Tier 1 only for ROS 2 Lyrical/Gazebo Jetty. PX4 (px4_msgs CI) targets Jazzy
  on 24.04. The proposal fixes 24.04 + Jazzy + Harmonic, so a **separate `Ubuntu-24.04` distro** was
  created and the 26.04 distro was not modified.
* Pins: PX4 v1.17.0 (latest stable), px4_msgs `release/1.17`, Micro XRCE-DDS Agent v2.4.3.
  The PX4 docs give v2.4.3 as the agent tag for Jazzy, and PX4's client is v2.x.
* `.wslconfig`: 32 GB / 12 CPUs / 16 GB swap / guiApplications=true (there was no file before).
* Temporary passwordless sudo for unattended install (`/etc/sudoers.d/90-uarc-setup-temp`).
  It must be removed with `setup/finalize_security.sh`.

## Issues encountered and fixes
| # | Issue | Fix |
|---|---|---|
| 1 | `wsl --install Ubuntu-24.04` hung for more than 10 min with no output | Imported the official `ubuntu-24.04.5-wsl-amd64.wsl` image with `wsl --import`. SHA256 `bb415d82…6039e` matches releases.ubuntu.com |
| 2 | Slow network (about 0.5 MB/s) | Installs chained unattended; total about 1.5 h |
| 3 | Rover adapter published zero `/cmd_vel` constantly while idle, which blocked manual teleop | Sends 5 zero commands after stopping, then stays silent |
| 4 | First rover mission reported "success" while the **real** Gazebo pose was (-2.95, 3.16) and the odometry said (5.34, 3.24). Wheel odometry had drifted after the robot clipped obstacles | Model origin moved to the drive axle. Added `/ground_truth/odom` (OdometryPublisher) and navigate on it in simulation. Replaced the 3-sector avoidance with a footprint-aware free-corridor planner. Success is now checked against the Gazebo world pose |
| 5 | Rover got wedged on an obstacle corner (3-sector controller did not account for robot width) | Same as #4. Checked with a 2D test and then in Gazebo |
| 6 | Command-latency metric ignored rotation (inflated to 2.3 s) and state was only sampled at 10 Hz | Rotation counts as a response. Status changes are published immediately. Dev results moved to `results_dev/` and not reported |
| 7 | PX4 submodule clone failed: `Could not resolve host: github.com` (transient WSL DNS) | `install_px4.sh` retries submodules and falls back to full-depth fetch |
| 8 | PX4 `Tools/setup/ubuntu.sh` pip-installed **numpy 2.5.5 / pandas 3.1** into `~/.local`, which broke ROS's OpenCV and cv_bridge (`numpy.core.multiarray failed to import`) | Pinned `numpy<2` (1.26.4) and `pandas<2.3` (2.2.3) in `~/.local`. cv2 4.6.0 and cv_bridge verified OK. Fix added to `install_px4.sh` |
| 9 | 3 PX4 submodules (heatshrink, monocypher, tflite_micro) had objects but an empty work tree, so the build failed | `git reset --hard` inside empty submodules. Added to `install_px4.sh` |

| 10 | `run_drone_sim.sh` started PX4 with stdin=/dev/null. The `pxh>` shell spun and wrote **1.8 GB of log in about 3 min** | PX4 stdin is now a FIFO held open by `sleep infinity` (`~/uarc_ws/log/px4_shell.fifo`, which also accepts shell commands). Logs deleted and verified about 7 KB |
| 11 | PX4 refused to arm: `Preflight Fail: No connection to the GCS` (no QGroundControl in headless SITL) | SITL only: `param set NAV_DLL_ACT 0`, sent automatically by `run_drone_sim.sh`. Never apply this to hardware. The alternative is QGroundControl on Windows |
| 12 | Shared mission re-sent TAKEOFF every 0.1 s (mm-level position jitter looked like a new goal), and the drone adapter restarted its arming countdown each time, so it never armed | Takeoff xy is latched once in the mission FSM. Repeated TAKEOFF in OFFBOARD only updates altitude. Unit test added |
| 13 | Drone landed 0.64 m from the last waypoint (LAND sent while moving at about 1.5 m/s) | Flying platforms hold over the last waypoint until speed < 0.2 m/s, then LAND. Error now 0.18–0.23 m |
| 14 | Mission logger accepted a latched "DONE" from the previous run (2 bogus rover rows) | Rows deleted. The logger now only accepts the end of a mission whose `t_start` it saw running. Trial script waits for the old processes to exit |
| 17 | `sync.sh` copied a stale source tree over the repo and silently reverted the strict local>remote priority rule (GitHub commit 1 had the old rule) | Retired `sync.sh` and the stale copy. The repo `~/uarc_ws` is the single source of truth, updated via `deploy.sh` bundles with md5 checks. Fixed in commit 2 |
| 18 | Quick override/E-STOP checks ran while **orphaned nodes** from a closed GUI session (old code) were still alive | Results discarded (`results_dev/`). `scripts/stop_all.sh` now runs automatically at the start of `run_rover_sim.sh` / `run_drone_sim.sh` |
| 19 | Remote-link sweep: `kill $!` stops the `ros2 run` wrapper but not the node, so a 0 ms emulator kept forwarding during the 50 ms configuration (impossible 2.4 ms result) | `pkill -f uarc_benchmarks/net_emulator` between configurations, plus an assertion that exactly one emulator is running. Contaminated CSVs moved to `results_dev/` and the sweep was re-run |
| 20 | `pkill` returning 1 aborted `run_benchmarks.sh` under `set -e` | `|| true` |
| 21 | `stop_all.sh` matched `run_drone_sim` and killed the script that called it | Pattern no longer matches the run scripts |
| 22 | Keyboard teleop: arrow keys split across reads in Windows Terminal (`unknown key 'b'`), and commands were only sent with the 10 Hz heartbeat | Escape-sequence state machine. Arrows set speeds directly. Commands are sent immediately on key press. Arabic layout accepted |
| 23 | PX4 SITL refused to start (`gz_bridge: Task already running`) after a killed run | Stale `/tmp/px4-sock-*`, `/tmp/px4_lock-*`. Removed by `stop_all.sh` when no px4 is running |
| 16 | Switching AUTONOMOUS → MANUAL left the mission's GOTO active in the adapter, so the robot kept driving | Entering MANUAL now sends HOLD first. Unit test added |
| 15 | Gazebo sensors render on **llvmpipe (CPU)** by default in WSL (gz about 256% CPU, GPU 0%) | Documented trade-off: `GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` → gz about 65% CPU, GPU 10%, but camera 2.6 Hz instead of 7.5 Hz. Default kept as software rendering |

## Verified results (evidence, not just exit codes)
| Check | Result | Evidence |
|---|---|---|
| ROS 2 Jazzy | PASS | `ros-jazzy-desktop 0.11.0-1noble.20261105`. C++ talker → Python listener: 4 messages received |
| Gazebo Harmonic | PASS | `Gazebo Sim 8.15.0`. Headless `shapes.sdf` 3000 iterations, rc=0, 5.2 s wall |
| Rover sensor topics | PASS | `/scan` 9.7 Hz, `/odom` 27.5 Hz, `/camera/image_raw` 14.2 Hz (640×480), `/imu` 99.7 Hz, `/clock` |
| Rover manual ROS 2 command | PASS | `/cmd_vel` 0.3 m/s × 4 s → +1.198 m (odom). 0.5 rad/s × 3 s → 1.55 rad. Gazebo world pose agrees (+0.93 m in 3 s run) |
| Rover autonomous mission | PASS | 2/2 waypoints, red target detected at t=7.0 s, mission 18.1 s sim time. Final Gazebo world pose (5.39, 3.22) vs goal (5.5, 3.5) |
| PX4 SITL build | PASS | `v1.17.0`, `build/px4_sitl_default/bin/px4`. Gazebo model `x500_0` spawned in the `default` world |
| XRCE-DDS Agent | PASS | v2.4.3, `MicroXRCEAgent udp4 -p 8888`. 67 `/fmu/*` topics in ROS 2 |
| PX4 sensors / state over the bridge | PASS | `sensor_combined` 100 Hz, `vehicle_local_position_v1` 50 Hz, `vehicle_status_v1` 2 Hz. EKF `xy_valid/z_valid` true |
| Arming prerequisites | PASS (after #11) | `commander check` → `Preflight check: OK`, `Ready for takeoff!` |
| Takeoff / hover (UARC TAKEOFF) | PASS | armed, nav_state 14 (OFFBOARD), hover 2.50 ± 0.02 m |
| GOTO + frame conversion | PASS | UARC ENU (2.02, 1.02, 2.50) vs Gazebo world (2.02, 0.98, 2.55) |
| Landing | PASS | nav_state 18 (AUTO_LAND) → landed → auto-disarm |
| Drone shared mission | PASS 4/4 | `missions.csv`. Landing error 0.18–0.23 m (`drone_world_check.csv`) |
| Rover shared mission | PASS 5/5 | `missions.csv`. Final world error 0.29–0.31 m (tolerance 0.35). Target recognised in every trial |
| Automated verification | 16/16 PASS | `docs/VERIFICATION.md` |
| Unit tests (shared logic) | 16/16 PASS | pytest: navigation, hardware, core, rover |

| Control modes (rover) | PASS | HOLD ignores teleop (0.00 m). MANUAL moves. Link loss → stop, `teleop_link_ok=false`. Collision guard stops at x=1.22 (front 0.32 m from obstacle). E-STOP latched (AUTONOMOUS refused until HOLD). AUTONOMOUS → MANUAL take-over stops the rover. Back to AUTONOMOUS → mission resumes, 2/2 success |
| Control modes (drone) | PASS | MANUAL: teleop TAKEOFF to 2.49 m. Forward 1 m/s along heading. Link loss → brake + hover. Yaw left 1.07 rad, then forward along the new heading (59°). Teleop LAND → disarmed |
| Unit tests | 21/21 PASS | adds 5 mode-arbiter tests |

| AI venv | PASS | torch 2.11.0+cu128, `cuda=True` on RTX 3050 6GB (5.0 GiB free), GPU matmul OK, numpy 1.26.4, ultralytics 8.4.215, cv2 4.11.0. Importable from ROS's system Python via PYTHONPATH without breaking cv_bridge |
| YOLO11n inference | PASS | `models/yolo11n.pt` (5.6 MB, sha256 0ebbc80d…44ee1, downloaded explicitly). GPU 320 px median 19.9 ms, GPU 640 px 45.1 ms, CPU 320 px 31.3 ms (300 frames each) |
| Drone camera + shared perception | PASS | `gz_x500_mono_cam`, `/drone/camera/image_raw` ~5.6 Hz (1280×960 rendered on CPU). `red_target` detected (conf 1.0). Mission 2/2, `target_found=True`, landing (5.62, 3.63) |
| Gazebo GUI (WSLg) | PASS | Opened by the user, RTF ≈ 100 %, rover driven with keyboard teleop |
| Official supervisory-control experiments | PASS | see EXPERIMENTS.md (0 violations in all 85 trials) |

## Not done / limitations
| Item | Status | Why / next step |
|---|---|---|
| YOLO detections in the test worlds | n/a | The worlds contain no COCO-class objects, so YOLO is measured as an AI **workload** (latency/resources). Target recognition uses the colour baseline |
| Wheel-odometry navigation | Works but drifts | Default navigation uses simulation ground truth. Wheel+IMU EKF needed for hardware |
| Temporary NOPASSWD sudo | REMOVED (checked 2026-12-07) | `/etc/sudoers.d/90-uarc-setup-temp` no longer exists; `sudo -n` is refused |
