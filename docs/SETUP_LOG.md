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

## Not done / limitations
| Item | Status | Why / next step |
|---|---|---|
| AI venv (PyTorch CUDA + ultralytics) | NOT TESTED | `setup_ai.sh` is ready. It downloads about 2.5 GB of wheels, about 80 min on the measured 0.5 MB/s link. Run it when the connection is better. The GPU is visible in WSL (`nvidia-smi` OK) |
| YOLO inference latency | NOT TESTED | Depends on the above plus a manually placed nano checkpoint |
| Drone target recognition | NOT TESTED | The default `x500` has no camera. Use `gz_x500_mono_cam` and bridge its image to `/drone/camera/image_raw` |
| Gazebo GUI (WSLg) | NOT TESTED interactively | Tests ran headless. `WAYLAND_DISPLAY`/`DISPLAY` are present. Open with `run_rover_sim.sh headless:=false` |
| Wheel-odometry navigation | Works but drifts | Default navigation uses simulation ground truth. Wheel+IMU EKF needed for hardware |
| Temporary NOPASSWD sudo | STILL ACTIVE | User must run `passwd`, then `setup/finalize_security.sh` |
