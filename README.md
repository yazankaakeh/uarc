# UARC — Universal AI Robotic Controller

**Design and Evaluation of a Reconfigurable Embedded AI Architecture for Ground and Aerial Robotic Platforms**
ARI5007 Embedded AI · Bahçeşehir University · Fall 2026–2027

UARC reuses one AI perception + mission layer across a ground rover and a PX4 quadrotor.
Reconfiguration means **software portability through well-defined interfaces**; it does not
mean a wheeled robot becomes an aircraft by swapping motors. Each platform keeps its own
low-level control and safety: the rover uses differential-drive commands, the drone hands all
stabilisation to PX4.

```
          ┌──────────────────── shared (platform-agnostic) ────────────────────┐
 camera → │ uarc_perception ──/uarc/detections──► uarc_core (mission FSM)     │
          │                                         │ /uarc/motion_goal         │
          │ uarc_navigation (geometry, waypoints)   ▼        ▲ /uarc/robot_state│
          │ uarc_hardware (adapter base, capability model, goal validation)    │
          └────────────────────────────┬───────────────────────────────────────┘
                     ┌─────────────────┴──────────────────┐
              uarc_rover (diff-drive)               uarc_drone (PX4 offboard)
              /cmd_vel /odom /scan                  /fmu/in/* /fmu/out/* (uXRCE-DDS)
                     │ ros_gz_bridge                      │ MicroXRCEAgent v2.4.3
              Gazebo Harmonic (rover world)         PX4 v1.17.0 SITL + Gazebo (x500)
```

## Stack (pinned, verified 2026-11-17)
| Component | Version |
|---|---|
| Host | Windows 11 Pro 26H2 (build 26300), WSL 3.0.5, WSLg 1.0.79 |
| Linux | Ubuntu 24.04.5 LTS (WSL distro `Ubuntu-24.04`) |
| ROS 2 | Jazzy Jalisco (Tier 1 on 24.04) |
| Simulator | Gazebo Harmonic (recommended for Jazzy) via `ros-jazzy-ros-gz` |
| Autopilot | PX4 v1.17.0 SITL, `px4_msgs` branch `release/1.17` |
| DDS bridge | Micro XRCE-DDS Agent v2.4.3 (PX4 docs: tag for Jazzy) |
| AI | Python 3.12, OpenCV, PyTorch (venv), optional YOLO nano |

## Repository layout
```
setup/     install + verification scripts (Windows .ps1 and Ubuntu .sh), run in order: see docs/INSTALLATION.md
scripts/   run_rover_sim.sh, run_drone_sim.sh, stop_all.sh, run_benchmarks.sh, compute_reuse.py, summarize_results.py
src/       ROS 2 packages (uarc_*); px4_msgs is cloned into src/external by setup/setup_workspace.sh
docs/      INSTALLATION, ARCHITECTURE, SIMULATION, TROUBLESHOOTING, EXPERIMENTS, SETUP_LOG, VERIFICATION
results/   measured SIMULATION results (CSV + metadata.json + SUMMARY.md)
```

## Quick start
```bash
source /opt/ros/jazzy/setup.bash && source ~/uarc_ws/install/setup.bash
~/uarc_ws/scripts/run_rover_sim.sh headless:=false mission:=true   # rover demo mission
~/uarc_ws/scripts/run_drone_sim.sh gui mission                     # PX4 drone demo mission
```
See `docs/` for installation, architecture, simulation, troubleshooting and experiments.

## Packages
| Package | Role | Shared? |
|---|---|---|
| `uarc_interfaces` | RobotState, MotionGoal, Detection(Array), VehicleCapabilities, SetMission | shared |
| `uarc_core` | Mission state machine + mission manager node | shared |
| `uarc_hardware` | Adapter base class (HAL), capability model, goal validation | shared |
| `uarc_navigation` | Frames (ENU/NED), waypoint tracking, obstacle sectors | shared |
| `uarc_perception` | Camera → detections (color baseline, optional YOLO) | shared |
| `uarc_rover` | Diff-drive go-to-goal + obstacle avoidance adapter | rover |
| `uarc_drone` | PX4 offboard adapter (position setpoints, arm/land) | drone |
| `uarc_simulation` | Rover model, test world, bridge config | sim assets |
| `uarc_bringup` | Launch files + mission/perception configs | glue |
| `uarc_benchmarks` | Latency, resources, RTF, task metrics → CSV | tools |

All results in this repository are **simulation** results unless stated otherwise.
