# UARC Architecture

## 1. Design principle
The research question (proposal §2): *how much high-level software can be reused across
ground and aerial platforms, and what overhead does the abstraction add?* The architecture
therefore draws one hard boundary:

* **Above the boundary (shared):** perception, mission logic, navigation geometry, the
  capability model and the message contracts. No code here knows which vehicle it runs on.
* **Below the boundary (platform adapters):** translation of high-level goals into what the
  vehicle can safely execute. The rover produces wheel velocities; the drone produces PX4
  offboard position setpoints. **PX4 keeps all low-level flight control.** UARC never sends
  motor or attitude commands to the drone, and never sends wheel commands to it either.

## 2. Contracts (uarc_interfaces)
| Topic / service | Type | Direction |
|---|---|---|
| `/uarc/capabilities` (transient-local) | `VehicleCapabilities` | adapter → core |
| `/uarc/robot_state` (10 Hz) | `RobotState` (ENU) | adapter → core |
| `/uarc/motion_goal` | `MotionGoal` HOLD/GOTO/TAKEOFF/LAND/STOP | core → adapter |
| `/uarc/detections` | `DetectionArray` (stamp = image stamp) | perception → core |
| `/uarc/mission_status` | `std_msgs/String` (JSON) | core → tools |
| `/uarc/set_mission` | `SetMission` (waypoints, target label, altitude) | user → core |
| `/uarc/abort` | `std_srvs/Trigger` | user → core |

Frame convention in the shared layer: **ENU, metres, radians**. NED conversion happens only in
the drone adapter, using shared helpers in `uarc_navigation.geometry`.

## 3. Control modes (shared `mode_manager`)
```
 keyboard_teleop / joy_teleop ──/uarc/teleop/velocity, /uarc/teleop/goal──┐
 (wired USB gamepad on the robot, or a laptop over WiFi)                  ▼
 mission_manager (AI/autonomy) ──/uarc/mission_goal──►  mode_manager  ──/uarc/motion_goal──►  adapter
 e-stop button ──/uarc/estop──►        /uarc/set_control_mode (srv)    ──/uarc/velocity_cmd──► (rover|drone)
```
| Mode | Who drives | Rover | Drone |
|---|---|---|---|
| HOLD (default at launch) | nobody | stop | hover / stay on ground |
| MANUAL | human (velocity in body frame: forward/strafe/up/yaw) | Twist, strafe ignored (non-holonomic), **collision guard stays on** (no forward motion when < 0.3 m clearance) | PX4 offboard **velocity** setpoints, PX4 still stabilises. Teleop TAKEOFF/LAND |
| AUTONOMOUS | mission manager + perception (AI) | go-to-goal + avoidance | PX4 offboard position setpoints |
| E-STOP | nobody (latched) | immediate stop | **LAND**. Cutting motors in the air would be a crash |

**Command sources and priority:** `E-STOP (any source) > LOCAL operator > REMOTE operator > AUTONOMOUS`.
* Topics: `/uarc/teleop/local/{velocity,goal}` and `/uarc/teleop/remote/{velocity,goal}`. The legacy `/uarc/teleop/*` is treated as local.
* **Operator override:** a non-zero LOCAL input during AUTONOMOUS switches to MANUAL(local) immediately.
  REMOTE input does not override (parameter `remote_override`, default false).
* LOCAL takes control from REMOTE on its first non-zero input. REMOTE is ignored while LOCAL is the
  active, connected channel.
* While the LOCAL operator is connected (fresh heartbeat), REMOTE requests for MANUAL/AUTONOMOUS
  are rejected in every mode. HOLD and E-STOP are accepted from anyone.
* `/uarc/control_mode` reports `mode`, `source`, `active_source`, `teleop_link_ok` and `reason`.
* The remote link can be degraded with `uarc_benchmarks net_emulator` (delay, jitter, loss, outage).

Rules: entering MANUAL first sends HOLD, so an autonomous goal never keeps running. Leaving
MANUAL sends zero velocity. The mission **pauses** (keeps its state) outside AUTONOMOUS and
**resumes** when AUTONOMOUS returns. E-STOP can only be left through HOLD (a deliberate reset).
**Teleop link watchdog:** teleop publishes a 10 Hz heartbeat. If it is stale for more than
0.5 s (WiFi lost, process killed), the robot gets zero velocity plus HOLD while staying in MANUAL
(`teleop_link_ok=false`). The adapters also zero any velocity command older than 0.5 s
(defence in depth).

**Wired vs wireless is a transport choice, not a mode:**
* Wired: USB gamepad on the onboard computer (`joy_node` + `joy_teleop`), Ethernet tether, or serial.
* WiFi: teleop runs on the laptop. ROS 2 DDS (same `ROS_DOMAIN_ID`) or rmw_zenoh for lossy links.
* RC radio: for the drone the receiver connects **directly to the flight controller**. PX4's
  RC override always beats offboard. This is the primary safety link on real flights.
  For the rover, an RC receiver goes to a microcontroller that publishes `/uarc/teleop/*` or `/uarc/estop`.
* Telemetry radio (SiK/MAVLink) gives QGroundControl monitoring.

## 4. Safety and state transitions
* `uarc_hardware.capabilities.validate_goal` checks every goal against the vehicle
  capabilities: a GOTO for the drone is rejected unless it is airborne, altitude is clamped to
  [min, max]; the rover ignores altitude and treats TAKEOFF as a no-op and LAND as STOP;
  speeds are clamped; NaN/inf targets are rejected.
* Mission FSM (`uarc_core.mission_logic`): `IDLE → PREPARE → NAVIGATE → FINISH → DONE`,
  with `ABORTED` on fault, timeout or `/uarc/abort`. Abort sends STOP (ground) or LAND (air).
  PREPARE means "become ready": TAKEOFF to cruise altitude for flying platforms, and
  wait-for-ready for ground platforms.
* Rover adapter: stops if odometry is stale (>0.5 s); rotates in place when an obstacle is
  closer than 0.55 m ahead; slows down and steers away below 1.3 m.
* Drone adapter: streams setpoints ~1 s before requesting OFFBOARD and ARM (PX4 requirement);
  setpoints are rate-limited towards the target at the allowed speed; landing uses PX4
  `NAV_LAND`. Everything is simulation-only until a hardware safety review is done.

## 5. Rover adapter
`/uarc/motion_goal` → `DiffDriveGotoController` → `/cmd_vel` (Twist) → ros_gz_bridge → Gazebo
DiffDrive. `/odom`, `/ground_truth/odom`, `/scan` and `/imu` come back through the bridge.

* **Avoidance ("free corridor"):** LiDAR points are transformed into the drive-axle frame. For
  each candidate heading (every 5°) the controller checks a corridor as wide as the robot
  (±0.30 m) and up to 1.4 m long. It takes the free heading closest to the goal bearing,
  with hysteresis. If something is closer than 0.25 m in front of the bumper, or the heading
  error is above 0.8 rad, it rotates in place. An earlier 3-sector version clipped obstacle
  corners in simulation, and the 2026-11-17 tests replaced it (see SETUP_LOG).
* **Localization (simulation assumption):** by default the adapter navigates on Gazebo
  ground truth (`/ground_truth/odom`, OdometryPublisher system). Wheel odometry (`/odom`)
  stays available (`localization:=wheel_odom`). It drifts as soon as the wheels slip, which
  happened when the old controller touched obstacles. On hardware this will be replaced by
  wheel and IMU fusion (for example robot_localization EKF).
* The model origin sits at the drive-axle centre, so the DiffDrive kinematics and the odometry
  agree.

## 6. Drone adapter
`/uarc/motion_goal` → offboard state handling → `/fmu/in/offboard_control_mode`,
`/fmu/in/trajectory_setpoint`, `/fmu/in/vehicle_command` → uXRCE-DDS client inside PX4 SITL
↔ MicroXRCEAgent (UDP 8888). Telemetry comes from `/fmu/out/vehicle_status_v1`,
`/fmu/out/vehicle_local_position_v1` and `/fmu/out/vehicle_land_detected`. PX4 ≥1.16 adds
message-version suffixes; the adapter subscribes to both the plain and `_v1` names.

## 7. Perception
`perception_node` subscribes to an image topic, limits the rate (10 Hz) and the resolution
(≤640 px wide), runs a backend and publishes detections with the **source image stamp** and the
detector time, so latency can be measured. Backends:
* `color`: HSV detector for the red target. Deterministic, CPU-only, no downloads. This is
  the baseline workload.
* `yolo` (optional): nano YOLO model from a local file only (no automatic download). Uses CUDA
  when PyTorch reports it, otherwise CPU. If it fails to load, the node falls back to `color`.

Perception runs independently of motion and flight control. If it fails, the vehicle keeps
moving safely.

## 8. Reuse metric
`scripts/compute_reuse.py` counts SLOC (no blanks, comments or docstrings) of
student-authored application code: shared packages versus `uarc_rover` and `uarc_drone`. It
excludes PX4, px4_msgs, Gazebo, tests, launch/config/model files and the measurement tools,
as the proposal specifies.
