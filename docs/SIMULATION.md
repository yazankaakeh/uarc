# Running the simulations

Always start with:
```bash
source /opt/ros/jazzy/setup.bash && source ~/uarc_ws/install/setup.bash
```

## Rover (Gazebo Harmonic + ros_gz_bridge)
```bash
ros2 launch uarc_bringup rover_sim.launch.py                 # GUI, stack idle
ros2 launch uarc_bringup rover_sim.launch.py headless:=true  # server only (benchmarks)
ros2 launch uarc_bringup rover_sim.launch.py mission:=true   # auto-run demo mission
```
World `uarc_rover_world`: three obstacles, walls, and a red target at (6.5, 4.5). The demo
mission goes to (3.5, 0) and then (5.5, 3.5). An obstacle at (2.2, 0) blocks the direct path, and
the mission looks for `red_target`.

Manual checks:
```bash
ros2 topic list                     # /cmd_vel /odom /scan /imu /camera/image_raw /clock /uarc/*
ros2 topic hz /scan                 # ~10 Hz
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}"
ros2 topic echo /odom --field pose.pose.position --once
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# high-level goal through the UARC core contract (no mission running):
ros2 topic pub --once /uarc/motion_goal uarc_interfaces/msg/MotionGoal "{command: 1, target: {x: 3.0, y: 1.0, z: 0.0}}"
# full mission through the service:
ros2 service call /uarc/set_mission uarc_interfaces/srv/SetMission "{waypoints: [{x: 3.5, y: 0.0}, {x: 5.5, y: 3.5}], target_label: red_target}"
ros2 topic echo /uarc/mission_status
rviz2   # Fixed frame: odom; add LaserScan /scan, Image /camera/image_raw, Odometry /odom
```

## Drone (PX4 v1.17.0 SITL, x500, uXRCE-DDS)
```bash
~/uarc_ws/scripts/run_drone_sim.sh gui                # Agent + PX4 + Gazebo + UARC drone stack
~/uarc_ws/scripts/run_drone_sim.sh headless mission   # automatic takeoff -> 2 waypoints -> land
```
The script starts `MicroXRCEAgent udp4 -p 8888`, then `make px4_sitl gz_x500`. It waits until
`/fmu/out/vehicle_status*` shows up in ROS 2 and then launches `drone_sim.launch.py`.

Manual checks:
```bash
ros2 topic list | grep fmu
ros2 topic echo /fmu/out/vehicle_status_v1 --once     # arming_state, nav_state, preflight
ros2 topic echo /uarc/robot_state                     # ENU position, armed, airborne
ros2 topic pub --once /uarc/motion_goal uarc_interfaces/msg/MotionGoal "{command: 2, target: {z: 2.5}}"   # TAKEOFF
ros2 topic pub --once /uarc/motion_goal uarc_interfaces/msg/MotionGoal "{command: 1, target: {x: 2.0, y: 1.0, z: 2.5}}"
ros2 topic pub --once /uarc/motion_goal uarc_interfaces/msg/MotionGoal "{command: 3}"   # LAND
```
In the PX4 shell (`pxh>`), `commander status` and `listener vehicle_status` show the flight-controller state.

The rover and the drone use the **same** `mission_manager` and the same mission semantics.
Only the adapter differs. All flight happens in simulation.

## Control modes (both platforms)
Launch starts in **HOLD**. `mission:=true` starts in AUTONOMOUS. `initial_mode:=MANUAL` is also available.
```bash
ros2 run uarc_core keyboard_teleop          # w/s a/d j/l i/k, space=stop, t=takeoff g=land
                                             # m=MANUAL o=AUTONOMOUS h=HOLD x=E-STOP
# gamepad (wired USB or Bluetooth):  sudo apt install ros-jazzy-joy
ros2 run joy joy_node --ros-args -p autorepeat_rate:=20.0 &  ros2 run uarc_core joy_teleop
# or by service / topic:
ros2 service call /uarc/set_control_mode uarc_interfaces/srv/SetControlMode "{mode: 1, source: me}"  # 0 HOLD 1 MANUAL 2 AUTO 3 ESTOP
ros2 topic pub --once /uarc/estop std_msgs/msg/Bool "{data: true}"
ros2 topic echo /uarc/control_mode
```
Over WiFi: run the teleop on another machine on the same network with the same `ROS_DOMAIN_ID`.

## Drone with camera (shared perception)
```bash
~/uarc_ws/scripts/run_drone_sim.sh gui mission gz_x500_mono_cam   # x500 + forward camera, red target spawned at (6.5, 4.5)
ros2 topic hz /drone/camera/image_raw
ros2 topic echo /uarc/detections
```

## YOLO back-end (optional, needs setup/setup_ai.sh + models/yolo11n.pt)
```bash
ros2 launch uarc_bringup rover_sim.launch.py backend:=yolo     # uses ~/uarc_ws/.venv only for the perception node
# or standalone, choosing device / input size:
PYTHONPATH=~/uarc_ws/.venv/lib/python3.12/site-packages:$PYTHONPATH \
  ros2 run uarc_perception perception_node --ros-args -p backend:=yolo -p yolo_weights:=$HOME/uarc_ws/models/yolo11n.pt \
  -p yolo_device:=cuda:0 -p yolo_imgsz:=320
```

## Stopping
Use Ctrl-C in each terminal. If a tab was closed instead, run `~/uarc_ws/scripts/stop_all.sh`
(the run scripts also call it automatically).

## Control Center, scenarios and value missions (added after 2026-11-18)

The browser Control Center starts everything below without a terminal:
```bash
bash ~/uarc_ws/scripts/run_gui.sh        # then open http://localhost:8080
```
[RUN_GUIDE.md](RUN_GUIDE.md) describes the page. The same things from the command line:

```bash
# rover: detector, localisation and camera rig are launch arguments
ros2 launch uarc_bringup rover_sim.launch.py backend:=yolo localization:=slam cameras:=1
#   backend:=color|yolo   localization:=ground_truth|slam|wheel_odom   cameras:=1|4
# drone with the downward camera over the rover arena
~/uarc_ws/scripts/run_drone_sim.sh gui nomission gz_x500_mono_cam_down
# value mission (the simulation must be running, mode AUTONOMOUS)
ros2 run uarc_core value_mission --ros-args -p planner:=value -p budget_s:=150.0 -p platform:=rover -p adaptive:=true
#   planner:=value|nearest|expected   platform:=rover|drone   adaptive is rover-only
```
The world is edited with the scenario engine (`uarc_simulation/scenario.py`: add, remove,
random with `--seed`) or with the Scenario card of the Control Center. Rewards are cube 10,
cylinder 20 and sphere 50 points.
