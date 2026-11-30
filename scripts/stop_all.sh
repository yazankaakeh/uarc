#!/usr/bin/env bash
# Stop every UARC / Gazebo / PX4 process, including orphans left when a terminal tab is closed.
P="ros2 launch uarc_bringup|gz sim|parameter_bridge|rover_adapter|drone_adapter|mission_manager|mode_manager|perception_node|keyboard_teleop|joy_teleop|net_emulator|control_latency|uarc_benchmarks|MicroXRCEAgent|target_mapper|map_pose|slam_toolbox|static_transform_publisher|value_mission|lidar_mapper"   # (never match run_*_sim.sh: they call this script themselves)
pkill -f "$P"; pkill -x px4; sleep 2
pkill -9 -f "$P"; pkill -9 -x px4
# stale PX4 SITL lock/socket files make the next start fail with "gz_bridge: Task already running"
pgrep -x px4 > /dev/null || rm -f /tmp/px4-sock-* /tmp/px4_lock-*
echo "[UARC] stopped all simulation processes"
