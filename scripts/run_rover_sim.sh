#!/usr/bin/env bash
# Launch the rover simulation. Usage: run_rover_sim.sh [headless:=true|false] [mission:=true|false] [...]
# Stops leftover simulation processes first (two Gazebo worlds on the same topics would conflict).
bash "$(dirname "$(readlink -f "$0")")/stop_all.sh" > /dev/null 2>&1
set +u; source /opt/ros/jazzy/setup.bash; source ~/uarc_ws/install/setup.bash; set -u
python3 -m uarc_simulation.scenario reset 2>/dev/null || true   # fresh world = default objects
ros2 launch uarc_bringup rover_sim.launch.py "${@:-headless:=false}"
