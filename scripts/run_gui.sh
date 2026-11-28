#!/usr/bin/env bash
# UARC Control Center (browser UI). Open http://localhost:8080 on Windows after starting.
set +u; source /opt/ros/jazzy/setup.bash; source ~/px4_ros_uxrce_dds_ws/install/setup.bash 2>/dev/null; source ~/uarc_ws/install/setup.bash; set -u
pkill -9 -f 'python3 .*scripts/uarc_gui.py' 2>/dev/null; sleep 1   # (the UI ignores SIGTERM while serving)
exec python3 ~/uarc_ws/scripts/uarc_gui.py
