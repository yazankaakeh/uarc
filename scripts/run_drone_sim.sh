#!/usr/bin/env bash
# Start MicroXRCEAgent + PX4 SITL (Gazebo Harmonic, x500) in the background, then the UARC drone stack.
# Usage: run_drone_sim.sh [gui|headless] [mission|nomission]
# PX4 shell commands can be sent while running:  echo "commander status" > ~/uarc_ws/log/px4_shell.fifo
set -euo pipefail
bash "$(dirname "$(readlink -f "$0")")/stop_all.sh" > /dev/null 2>&1 || true
MODE="${1:-gui}"; MISSION="${2:-nomission}"
LOGD="${HOME}/uarc_ws/log/drone_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$LOGD"
FIFO="${HOME}/uarc_ws/log/px4_shell.fifo"
set +u; source /opt/ros/jazzy/setup.bash; source ~/px4_ros_uxrce_dds_ws/install/setup.bash; source ~/uarc_ws/install/setup.bash; set -u
cleanup() {
  kill ${AGENT_PID:-} ${PX4_PID:-} ${HOLD_PID:-} 2>/dev/null || true
  pkill -x px4 2>/dev/null || true; pkill -f 'gz sim' 2>/dev/null || true
}
trap cleanup EXIT INT TERM
MicroXRCEAgent udp4 -p 8888 > "$LOGD/agent.log" 2>&1 & AGENT_PID=$!
# PX4's interactive shell must get a stdin that stays open but idle; /dev/null makes it spin
# and write gigabytes of "pxh>" prompts. A FIFO kept open by a sleeping writer fixes that and
# lets us inject shell commands.
rm -f "$FIFO"; mkfifo "$FIFO"
sleep infinity > "$FIFO" & HOLD_PID=$!
cd ~/PX4-Autopilot
[[ "$MODE" == "headless" ]] && export HEADLESS=1
PX4_GZ_MODEL_POSE="0,0,0,0,0,0" make px4_sitl gz_x500 < "$FIFO" > "$LOGD/px4.log" 2>&1 & PX4_PID=$!
echo "[UARC] waiting for PX4 topics on ROS 2 (logs: $LOGD)"
for i in $(seq 1 90); do ros2 topic list 2>/dev/null | grep -q '/fmu/out/vehicle_status' && break; sleep 2; done
ros2 topic list | grep -q '/fmu/out/vehicle_status' || { echo "[FAIL] no /fmu topics after 180s"; tail -30 "$LOGD/px4.log"; exit 1; }
echo "[UARC] PX4 <-> ROS 2 bridge OK"
# SIMULATION ONLY: no QGroundControl is connected in headless runs, so PX4 v1.17 refuses to arm
# ("Preflight Fail: No connection to the GCS"). Disable the datalink-loss failsafe for SITL.
# Never copy this to a real vehicle. Alternative: run QGroundControl on Windows (UDP 14550).
echo "param set NAV_DLL_ACT 0" > "$FIFO"
ros2 launch uarc_bringup drone_sim.launch.py mission:=$([[ "$MISSION" == "mission" ]] && echo true || echo false)
