#!/usr/bin/env bash
# Start MicroXRCEAgent + PX4 SITL (Gazebo Harmonic, x500) in the background, then the UARC drone stack.
# Usage: run_drone_sim.sh [gui|headless] [mission|nomission] [gz_x500|gz_x500_mono_cam|gz_x500_mono_cam_down]
#   env UARC_BACKEND=color|yolo  UARC_YOLO=<weights>  (perception backend for the camera variants)
# PX4 shell commands can be sent while running:  echo "commander status" > ~/uarc_ws/log/px4_shell.fifo
set -euo pipefail
bash "$(dirname "$(readlink -f "$0")")/stop_all.sh" > /dev/null 2>&1 || true
MODE="${1:-gui}"; MISSION="${2:-nomission}"; VEHICLE="${3:-gz_x500}"   # gz_x500 | gz_x500_mono_cam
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
PX4_GZ_MODEL_POSE="0,0,0,0,0,0" make px4_sitl "$VEHICLE" < "$FIFO" > "$LOGD/px4.log" 2>&1 & PX4_PID=$!
echo "[UARC] waiting for PX4 topics on ROS 2 (logs: $LOGD)"
for i in $(seq 1 90); do ros2 topic list 2>/dev/null | grep -q '/fmu/out/vehicle_status' && break; sleep 2; done
ros2 topic list | grep -q '/fmu/out/vehicle_status' || { echo "[FAIL] no /fmu topics after 180s"; tail -30 "$LOGD/px4.log"; exit 1; }
echo "[UARC] PX4 <-> ROS 2 bridge OK"
# SIMULATION ONLY: no QGroundControl is connected in headless runs, so PX4 v1.17 refuses to arm
# ("Preflight Fail: No connection to the GCS"). Disable the datalink-loss failsafe for SITL.
# Never copy this to a real vehicle. Alternative: run QGroundControl on Windows (UDP 14550).
echo "param set NAV_DLL_ACT 0" > "$FIFO"
if [[ "$VEHICLE" == *mono_cam_down ]]; then
  # downward camera: copy the rover arena (walls, obstacles, red target) into PX4's world so both
  # robots work in the same arena; the scenario engine (GUI, benchmarks) then targets this world
  export UARC_GZ_WORLD=default
  python3 -m uarc_simulation.scenario spawn-defaults
elif [[ "$VEHICLE" == *mono_cam* ]]; then
  # same red target as the rover world, spawned into PX4's default world (1 m cube, visible from the air)
  SDF='<sdf version="1.9"><model name="red_target"><static>true</static><pose>6.5 4.5 0.5 0 0 0</pose><link name="l"><visual name="v"><geometry><box><size>1 1 1</size></box></geometry><material><ambient>0.9 0.05 0.05 1</ambient><diffuse>0.9 0.05 0.05 1</diffuse></material></visual><collision name="c"><geometry><box><size>1 1 1</size></box></geometry></collision></link></model></sdf>'
  gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
    --timeout 3000 --req "sdf: '$SDF'" > /dev/null && echo "[UARC] red_target spawned at (6.5, 4.5)"
fi
ros2 launch uarc_bringup drone_sim.launch.py mission:=$([[ "$MISSION" == "mission" ]] && echo true || echo false) \
  perception:=$([[ "$VEHICLE" == *mono_cam* ]] && echo true || echo false) cam_model:="${VEHICLE#gz_}" \
  backend:="${UARC_BACKEND:-color}" yolo_weights:="${UARC_YOLO:-$HOME/uarc_ws/models/yolo11n.pt}"
