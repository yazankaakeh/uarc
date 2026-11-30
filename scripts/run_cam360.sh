#!/usr/bin/env bash
# 360-degree camera experiment, done properly:
#  1 dataset from the 4-camera rig (same 10 training worlds), 2 train a YOLO for that rig,
#  3 value missions on the 10 unseen worlds with 4 cameras, and 3 + 3 runs (1 cam / 4 cams)
#    with the resource monitor, for the compute cost.
set -uo pipefail
S="$(dirname "$(readlink -f "$0")")"
set +u; source /opt/ros/jazzy/setup.bash; source ~/uarc_ws/install/setup.bash; set -u
TS=$(date +%Y%m%d_%H%M%S); LOGD=~/uarc_ws/log/cam360_$TS; mkdir -p "$LOGD"
R=~/uarc_ws/results; mkdir -p $R/value_mission
wait_state() { local i; for i in $(seq 1 ${1:-60}); do timeout 3 ros2 topic echo --once /uarc/robot_state > /dev/null 2>&1 && return 0; sleep 2; done; return 1; }
start() { bash "$S/stop_all.sh" > /dev/null 2>&1; setsid bash "$S/run_rover_sim.sh" headless:=true "$@" > "$LOGD/sim_$(date +%H%M%S).log" 2>&1 & SIM=$!; }
stop() { kill -INT -- -"$SIM" 2>/dev/null; sleep 3; bash "$S/stop_all.sh" > /dev/null 2>&1; }

if [ ! -f ~/uarc_ws/models/shapes360_yolo11n.pt ]; then
  echo "[360] dataset"; start cameras:=4
  wait_state 90 && sleep 5 && ros2 run uarc_benchmarks scene_eval --ros-args -p mode:=dataset -p rig360:=true \
    -p tag:="r360_$TS" -p seeds:="[1,2,3,4,5,6,7,8,9,10]" -p out:="$HOME/uarc_ws/datasets/shapes360" -p turns:=0.5
  stop
  echo "[360] train"
  ~/uarc_ws/.venv/bin/python "$S/train_yolo.py" --data ~/uarc_ws/datasets/shapes360 --names cube,cylinder,sphere \
    --split seed --val_seeds 3,8 --model_name shapes360_yolo11n.pt --epochs 60 --imgsz 320
fi

run() {  # seed cams monitor(0|1) weights
  local seed=$1 cams=$2 mon=$3 w=$4 tag="vm_value_c${2}_s${1}"; [ "$mon" == 1 ] && tag="${tag}_mon"
  start backend:=yolo yolo_weights:=$w cameras:=$cams
  wait_state 90 || { echo "[360] sim did not come up ($tag)"; stop; return; }
  sleep 8
  python3 -m uarc_simulation.scenario random --seed "$seed" --obstacles 4 --targets 4 > /dev/null
  cp ~/uarc_ws/log/scenario.json $R/value_mission/${tag}_scenario.json
  ros2 run uarc_benchmarks localization_error --ros-args -p tag:="$tag" -p max_s:=400.0 -p stop_on_mission:=false > /dev/null 2>&1 & E=$!
  [ "$mon" == 1 ] && { ros2 run uarc_benchmarks resource_monitor --ros-args -p duration_s:=150.0 -p tag:="cam${cams}_${seed}_$TS" > /dev/null 2>&1 & M=$!; }
  timeout 300 ros2 run uarc_core value_mission --ros-args -p planner:=value -p budget_s:=150.0 -p tag:="$tag" 2>&1 | grep 'done:'
  kill $E 2>/dev/null; [ "$mon" == 1 ] && wait $M 2>/dev/null
  stop
}
for sd in 201 202 203 204 205 206 207 208 209 210; do echo "[360] value seed $sd"; run $sd 4 0 ~/uarc_ws/models/shapes360_yolo11n.pt; done
[ "${SKIP_COMPUTE:-0}" == 1 ] || for sd in 201 202 203; do echo "[360] compute seed $sd"; run $sd 1 1 ~/uarc_ws/models/shapes_yolo11n.pt; run $sd 4 1 ~/uarc_ws/models/shapes360_yolo11n.pt; done
python3 "$S/score_value.py"; python3 "$S/summarize_results.py" > /dev/null
echo CAM360_FINISHED
