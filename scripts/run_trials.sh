#!/usr/bin/env bash
# Independent repeated trials: the simulation is restarted for every mission trial, so trials do
# not share state. Results append to results/missions/missions.csv and results/control/*.csv.
# Usage:
#   run_trials.sh rover-mission [N=20]     rover demo mission (auto-start), N fresh simulations
#   run_trials.sh drone-mission [N=20]     drone demo mission (auto-start), N fresh simulations
#   run_trials.sh drone-control [N=20]     E-STOP + override trials on one headless drone sim
#   run_trials.sh detection                detection accuracy (rover, colour detector)
#   run_trials.sh dataset | train | detection-yolo | yolo-all   custom YOLO pipeline
#   run_trials.sh all [N=20]               all of the above, then summarize
set -uo pipefail
S="$(dirname "$(readlink -f "$0")")"
set +u; source /opt/ros/jazzy/setup.bash; source ~/px4_ros_uxrce_dds_ws/install/setup.bash 2>/dev/null
source ~/uarc_ws/install/setup.bash; set -u
KIND="${1:-all}"; N="${2:-20}"; TS=$(date +%Y%m%d_%H%M%S)
LOGD=~/uarc_ws/log/trials_$TS; mkdir -p "$LOGD"
SIM=""

start_sim() {   # $1 = rover|drone, rest = args
  local plat=$1; shift
  bash "$S/stop_all.sh" > /dev/null 2>&1
  setsid bash "$S/run_${plat}_sim.sh" "$@" > "$LOGD/sim_${plat}_$(date +%H%M%S).log" 2>&1 &
  SIM=$!
}
wait_state() {  local i  # wait until the adapter publishes /uarc/robot_state
  for i in $(seq 1 ${1:-60}); do
    timeout 3 ros2 topic echo --once /uarc/robot_state > /dev/null 2>&1 && return 0; sleep 2
  done; return 1
}
stop_sim() { [ -n "$SIM" ] && kill -INT -- -"$SIM" 2>/dev/null; sleep 3; bash "$S/stop_all.sh" > /dev/null 2>&1; SIM=""; }
trap 'stop_sim; exit 130' INT TERM

missions_loc() {  # $1 = slam|wheel_odom : rover missions with that localization + error log
  local loc=$1 ok=0
  for i in $(seq 1 "$N"); do
    echo "[trials] rover mission ($loc) $i/$N"
    start_sim rover headless:=true localization:=$loc
    if ! wait_state 90; then echo "[trials]   simulation did not come up (not logged)"; stop_sim; continue; fi
    sleep 5
    ros2 run uarc_benchmarks mission_logger --ros-args -p tag:="rover_${loc}_${TS}_$i" > "$LOGD/logger_${loc}_$i.log" 2>&1 & L=$!
    ros2 run uarc_benchmarks localization_error --ros-args -p tag:="${loc}_${TS}_$i" > "$LOGD/loc_${loc}_$i.log" 2>&1 & E=$!
    sleep 3
    ros2 service call /uarc/set_control_mode uarc_interfaces/srv/SetControlMode "{mode: 2, source: 'trials'}" > /dev/null
    ros2 service call /uarc/set_mission uarc_interfaces/srv/SetMission \
      "{waypoints: [{x: 3.5, y: 0.0, z: 0.0}, {x: 5.5, y: 3.5, z: 0.0}], target_label: red_target, cruise_altitude: 2.5}" > /dev/null
    for t in $(seq 1 240); do kill -0 $L 2>/dev/null || break; sleep 1; done
    if kill -0 $L 2>/dev/null; then echo "[trials]   no result within 240 s (not logged)"; kill $L 2>/dev/null
    else ok=$((ok+1)); grep -o 'mission .*success=[A-Za-z]*' "$LOGD/logger_${loc}_$i.log" | tail -1; fi
    sleep 2; kill $E 2>/dev/null
    stop_sim
  done
  echo "[trials] rover ($loc): $ok/$N trials produced a result"
}

missions() {    # $1 = rover|drone
  # order matters: run_*_sim.sh calls stop_all.sh (which kills uarc_benchmarks nodes), so the
  # logger is started only after the simulation is up, and the mission is sent after the logger.
  local plat=$1 ok=0
  for i in $(seq 1 "$N"); do
    echo "[trials] $plat mission $i/$N"
    if [ "$plat" == rover ]; then start_sim rover headless:=true
    else start_sim drone headless nomission gz_x500; fi
    if ! wait_state 90; then echo "[trials]   simulation did not come up (not logged)"; stop_sim; continue; fi
    sleep 3
    ros2 run uarc_benchmarks mission_logger --ros-args -p tag:="${plat}_trial_${TS}_$i" > "$LOGD/logger_${plat}_$i.log" 2>&1 & L=$!
    sleep 3
    ros2 service call /uarc/set_control_mode uarc_interfaces/srv/SetControlMode "{mode: 2, source: 'trials'}" > /dev/null
    ros2 service call /uarc/set_mission uarc_interfaces/srv/SetMission \
      "{waypoints: [{x: 3.5, y: 0.0, z: 0.0}, {x: 5.5, y: 3.5, z: 0.0}], target_label: red_target, cruise_altitude: 2.5}" > /dev/null
    # mission ends -> logger exits; give up after 4 min (reported as missing, never as success)
    for t in $(seq 1 240); do kill -0 $L 2>/dev/null || break; sleep 1; done
    if kill -0 $L 2>/dev/null; then echo "[trials]   no result within 240 s (not logged)"; kill $L 2>/dev/null
    else ok=$((ok+1)); grep -o 'mission .*success=[A-Za-z]*' "$LOGD/logger_${plat}_$i.log" | tail -1; fi
    stop_sim
  done
  echo "[trials] $plat: $ok/$N trials produced a result (success/failure is in missions.csv)"
}

drone_control() {
  start_sim drone headless nomission gz_x500
  wait_state 90 || { echo "[FAIL] drone sim did not come up"; stop_sim; return 1; }
  for SC in estop override; do
    ros2 run uarc_benchmarks control_latency --ros-args -p scenario:=$SC -p trials:=$N -p tag:="drone_${SC}_${TS}"
  done
  stop_sim
}

detection() {
  start_sim rover headless:=true
  wait_state 60 || { echo "[FAIL] rover sim did not come up"; stop_sim; return 1; }
  sleep 3
  ros2 run uarc_benchmarks detection_accuracy --ros-args -p tag:="color_${TS}"
  stop_sim
}

dataset() {     # auto-labelled YOLO dataset from the rover sim (3 turns per station, slower spin)
  start_sim rover headless:=true
  wait_state 60 || { echo "[FAIL] rover sim did not come up"; stop_sim; return 1; }
  sleep 3
  ros2 run uarc_benchmarks dataset_collector --ros-args -p tag:="ds_${TS}" -p turns:=4.0 -p yaw_rate:=0.3
  stop_sim
}

train_yolo() {
  ~/uarc_ws/.venv/bin/python "$S/train_yolo.py" --epochs 60 --imgsz 320
}

detection_yolo() {  # detection accuracy with the fine-tuned YOLO (GPU, 320 px)
  [ -f ~/uarc_ws/models/red_target_yolo11n.pt ] || { echo "[FAIL] train the model first (run_trials.sh train)"; return 1; }
  start_sim rover headless:=true backend:=yolo yolo_weights:=$HOME/uarc_ws/models/red_target_yolo11n.pt
  wait_state 90 || { echo "[FAIL] rover sim did not come up"; stop_sim; return 1; }
  sleep 8
  ros2 run uarc_benchmarks detection_accuracy --ros-args -p tag:="yolo_${TS}"
  stop_sim
}

SEEDS_TRAIN="[1,2,3,4,5,6,7,8,9,10]"
SEEDS_TEST="[101,102,103,104,105]"   # worlds never used for training
scene_dataset() {
  start_sim rover headless:=true
  wait_state 60 || { echo "[FAIL] rover sim did not come up"; stop_sim; return 1; }
  sleep 3
  ros2 run uarc_benchmarks scene_eval --ros-args -p mode:=dataset -p tag:="sc_${TS}" -p seeds:="$SEEDS_TRAIN"
  stop_sim
}
scene_train() {
  ~/uarc_ws/.venv/bin/python "$S/train_yolo.py" --data ~/uarc_ws/datasets/shapes --names cube,cylinder,sphere \
    --split seed --val_seeds 3,8 --model_name shapes_yolo11n.pt --epochs 60 --imgsz 320
}
scene_eval() {   # $1 = color|yolo : detection on unseen random worlds
  local be=$1 extra=""
  [ "$be" == yolo ] && extra="yolo_weights:=$HOME/uarc_ws/models/shapes_yolo11n.pt"
  start_sim rover headless:=true backend:=$be $extra
  wait_state 90 || { echo "[FAIL] rover sim did not come up"; stop_sim; return 1; }
  sleep 8
  ros2 run uarc_benchmarks scene_eval --ros-args -p mode:=detect -p tag:="scene_${be}_${TS}" -p seeds:="$SEEDS_TEST"
  stop_sim
}

SEEDS_VALUE="201 202 203 204 205 206 207 208 209 210"   # unseen worlds
value_run() {   # $1 seed  $2 planner  $3 cameras(1|4) : one value mission on a fresh simulation
  local seed=$1 pl=$2 cams=$3 pre=vm; [ "${ADAPT:-false}" == true ] && pre=va
  local tag="${pre}_${2}_c${3}_s${1}"
  start_sim rover headless:=true backend:=yolo yolo_weights:=$HOME/uarc_ws/models/shapes_yolo11n.pt cameras:=$cams
  if ! wait_state 90; then echo "[trials]   sim did not come up ($tag)"; stop_sim; return; fi
  sleep 8
  python3 -m uarc_simulation.scenario random --seed "$seed" --obstacles 4 --targets 4 > /dev/null
  cp ~/uarc_ws/log/scenario.json ~/uarc_ws/results/value_mission/${tag}_scenario.json
  ros2 run uarc_benchmarks localization_error --ros-args -p tag:="$tag" -p max_s:=400.0 -p stop_on_mission:=false > "$LOGD/loc_$tag.log" 2>&1 & E=$!
  timeout 300 ros2 run uarc_core value_mission --ros-args -p planner:=$pl -p budget_s:=150.0 -p adaptive:=${ADAPT:-false} -p tag:="$tag" 2>&1 | grep 'done:' 
  kill $E 2>/dev/null; sleep 1
  stop_sim
}
value_bench() {  # value vs nearest on the same unseen worlds (1 camera)
  mkdir -p ~/uarc_ws/results/value_mission
  for sd in $SEEDS_VALUE; do for pl in value expected nearest; do echo "[trials] value bench seed $sd $pl"; value_run $sd $pl 1; done; done
  python3 "$S/score_value.py"
}
adaptive_bench() {  # adaptive exploration on the same unseen worlds; compare va_value_c1 with vm_value_c1
  mkdir -p ~/uarc_ws/results/value_mission
  for sd in $SEEDS_VALUE; do echo "[trials] adaptive bench seed $sd"; ADAPT=true value_run $sd value 1; done
  python3 "$S/score_value.py"
}
camera_bench() { # 4 cameras (360 deg) vs the 1-camera value runs above
  mkdir -p ~/uarc_ws/results/value_mission
  for sd in $SEEDS_VALUE; do echo "[trials] camera bench seed $sd"; value_run $sd value 4; done
  python3 "$S/score_value.py"
}

# ---- drone with a downward camera: same arena, targets, mapper (ground mode) and value planner
drone_down_sim() {  # $1 = color|yolo ; returns when PX4 is ready to arm
  export UARC_BACKEND=$1 UARC_YOLO=$HOME/uarc_ws/models/shapes_down_yolo11n.pt UARC_GZ_WORLD=default
  start_sim drone headless nomission gz_x500_mono_cam_down
  sleep 10                     # let the previous simulation's nodes disappear first
  local i d
  for i in $(seq 1 60); do
    d=$(timeout 3 ros2 topic echo --once --field detail /uarc/robot_state 2>/dev/null)
    [[ "$d" == *"preflight OK"* ]] && { sleep 8; return 0; }
    sleep 2
  done
  return 1
}
aerial_dataset() {  # auto-labelled aerial images (train seeds), then YOLO training
  drone_down_sim color || { echo "[FAIL] drone sim did not come up"; stop_sim; return 1; }
  ros2 run uarc_benchmarks aerial_dataset --ros-args -p tag:="air_${TS}" -p seeds:="[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15]"
  stop_sim
}
aerial_train() {
  ~/uarc_ws/.venv/bin/python "$S/train_yolo.py" --data ~/uarc_ws/datasets/shapes_down --names cube,cylinder,sphere \
    --split seed --val_seeds 3,8 --model_name shapes_down_yolo11n.pt --epochs 60 --imgsz 640
}
DRONE_BUDGET=${DRONE_BUDGET:-75}   # s; exploring takes ~50 s, so not every target fits: the planner matters
drone_value_run() {   # $1 seed  $2 planner : one drone value mission on a fresh simulation
  local seed=$1 pl=$2 tag="dv_${2}_s${1}"
  if ! drone_down_sim yolo; then echo "[trials]   sim did not come up ($tag)"; stop_sim; return; fi
  python3 -m uarc_simulation.scenario random --seed "$seed" --obstacles 4 --targets 4 > /dev/null
  cp ~/uarc_ws/log/scenario.json ~/uarc_ws/results/value_mission/${tag}_scenario.json
  ros2 run uarc_benchmarks localization_error --ros-args -p tag:="$tag" -p max_s:=400.0 -p stop_on_mission:=false \
    -p state_source:=true > "$LOGD/loc_$tag.log" 2>&1 & E=$!
  timeout 300 ros2 run uarc_core value_mission --ros-args -p platform:=drone -p planner:=$pl -p budget_s:=${DRONE_BUDGET%.*}.0 \
    -p tag:="$tag" 2>&1 | tee "$LOGD/vm_$tag.log" | grep 'done:'
  kill $E 2>/dev/null; sleep 1
  stop_sim
}
drone_value_bench() {  # value vs nearest on the same unseen worlds as the rover bench
  mkdir -p ~/uarc_ws/results/value_mission
  for sd in $SEEDS_VALUE; do for pl in value nearest; do echo "[trials] drone value bench seed $sd $pl"; drone_value_run $sd $pl; done; done
  python3 "$S/score_value.py"
}

case "$KIND" in
  aerial-dataset) aerial_dataset ;;
  aerial-train) aerial_train ;;
  drone-value-bench) drone_value_bench ;;
  rover-mission) missions rover ;;
  drone-mission) missions drone ;;
  drone-control) drone_control ;;
  detection) detection ;;
  dataset) dataset ;;
  scene-dataset) scene_dataset ;;
  value-bench) value_bench ;;
  adaptive-bench) adaptive_bench ;;
  camera-bench) camera_bench ;;
  scene-train) scene_train ;;
  scene-eval) scene_eval color; scene_eval yolo ;;
  scene-all) scene_dataset && scene_train && scene_eval color && scene_eval yolo ;;
  rover-mission-slam) missions_loc slam ;;
  rover-mission-wheel) missions_loc wheel_odom ;;
  train) train_yolo ;;
  detection-yolo) detection_yolo ;;
  yolo-all) dataset && train_yolo && detection_yolo ;;
  all) detection; missions rover; drone_control; missions drone ;;
  *) echo "unknown: $KIND"; exit 2 ;;
esac
python3 "$S/summarize_results.py" > /dev/null && echo "[trials] results/SUMMARY.md updated"
