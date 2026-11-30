#!/usr/bin/env bash
# Embedded resource profiles (SIMULATION): run the rover's ROBOT-COMPUTER nodes (adapter, mode and
# mission managers, perception + YOLO, target mapper, lidar mapper, value mission) inside a systemd
# slice whose CPU / RAM / GPU are limited like a small onboard computer. Gazebo (the world) is NOT
# limited. The limits approximate the boards; they are not the boards:
#   desktop : no limits (12 threads of an i7-13650HX, RTX 3050)                 - reference
#   jetson  : 6 cores, CPUQuota 200% (~6 slower ARM cores), 8 GB, GPU            - Jetson Orin Nano class
#   pi      : 4 cores, CPUQuota 160% (~4 slower ARM cores), 4 GB, NO GPU (YOLO on CPU) - Raspberry Pi 5 class
# Per profile: perception latency (P50/P95, FPS) + E-STOP trials on one simulation, then value
# missions on unseen worlds (same seeds as the main bench), each on a fresh simulation.
# Results: results/embedded/<profile>_*.csv  (summary: python3 scripts/summarize_embedded.py)
# Usage: run_embedded.sh [profiles="desktop jetson pi"] [seeds="201 202 203"]
set -uo pipefail
S="$(dirname "$(readlink -f "$0")")"
set +u; source /opt/ros/jazzy/setup.bash; source ~/uarc_ws/install/setup.bash; set -u
PROFILES="${1:-desktop jetson pi}"; SEEDS="${2:-201 202 203}"
R=~/uarc_ws/results/embedded; LOGD=~/uarc_ws/log/embedded_$(date +%Y%m%d_%H%M%S); mkdir -p "$R" "$LOGD"
W=$HOME/uarc_ws/models/shapes_yolo11n.pt
SIM=""; PROBE=""

profile() {   # sets CORES QUOTA MEM GPU (+ SIMX launch args, VMX value-mission args) for $1
  SIMX=""; VMX=""
  case "$1" in
    desktop) CORES="0-$(($(nproc) - 1))"; QUOTA="";     MEM="";   GPU=1 ;;
    jetson)  CORES="0-5";                 QUOTA="200%"; MEM="8G"; GPU=1 ;;
    pi)      CORES="0-3";                 QUOTA="160%"; MEM="4G"; GPU=0 ;;
    # same board, two embedded-aware settings: newest camera frame only (no stale queue) and a
    # slower survey spin so the ~5 FPS detector still sees each target from enough angles
    pi_tuned) CORES="0-3";                QUOTA="160%"; MEM="4G"; GPU=0; SIMX="perception_queue:=1"; VMX="-p spin_rate:=0.25" ;;
    *) echo "unknown profile $1"; exit 2 ;;
  esac
  mkdir -p ~/.config/systemd/user
  { echo "[Slice]"; [ -n "$QUOTA" ] && echo "CPUQuota=$QUOTA"; [ -n "$MEM" ] && echo "MemoryMax=$MEM" && echo "MemorySwapMax=0"; } \
    > ~/.config/systemd/user/uarc_$1.slice
  systemctl --user daemon-reload
  PFX="systemd-run --user --scope -q --slice=uarc_$1.slice taskset -c $CORES"
  if [ "$GPU" == 0 ]; then export CUDA_VISIBLE_DEVICES=""; else unset CUDA_VISIBLE_DEVICES; fi
}
start_sim() {   # rover sim, robot nodes inside the slice
  bash "$S/stop_all.sh" > /dev/null 2>&1
  systemctl --user stop "uarc_$P.slice" 2>/dev/null       # fresh cgroup (memory.peak) per run
  setsid bash "$S/run_rover_sim.sh" headless:=true backend:=yolo yolo_weights:="$W" node_prefix:="$PFX" $SIMX \
    > "$LOGD/sim_${P}_$(date +%H%M%S).log" 2>&1 &
  SIM=$!
  sleep 8
  local i; for i in $(seq 1 60); do
    timeout 3 ros2 topic echo --once /uarc/robot_state > /dev/null 2>&1 && { sleep 10; return 0; }; sleep 2
  done; return 1
}
stop_sim() {
  [ -n "$PROBE" ] && kill "$PROBE" 2>/dev/null; PROBE=""
  [ -n "$SIM" ] && kill -INT -- -"$SIM" 2>/dev/null; sleep 3
  bash "$S/stop_all.sh" > /dev/null 2>&1; systemctl --user stop "uarc_$P.slice" 2>/dev/null; SIM=""
}
probe() { python3 "$S/cgroup_probe.py" "uarc_$P.slice" "$1" & PROBE=$!; }
trap 'stop_sim; exit 130' INT TERM

for P in $PROFILES; do
  profile "$P"
  echo "[embedded] $P: cores $CORES quota ${QUOTA:-none} mem ${MEM:-none} gpu $GPU"
  # 1) steady state: perception timing + E-STOP latency
  if start_sim; then
    probe "$R/${P}_steady_cgroup.csv"
    ros2 run uarc_benchmarks perception_latency --ros-args -p use_sim_time:=true -p samples:=300 -p tag:="emb_${P}" \
      > "$LOGD/perc_$P.log" 2>&1
    ros2 run uarc_benchmarks control_latency --ros-args -p scenario:=estop -p trials:=10 -p tag:="emb_${P}_estop" \
      > "$LOGD/estop_$P.log" 2>&1
  else echo "[embedded]   sim did not come up"; fi
  stop_sim
  # 2) value missions on unseen worlds
  for sd in $SEEDS; do
    tag="emb_${P}_s${sd}"
    echo "[embedded] $P mission seed $sd"
    start_sim || { echo "[embedded]   sim did not come up ($tag)"; stop_sim; continue; }
    python3 -m uarc_simulation.scenario random --seed "$sd" --obstacles 4 --targets 4 > /dev/null
    cp ~/uarc_ws/log/scenario.json ~/uarc_ws/results/value_mission/${tag}_scenario.json
    probe "$R/${tag}_cgroup.csv"
    ros2 run uarc_benchmarks localization_error --ros-args -p tag:="$tag" -p max_s:=400.0 -p stop_on_mission:=false \
      > "$LOGD/loc_$tag.log" 2>&1 & E=$!
    ros2 run uarc_benchmarks perception_latency --ros-args -p use_sim_time:=true -p samples:=100000 -p tag:="${tag}" \
      > /dev/null 2>&1 & PL=$!
    timeout 300 $PFX ros2 run uarc_core value_mission --ros-args -p planner:=value -p budget_s:=150.0 -p tag:="$tag" $VMX 2>&1 \
      | tee "$LOGD/vm_$tag.log" | grep 'done:'
    kill $E $PL 2>/dev/null; sleep 1
    stop_sim
  done
done
python3 "$S/score_value.py" | grep emb_
python3 "$S/summarize_embedded.py"
