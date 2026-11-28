#!/usr/bin/env bash
# Reproducible SIMULATION measurements. Results -> ~/uarc_ws/results/<category>/*.csv (+ metadata.json)
# Usage:
#   run_benchmarks.sh latency                 # ROS 2 latency (no simulator needed)
#   run_benchmarks.sh rover [trials]          # needs: run_rover_sim.sh headless:=true running
#   run_benchmarks.sh drone [trials]          # needs: run_drone_sim.sh headless running
#   run_benchmarks.sh control [trials]        # E-STOP / override / remote-link sweep (sim running)
#   run_benchmarks.sh detection               # detection accuracy (rover sim running)
#   run_benchmarks.sh reuse                   # software reuse metric
set -euo pipefail
set +u; source /opt/ros/jazzy/setup.bash; source ~/uarc_ws/install/setup.bash; set -u
MODE="${1:-latency}"; N="${2:-10}"; TS=$(date +%Y%m%d_%H%M%S)
case "$MODE" in
  latency)
    ros2 run uarc_benchmarks latency_probe --ros-args -p role:=echo & E=$!; sleep 2
    ros2 run uarc_benchmarks latency_probe --ros-args -p role:=ping -p count:=500 -p tag:="idle_${TS}"
    kill $E ;;
  rover|drone)
    SIMT=$([[ $MODE == rover ]] && echo true || echo false)
    ros2 run uarc_benchmarks resource_monitor --ros-args -p duration_s:=$((N*25+60)).0 -p tag:="${MODE}_${TS}" & M=$!
    ros2 run uarc_benchmarks perception_latency --ros-args -p use_sim_time:=$SIMT -p samples:=300 -p tag:="${MODE}_${TS}" & P=$!
    ros2 run uarc_benchmarks command_latency --ros-args -p trials:=$N -p tag:="${MODE}_${TS}"
    kill $P 2>/dev/null || true; wait $M || true ;;
  detection)
    # detection accuracy vs ground truth; needs: run_rover_sim.sh headless:=true running
    ros2 run uarc_benchmarks detection_accuracy --ros-args -p tag:="color_${TS}" ;;
  mission)
    # one mission trial; repeat this N times by restarting the sim for independent trials
    ros2 run uarc_benchmarks mission_logger --ros-args -p tag:="mission_${TS}" & L=$!
    sleep 2; ros2 service call /uarc/set_mission uarc_interfaces/srv/SetMission \
      "{waypoints: [{x: 3.5, y: 0.0, z: 0.0}, {x: 5.5, y: 3.5, z: 0.0}], target_label: red_target, cruise_altitude: 2.5}"
    wait $L ;;
  control|remote)
    # supervisory-control experiments on the running sim (rover or drone): E-STOP, override, remote link sweep
    [ "$MODE" == remote ] || for SC in estop override; do
      ros2 run uarc_benchmarks control_latency --ros-args -p scenario:=$SC -p trials:=$N -p tag:="${SC}_${TS}"
    done
    for CFG in "0 0 0" "50 10 0" "200 50 0" "50 10 10" "50 10 30"; do
      set -- $CFG
      pkill -f "uarc_benchmarks/net_emulator" || true; sleep 1      # `ros2 run` children survive killing the wrapper
      ros2 run uarc_benchmarks net_emulator --ros-args -p delay_ms:=$1.0 -p jitter_ms:=$2.0 -p loss_pct:=$3.0 &
      NE=$!; sleep 2
      [ "$(pgrep -fc 'uarc_benchmarks/net_emulator')" -eq 1 ] || { echo "[FAIL] expected exactly one net_emulator"; exit 1; }
      ros2 run uarc_benchmarks control_latency --ros-args -p scenario:=remote -p trials:=$N \
        -p tag:="remote_d$1_j$2_l$3_${TS}"
      kill $NE || true; pkill -f "uarc_benchmarks/net_emulator" || true; sleep 1
    done ;;
  reuse)
    python3 ~/uarc_ws/scripts/compute_reuse.py ;;
  summary)
    python3 ~/uarc_ws/scripts/summarize_results.py ;;
  *) echo "unknown mode $MODE"; exit 1 ;;
esac
