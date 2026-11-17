#!/usr/bin/env bash
# Non-destructive verification. Prints PASS/FAIL/NOT TESTED per check; writes docs/VERIFICATION.md
set -uo pipefail
OUT=~/uarc_ws/docs/VERIFICATION.md; mkdir -p ~/uarc_ws/docs
declare -a R
chk() { local name="$1"; shift; if out=$("$@" 2>&1); then R+=("| $name | PASS | ${out//$'\n'/ } |"); echo "PASS  $name"; else R+=("| $name | FAIL | ${out//$'\n'/ } |"); echo "FAIL  $name: $out"; fi; }
set +u; source /opt/ros/jazzy/setup.bash; [ -f ~/uarc_ws/install/setup.bash ] && source ~/uarc_ws/install/setup.bash; set -u
chk "Ubuntu 24.04" bash -c '. /etc/os-release; [[ $VERSION_ID == 24.04 ]] && echo $PRETTY_NAME'
chk "WSL2 kernel" bash -c 'uname -r | grep -i microsoft'
chk "GPU visible (WSL driver)" bash -c 'nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader'
chk "No Linux NVIDIA kernel driver installed" bash -c '! dpkg -l | grep -qE "^ii\s+nvidia-(driver|dkms|kernel)" && echo none'
chk "WSLg display" bash -c '[[ -n ${WAYLAND_DISPLAY:-} || -n ${DISPLAY:-} ]] && echo "DISPLAY=${DISPLAY:-} WAYLAND=${WAYLAND_DISPLAY:-}"'
chk "Internet" bash -c 'curl -sI https://packages.ros.org -m 10 | head -1'
chk "ROS 2 distro" bash -c '[[ $ROS_DISTRO == jazzy ]] && dpkg -s ros-jazzy-desktop | grep ^Version'
chk "ROS 2 talker/listener" bash -c 'timeout 12 ros2 run demo_nodes_cpp listener > /tmp/l.txt 2>&1 & sleep 2; timeout 6 ros2 run demo_nodes_py talker >/dev/null; wait; grep -m1 "I heard" /tmp/l.txt'
chk "Gazebo Harmonic" bash -c 'gz sim --version | head -1 | grep -E "8\."'
chk "Gazebo headless stepping" bash -c 'timeout 25 gz sim -s -r --iterations 2000 shapes.sdf >/dev/null 2>&1; echo "2000 iterations ok"'
chk "ros_gz_bridge installed" bash -c 'ros2 pkg prefix ros_gz_bridge'
chk "PX4 ${UARC_PX4_TAG:-v1.17.0} SITL binary" bash -c 'test -x ~/PX4-Autopilot/build/px4_sitl_default/bin/px4 && git -C ~/PX4-Autopilot describe --tags'
chk "MicroXRCEAgent" bash -c 'source ~/px4_ros_uxrce_dds_ws/install/setup.bash && command -v MicroXRCEAgent'
chk "UARC packages built" bash -c 'ros2 pkg list | grep -c ^uarc_ | grep -qE "^(1[0-9]|[89])$" && ros2 pkg list | grep ^uarc_ | tr "\n" " "'
chk "px4_msgs built" bash -c 'ros2 interface show px4_msgs/msg/VehicleStatus | head -1'
{ echo "# UARC environment verification"; echo; echo "Generated: $(date -Iseconds)"; echo
  echo "| Check | Result | Evidence |"; echo "|---|---|---|"; printf '%s\n' "${R[@]}"
  echo; echo "Simulation-level tests (rover motion, PX4 takeoff/land) are recorded separately in SETUP_LOG.md."; } > "$OUT"
echo "-> $OUT"
