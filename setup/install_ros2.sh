#!/usr/bin/env bash
# Install ROS 2 Jazzy (official Debian packages) + tools needed by UARC. Idempotent.
source "$(dirname "$0")/common.sh"
require_ubuntu_2404; require_not_root; require_sudo
export DEBIAN_FRONTEND=noninteractive

log "Locale"
if ! locale | grep -q 'UTF-8'; then
  sudo apt-get update -qq && sudo apt-get install -y -qq locales
  sudo locale-gen en_US en_US.UTF-8
  sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
fi

log "Base tools + universe"
sudo apt-get update -qq
sudo apt-get install -y -qq software-properties-common curl gnupg lsb-release git build-essential
sudo add-apt-repository -y universe >/dev/null

if ! apt_has ros2-apt-source; then
  log "Adding ROS 2 apt source (ros2-apt-source package, official method)"
  V=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F\" '{print $4}')
  [[ -n "$V" ]] || die "Could not resolve ros-apt-source version (GitHub API)."
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.$(. /etc/os-release && echo ${UBUNTU_CODENAME})_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
sudo apt-get update -qq
sudo apt-get upgrade -y -qq

PKGS=(
  ros-dev-tools
  ros-jazzy-desktop                       # rclcpp/rclpy, RViz2, demos
  ros-jazzy-ros-gz                        # ROS <-> Gazebo Harmonic (vendor pkgs)
  ros-jazzy-gz-ros2-control
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher
  ros-jazzy-teleop-twist-keyboard
  ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-vision-opencv
  ros-jazzy-tf-transformations
  python3-colcon-common-extensions python3-rosdep python3-vcstool
  python3-opencv python3-psutil python3-numpy python3-pip python3-venv
)
log "Installing ROS 2 Jazzy packages (${#PKGS[@]})"
sudo apt-get install -y -qq "${PKGS[@]}"

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then sudo rosdep init; fi
rosdep update --rosdistro jazzy >/dev/null

grep -q '/opt/ros/jazzy/setup.bash' ~/.bashrc || echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
ok "ROS 2 Jazzy installed: $(dpkg -s ros-jazzy-desktop | awk '/^Version/{print $2}')"
setup_log "install_ros2.sh OK ros-jazzy-desktop $(dpkg -s ros-jazzy-desktop | awk '/^Version/{print $2}')"
