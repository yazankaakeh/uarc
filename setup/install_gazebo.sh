#!/usr/bin/env bash
# Install Gazebo Harmonic from the official OSRF repo (needed by PX4 SITL, which links
# against system gz libraries). ros-jazzy-ros-gz (installed by install_ros2.sh) is the
# matching ROS bridge for Harmonic. Idempotent.
source "$(dirname "$0")/common.sh"
require_ubuntu_2404; require_not_root; require_sudo
export DEBIAN_FRONTEND=noninteractive

if [[ ! -f /etc/apt/sources.list.d/gazebo-stable.list ]]; then
  log "Adding OSRF Gazebo apt repo"
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
fi
sudo apt-get update -qq
sudo apt-get install -y -qq gz-harmonic
ok "Gazebo: $(gz sim --version 2>/dev/null | head -1)"
setup_log "install_gazebo.sh OK $(gz sim --version 2>/dev/null | head -1)"
