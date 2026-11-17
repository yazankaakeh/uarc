#!/usr/bin/env bash
# Create/refresh ~/uarc_ws from the generated sources, add px4_msgs (pinned), build with colcon.
source "$(dirname "$0")/common.sh"
require_ubuntu_2404; require_not_root
REPO="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"     # this repository (setup/..)
mkdir -p "${UARC_WS}"
if [[ "$(readlink -f "${REPO}")" != "$(readlink -f "${UARC_WS}")" ]]; then
  log "Syncing UARC sources ${REPO} -> ${UARC_WS} (never deletes your extra files)"
  rsync -a --exclude build --exclude install --exclude log --exclude results --exclude .venv --exclude .git \
    "${REPO}/" "${UARC_WS}/"
fi
mkdir -p "${UARC_WS}/src/external"
if [[ ! -d "${UARC_WS}/src/external/px4_msgs" ]]; then
  git clone -b "${UARC_PX4_MSGS_BRANCH}" --depth 1 https://github.com/PX4/px4_msgs.git "${UARC_WS}/src/external/px4_msgs"
fi
set +u; source /opt/ros/jazzy/setup.bash; set -u
cd "${UARC_WS}"
log "colcon build (px4_msgs first build takes a few minutes)"
colcon build --symlink-install --event-handlers console_cohesion- \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
grep -q 'uarc_ws/install/setup.bash' ~/.bashrc || echo '[ -f ~/uarc_ws/install/setup.bash ] && source ~/uarc_ws/install/setup.bash' >> ~/.bashrc
ok "workspace built: $(ls install | grep -c uarc_) UARC packages"
setup_log "setup_workspace.sh OK"
