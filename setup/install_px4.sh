#!/usr/bin/env bash
# Install PX4 SITL (pinned tag) + Micro XRCE-DDS Agent (pinned for Jazzy). Idempotent.
source "$(dirname "$0")/common.sh"
require_ubuntu_2404; require_not_root; require_sudo
PX4_DIR="${HOME}/PX4-Autopilot"
AGENT_WS="${HOME}/px4_ros_uxrce_dds_ws"

if [[ ! -d "${PX4_DIR}/.git" ]]; then
  log "Cloning PX4 ${UARC_PX4_TAG}"
  git clone --recursive --depth 1 --shallow-submodules -b "${UARC_PX4_TAG}" https://github.com/PX4/PX4-Autopilot.git "${PX4_DIR}"
else
  cur=$(git -C "${PX4_DIR}" describe --tags 2>/dev/null || echo unknown)
  [[ "$cur" == "${UARC_PX4_TAG}" ]] || warn "Existing PX4 at ${cur}, expected ${UARC_PX4_TAG}. Not touching it."
fi
# submodules: retry (WSL DNS hiccups), fall back to full-depth fetch for commits a shallow fetch can't reach
for attempt in 1 2 3 4; do
  if git -C "${PX4_DIR}" submodule update --init --recursive --depth 1 --jobs 4; then break; fi
  warn "submodule update failed (attempt ${attempt}); retrying without --depth"
  sleep 10
  git -C "${PX4_DIR}" submodule update --init --recursive --jobs 4 && break
done
git -C "${PX4_DIR}" submodule status --recursive | grep -q '^-' && die "PX4 submodules incomplete"
# interrupted clones can leave submodules with objects but an empty work tree -> restore them
git -C "${PX4_DIR}" submodule foreach --quiet --recursive \
  'if [ -z "$(git ls-files | head -1)" ]; then git reset -q --hard HEAD && echo "restored $displaypath"; fi'
ok "PX4 sources complete ($(git -C "${PX4_DIR}" describe --tags))"

if [[ ! -f "${HOME}/.uarc_px4_deps_done" ]]; then
  log "Running PX4 official Tools/setup/ubuntu.sh --no-nuttx (SITL only)"
  bash "${PX4_DIR}/Tools/setup/ubuntu.sh" --no-nuttx
  # PX4's script pip-installs numpy 2.x into ~/.local, which breaks ROS Jazzy's OpenCV/cv_bridge
  # (built against numpy 1.26). Pin compatible versions (PX4 SITL tooling works with them).
  python3 -m pip install --user --break-system-packages -q "numpy<2" "pandas<2.3"
  python3 -c "import cv2, numpy; print('numpy', numpy.__version__, 'cv2', cv2.__version__)" || die "OpenCV/numpy broken"
  touch "${HOME}/.uarc_px4_deps_done"
fi

log "Building PX4 SITL (px4_sitl_default)"
( cd "${PX4_DIR}" && make px4_sitl -j"$(nproc)" )
[[ -x "${PX4_DIR}/build/px4_sitl_default/bin/px4" ]] || die "PX4 SITL binary missing after build."
ok "PX4 SITL built"

if ! command -v MicroXRCEAgent &>/dev/null && [[ ! -x "${AGENT_WS}/install/microxrcedds_agent/bin/MicroXRCEAgent" ]]; then
  log "Building Micro XRCE-DDS Agent ${UARC_XRCE_AGENT_TAG}"
  mkdir -p "${AGENT_WS}/src"
  [[ -d "${AGENT_WS}/src/Micro-XRCE-DDS-Agent" ]] || \
    git clone -b "${UARC_XRCE_AGENT_TAG}" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "${AGENT_WS}/src/Micro-XRCE-DDS-Agent"
  ( set +u; source /opt/ros/jazzy/setup.bash; cd "${AGENT_WS}" && colcon build --event-handlers console_cohesion- )
fi
grep -q 'px4_ros_uxrce_dds_ws/install/setup.bash' ~/.bashrc || \
  echo "[ -f ${AGENT_WS}/install/setup.bash ] && source ${AGENT_WS}/install/setup.bash" >> ~/.bashrc
ok "Micro XRCE-DDS Agent ${UARC_XRCE_AGENT_TAG} ready"
setup_log "install_px4.sh OK PX4 ${UARC_PX4_TAG}, XRCE Agent ${UARC_XRCE_AGENT_TAG}"
