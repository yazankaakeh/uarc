#!/usr/bin/env bash
# Shared helpers + pinned versions for UARC setup scripts.
set -euo pipefail

# ---- Pinned versions (verified 2026-11-17 against official docs) ----
export UARC_UBUNTU="24.04"
export UARC_ROS_DISTRO="jazzy"            # ROS 2 Jazzy (Tier 1 on Ubuntu 24.04)
export UARC_GZ="harmonic"                 # Recommended Gazebo for Jazzy
export UARC_PX4_TAG="v1.17.0"             # PX4 latest stable release
export UARC_PX4_MSGS_BRANCH="release/1.17" # must match PX4 firmware msgs
export UARC_XRCE_AGENT_TAG="v2.4.3"       # PX4 docs: Agent tag for Jazzy
export UARC_WS="${HOME}/uarc_ws"
export UARC_LOG_DIR="${UARC_WS}/docs"

log()  { printf '\e[1;34m[UARC]\e[0m %s\n' "$*"; }
ok()   { printf '\e[1;32m[ OK ]\e[0m %s\n' "$*"; }
warn() { printf '\e[1;33m[WARN]\e[0m %s\n' "$*"; }
die()  { printf '\e[1;31m[FAIL]\e[0m %s\n' "$*" >&2; exit 1; }

require_ubuntu_2404() {
  . /etc/os-release
  [[ "${VERSION_ID}" == "${UARC_UBUNTU}" ]] || die "Ubuntu ${UARC_UBUNTU} required (found ${VERSION_ID})."
  [[ "$(uname -r)" == *microsoft* ]] || warn "Not running under WSL2 kernel."
}
require_not_root() { [[ $EUID -ne 0 ]] || die "Run as your normal user, not root."; }
require_sudo() { sudo -n true 2>/dev/null || die "sudo needs a password. Run: sudo -v  (then re-run)"; }
apt_has() { dpkg -s "$1" &>/dev/null; }
setup_log() {
  mkdir -p "${UARC_LOG_DIR}"
  echo "- $(date -Iseconds) $*" >> "${UARC_LOG_DIR}/SETUP_LOG.md"
}
