#!/usr/bin/env bash
# Remove the temporary passwordless sudo created by bootstrap_root.sh. Set your password first!
set -euo pipefail
if sudo passwd -S "$USER" | awk '{print $2}' | grep -q '^NP$'; then
  echo "Set a password first:  passwd"; exit 1; fi
sudo rm -f /etc/sudoers.d/90-uarc-setup-temp && echo "[OK] temporary NOPASSWD sudo removed"
