#!/usr/bin/env bash
# Run ONCE as root inside the freshly imported Ubuntu-24.04 distro:
#   wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/Users/Yazan/uarc_setup/scripts/bootstrap_root.sh yazan
# Creates the default user, enables systemd, and grants TEMPORARY passwordless sudo
# (file /etc/sudoers.d/90-uarc-setup-temp). Remove it with scripts/finalize_security.sh.
set -euo pipefail
U="${1:-yazan}"
[[ $EUID -eq 0 ]] || { echo "ERROR: must run as root"; exit 1; }
. /etc/os-release
[[ "$VERSION_ID" == "24.04" ]] || { echo "ERROR: expected Ubuntu 24.04, got $VERSION_ID"; exit 1; }

if id "$U" &>/dev/null; then
  echo "[ok] user $U exists"
else
  useradd -m -s /bin/bash -G sudo,video,render,dialout "$U" 2>/dev/null || useradd -m -s /bin/bash -G sudo "$U"
  passwd -d "$U" >/dev/null   # no password yet; user sets one later with: passwd
  echo "[ok] created user $U (run 'passwd' later to set a password)"
fi

SUDOF=/etc/sudoers.d/90-uarc-setup-temp
echo "$U ALL=(ALL) NOPASSWD:ALL" > "$SUDOF"; chmod 440 "$SUDOF"
visudo -cf "$SUDOF" >/dev/null && echo "[ok] temporary NOPASSWD sudo: $SUDOF"

if ! grep -q '^\[boot\]' /etc/wsl.conf 2>/dev/null; then
  printf '[boot]\nsystemd=true\n\n' >> /etc/wsl.conf
fi
if ! grep -q '^\[user\]' /etc/wsl.conf 2>/dev/null; then
  printf '[user]\ndefault=%s\n' "$U" >> /etc/wsl.conf
fi
echo "[ok] /etc/wsl.conf:"; cat /etc/wsl.conf
echo "Now run from Windows: wsl --terminate Ubuntu-24.04"
