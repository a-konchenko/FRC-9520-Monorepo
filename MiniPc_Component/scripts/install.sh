#!/usr/bin/env bash
# Install the vision service on the mini PC (Ubuntu/Debian) and start it at boot.
#   cd MiniPc_Component && sudo ./scripts/install.sh
set -euo pipefail

if [[ $EUID -ne 0 ]]; then echo "run with sudo"; exit 1; fi
DIR="$(cd "$(dirname "$0")/.." && pwd)"
RUN_USER="${SUDO_USER:-$(whoami)}"

apt-get update
apt-get install -y python3 python3-venv python3-pip v4l-utils
usermod -aG video "$RUN_USER"   # camera access without root

sudo -u "$RUN_USER" python3 -m venv "$DIR/.venv"
sudo -u "$RUN_USER" "$DIR/.venv/bin/pip" install --upgrade pip
sudo -u "$RUN_USER" "$DIR/.venv/bin/pip" install -r "$DIR/requirements.txt"

sed -e "s#@DIR@#$DIR#g" -e "s#@USER@#$RUN_USER#g" "$DIR/scripts/minipc-vision.service" \
    > /etc/systemd/system/minipc-vision.service
systemctl daemon-reload
systemctl enable --now minipc-vision.service

echo
echo "Installed. API: http://$(hostname -I | awk '{print $1}'):5800/api/status"
echo "Logs:      journalctl -u minipc-vision -f"
