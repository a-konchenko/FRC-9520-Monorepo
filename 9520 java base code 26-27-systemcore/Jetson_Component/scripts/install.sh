#!/usr/bin/env bash
# Install the Jetson vision service (JetPack 6.x on an Orin Nano).
#   cd Jetson_Component && sudo ./scripts/install.sh
# Needs the whole repo checked out: it reuses ../MiniPc_Component for AprilTags.
set -euo pipefail

if [[ $EUID -ne 0 ]]; then echo "run with sudo"; exit 1; fi
DIR="$(cd "$(dirname "$0")/.." && pwd)"
RUN_USER="${SUDO_USER:-$(whoami)}"
[[ -d "$DIR/../MiniPc_Component/minipc_vision" ]] || { echo "missing ../MiniPc_Component"; exit 1; }

apt-get update
apt-get install -y python3-venv python3-pip v4l-utils python3-opencv
usermod -aG video "$RUN_USER"

# --system-site-packages: see JetPack's OpenCV + TensorRT and the ZED SDK's pyzed.
sudo -u "$RUN_USER" python3 -m venv --system-site-packages "$DIR/.venv"
PIP="$DIR/.venv/bin/pip"
PY="$DIR/.venv/bin/python"
sudo -u "$RUN_USER" "$PIP" install --upgrade pip
sudo -u "$RUN_USER" "$PIP" install -r "$DIR/requirements.txt"
sudo -u "$RUN_USER" "$PY" -c "import cv2" 2>/dev/null || sudo -u "$RUN_USER" "$PIP" install opencv-python-headless

# YOLO needs a CUDA-enabled torch built for JetPack. Don't let pip pull a CPU-only one.
if sudo -u "$RUN_USER" "$PY" -c "import torch, sys; sys.exit(0 if torch.cuda.is_available() else 1)" 2>/dev/null; then
    sudo -u "$RUN_USER" "$PIP" install ultralytics
else
    echo
    echo "!! No CUDA torch found. Install NVIDIA's torch + torchvision for your JetPack into"
    echo "   $DIR/.venv (see the Ultralytics 'NVIDIA Jetson' guide), then:"
    echo "   $PIP install ultralytics"
fi

# Depth camera SDKs (optional; only the one you use is needed)
if [[ -x /usr/local/zed/get_python_api.py ]] || [[ -f /usr/local/zed/get_python_api.py ]]; then
    (cd /tmp && sudo -u "$RUN_USER" "$PY" /usr/local/zed/get_python_api.py) || echo "!! pyzed install failed"
else
    echo "ZED SDK not found (fine if you don't use a ZED). Install it from stereolabs.com, then rerun."
fi
sudo -u "$RUN_USER" "$PIP" install pyorbbecsdk2 || echo "!! pyorbbecsdk2 not installed (only needed for Orbbec cameras)"

sed -e "s#@DIR@#$DIR#g" -e "s#@USER@#$RUN_USER#g" "$DIR/scripts/jetson-vision.service" \
    > /etc/systemd/system/jetson-vision.service
systemctl daemon-reload
systemctl enable --now jetson-vision.service

echo
echo "Installed. API: http://$(hostname -I | awk '{print $1}'):5800/api/status"
echo "Logs:      journalctl -u jetson-vision -f"
