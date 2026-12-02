#!/usr/bin/env bash
# One-time setup for Hand Mime on a Jetson (JetPack 6). Run from the repo:
#     bash jetson/setup_jetson.sh
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"          # .../hand-mime/jetson
HOST="$(cd "$DIR/../host" && pwd)"            # .../hand-mime/host
VENV="$DIR/venv"
USER_NAME="$(whoami)"
echo "== Hand Mime setup for user $USER_NAME =="
echo "   script: $HOST/hand_mime.py"
echo "   venv:   $VENV"

echo "== 1/5 System packages =="
sudo apt-get update
sudo apt-get install -y python3-venv python3-pip v4l-utils

echo "== 2/5 Python environment (venv) =="
python3 -m venv "$VENV"
"$VENV/bin/pip" install --upgrade pip
"$VENV/bin/pip" install -r "$HOST/requirements.txt"

echo "== 3/5 Serial + camera permissions =="
sudo usermod -aG dialout,video "$USER_NAME"
sudo cp "$DIR/99-hand-mime.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "== 4/5 Autostart service (installed, NOT enabled yet) =="
sed -e "s|__USER__|$USER_NAME|g" -e "s|__HOST__|$HOST|g" -e "s|__VENV__|$VENV|g" \
    "$DIR/hand-mime.service" | sudo tee /etc/systemd/system/hand-mime.service > /dev/null
sudo systemctl daemon-reload

echo "== 5/5 Quick checks =="
"$VENV/bin/python" -c "import mediapipe, cv2, serial; print('mediapipe', mediapipe.__version__, '| opencv', cv2.__version__)"
echo "Cameras:"; ls /dev/video* 2>/dev/null || echo "  (none found - plug in the webcam)"
echo "STM32:";   ls /dev/hand-mime /dev/ttyACM* 2>/dev/null || echo "  (not found - plug in the Feather)"

echo
echo "Done. Log out and back in (or reboot) once so the new permissions apply."
echo "Test:      $VENV/bin/python $HOST/hand_mime.py --headless"
echo "Autostart: sudo systemctl enable --now hand-mime"
