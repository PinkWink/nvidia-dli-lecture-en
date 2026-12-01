#!/usr/bin/env bash
# Prepares the Pinky Pro URDF and face images (used in Lessons 11 ~ 13).
#
#   bash 11_pinky_import/prepare_pinky.sh
#
# What it does (same as the commands in section 1 of the README)
#   1. Clones the official repository https://github.com/pinklab-art/pinky_pro into ~/pinky_pro/src
#   2. Builds only the pinky_description package (so that xacro can find the package)
#   3. Converts the xacro files into one URDF, saved as ~/nvidia-dli-lecture/work/pinky_description/urdf/pinky.urdf
#   4. Saves one frame of each face GIF for the screen (LCD) as a PNG (work/pinky_faces/)
set -euo pipefail

ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
WS="$HOME/pinky_pro"
REPO="$WS/src/pinky_pro"
WORK="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/work"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy not found. Do section 1 of Lesson 7 (installing ROS 2) first."; exit 1
fi
for tool in git colcon; do
  command -v "$tool" >/dev/null 2>&1 || { echo "$tool not found:  sudo apt install -y git python3-colcon-common-extensions"; exit 1; }
done
set +u; source /opt/ros/jazzy/setup.bash; set -u
command -v xacro >/dev/null 2>&1 || { echo "xacro not found:  sudo apt install -y ros-jazzy-xacro"; exit 1; }

echo "[1/4] Cloning the official repository: $REPO"
mkdir -p "$WS/src"
if [ -d "$REPO/.git" ]; then git -C "$REPO" pull --ff-only; else git clone https://github.com/pinklab-art/pinky_pro.git "$REPO"; fi

echo "[2/4] Building pinky_description"
(cd "$WS" && colcon build --packages-select pinky_description)
set +u; source "$WS/install/setup.bash"; set -u

echo "[3/4] xacro → URDF"
mkdir -p "$WORK/pinky_description"
cp -r "$REPO/pinky_description/." "$WORK/pinky_description/"     # does not delete an existing import result (urdf/pinky/)
xacro "$REPO/pinky_description/urdf/robot.urdf.xacro" > "$WORK/pinky_description/urdf/pinky.urdf"
echo "  $(grep -c '<link' "$WORK/pinky_description/urdf/pinky.urdf") links, $(grep -c '<joint' "$WORK/pinky_description/urdf/pinky.urdf") joints"

echo "[4/4] Face images (one GIF frame → PNG)"
"$ISAACSIM_PATH/python.sh" "$(dirname "${BASH_SOURCE[0]}")/make_faces.py" "$REPO/pinky_emotion/emotion" "$WORK/pinky_faces"

echo
echo "Ready: $WORK/pinky_description/urdf/pinky.urdf"
