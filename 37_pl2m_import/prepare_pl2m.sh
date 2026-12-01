#!/usr/bin/env bash
# Prepares the URDF of PL-2M (a mobile dual-arm robot) (used from Lesson 37 on).
#
#   bash 37_pl2m_import/prepare_pl2m.sh
#
# What it does (same as the commands in Section 2 of the README)
#   1. Clone the repository https://github.com/PinkWink/pinklab_robotworld2026 into ~/pinklab_robotworld2026
#   2. Build only the three robot description packages (so that xacro can find the package locations)
#        vicpinky_description (wheeled base) · openarm_description (dual arms) · mobile_openarm_description (PL-2M, the two combined)
#   3. Convert the xacro file into a single URDF and save it as ~/nvidia-dli-lecture/work/pl2m/pl2m.urdf
#      (mesh file locations package://... are rewritten to the real paths of the cloned repository)
set -euo pipefail

WS="$HOME/pinklab_robotworld2026"
WORK="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/work/pl2m"
PACKAGES="vicpinky_description openarm_description mobile_openarm_description"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy is not installed. Do Section 1 (Installing ROS 2) of Lesson 7 first."; exit 1
fi
for tool in git colcon; do
  command -v "$tool" >/dev/null 2>&1 || { echo "$tool is not installed:  sudo apt install -y git python3-colcon-common-extensions"; exit 1; }
done
set +u; source /opt/ros/jazzy/setup.bash; set -u
command -v xacro >/dev/null 2>&1 || { echo "xacro is not installed:  sudo apt install -y ros-jazzy-xacro"; exit 1; }

echo "[1/3] Cloning the repository: $WS"
if [ -d "$WS/.git" ]; then git -C "$WS" pull --ff-only; else git clone --depth 1 https://github.com/PinkWink/pinklab_robotworld2026.git "$WS"; fi

echo "[2/3] Building the description packages: $PACKAGES"
(cd "$WS" && colcon build --packages-select $PACKAGES)
set +u; source "$WS/install/setup.bash"; set -u

echo "[3/3] xacro → URDF"
mkdir -p "$WORK"
xacro "$WS/src/mobile_openarm_description/urdf/mobile_openarm.urdf.xacro" ros2_control:=false \
  | sed "s|package://\([A-Za-z0-9_]*\)/|$WS/src/\1/|g" > "$WORK/pl2m.urdf"
python3 -c "import sys, xml.etree.ElementTree as ET; r = ET.parse(sys.argv[1]).getroot(); print(f'  {len(r.findall(\"link\"))} links, {len(r.findall(\"joint\"))} joints')" "$WORK/pl2m.urdf"

echo
echo "Ready: $WORK/pl2m.urdf"
