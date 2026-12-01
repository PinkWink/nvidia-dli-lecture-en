#!/usr/bin/env bash
# Builds the MoveIt configuration of PL-2M (used from Lesson 42 on).
#
#   bash 42_pl2m_moveit/prepare_moveit.sh
#
# What it does
#   1. Check that MoveIt is installed
#   2. In the repository ~/pinklab_robotworld2026 cloned in Lesson 37, build the MoveIt config package and the packages it depends on
#        mobile_openarm_moveit_config (SRDF, kinematics, joint limits, OMPL, controller names)
#        warehouse_interfaces, mobile_openarm_mujoco (the config package depends on them. Built only, not used)
set -euo pipefail

WS="$HOME/pinklab_robotworld2026"
if [ ! -d "$WS/src/mobile_openarm_moveit_config" ]; then
  echo "Repository not found. Do the preparation of Lesson 37 first:  bash 37_pl2m_import/prepare_pl2m.sh"; exit 1
fi
set +u; source /opt/ros/jazzy/setup.bash; set -u

echo "[1/2] Checking MoveIt"
for package in moveit_ros_move_group moveit_planners_ompl moveit_kinematics moveit_simple_controller_manager robot_state_publisher; do
  ros2 pkg prefix "$package" >/dev/null 2>&1 || { echo "$package is missing:  sudo apt install -y ros-jazzy-moveit ros-jazzy-robot-state-publisher"; exit 1; }
done
echo "  found"

echo "[2/2] Building the MoveIt configuration"
(cd "$WS" && colcon build --packages-up-to mobile_openarm_moveit_config)
set +u; source "$WS/install/setup.bash"; set -u
python3 - <<'PY'
from mobile_openarm_moveit_config.config import parameters
p = parameters()
names = p["moveit_simple_controller_manager"]["controller_names"]
print(f"  Read the configuration: planner {p['default_planning_pipeline']}, {len(names)} controllers ({', '.join(names)})")
PY

echo
echo "Ready. In each terminal that uses MoveIt, run these first."
echo "  source /opt/ros/jazzy/setup.bash"
echo "  source ~/pinklab_robotworld2026/install/setup.bash"
