# Source this once in the terminal that starts Isaac Sim (works in bash and zsh).
#
#     source ~/nvidia-dli-lecture/common/isaac_ros_env.sh
#     ~/isaacsim/python.sh <script>
#
# What it does: makes Isaac Sim in this terminal use "the ROS 2 Jazzy bundled inside Isaac Sim".
#   - If the system ROS 2 (/opt/ros/jazzy) or a workspace is already sourced, its paths are removed in this terminal only.
#     The system ROS 2 is for Python 3.12 and Isaac Sim uses Python 3.11; mixed together, anything using rclpy crashes.
#   - Values used for communication, such as ROS_DOMAIN_ID, are left as they are.
# Do not use ros2 commands in this terminal. Run ros2 commands, Nav2 and RViz2 in another terminal
#     after the usual   source /opt/ros/jazzy/setup.bash

ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
_isaac_ros_lib="$ISAACSIM_PATH/exts/isaacsim.ros2.bridge/jazzy/lib"

if [ ! -d "$_isaac_ros_lib" ]; then
    echo "ROS 2 libraries of Isaac Sim not found: $_isaac_ros_lib"
    echo "If Isaac Sim is installed elsewhere, first run  export ISAACSIM_PATH=<install folder>"
else
    # From a path list (values joined by ":"), remove entries of the ROS 2 install (/opt/ros) and of sourced workspaces
    _isaac_ros_drop="/opt/ros/:$_isaac_ros_lib:$AMENT_PREFIX_PATH:$COLCON_PREFIX_PATH"
    _isaac_ros_strip() {
        printf '%s' "$1" | awk -v RS=':' -v ORS=':' -v drop="$_isaac_ros_drop" '
            BEGIN { n = split(drop, d, ":") }
            { sub(/\n$/, ""); keep = ($0 != ""); for (i = 1; i <= n; i++) if (d[i] != "" && index($0, d[i]) == 1) keep = 0; if (keep) print }' | sed 's/:$//'
    }
    export LD_LIBRARY_PATH="$(_isaac_ros_strip "$LD_LIBRARY_PATH")"
    export PYTHONPATH="$(_isaac_ros_strip "$PYTHONPATH")"
    export PATH="$(_isaac_ros_strip "$PATH")"
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_PYTHON_VERSION _isaac_ros_drop
    unset -f _isaac_ros_strip

    export ROS_DISTRO=jazzy
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$_isaac_ros_lib"
    echo "Using the ROS 2 (jazzy) bundled with Isaac Sim. ROS_DOMAIN_ID = ${ROS_DOMAIN_ID:-0}"
fi
unset _isaac_ros_lib
