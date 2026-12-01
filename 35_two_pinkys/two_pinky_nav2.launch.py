"""Lesson 35: starts one set of Nav2 for each of the two Pinky Pros (pinky1 · pinky2) in Pink City.

    source /opt/ros/jazzy/setup.bash
    source ~/pinky_pro/install/setup.bash
    ros2 launch ~/nvidia-dli-lecture/35_two_pinkys/two_pinky_nav2.launch.py
    ros2 launch ~/nvidia-dli-lecture/35_two_pinkys/two_pinky_nav2.launch.py use_rviz:=false

Started for each robot in the same namespace
    robot_state_publisher      /pinky1/joint_states → /pinky1/tf (the links of the robot body)
    Nav2 (localization_launch.xml · navigation_launch.xml of the official pinky_navigation)   map server · AMCL · path planning · control
    RViz2                      one window per robot

The startup is handled by start_nav2.py: it sends it after checking that the nodes are connected to each other, and checks again that they became active.
The settings are read as they are from nav2_params.yaml of Lesson 18, and only three things are changed per robot: the lidar topic name, the initial pose, and one level with the robot name at the top.
"""
import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
PARAMS = os.path.join(REPO, "18_pinky_nav2", "nav2_params.yaml")
URDF = os.path.join(REPO, "work", "pinky_description", "urdf", "pinky.urdf")
MAP = os.path.join(REPO, "work", "pink_city", "pink_city_map.yaml")

NAVIGATION = os.path.join(get_package_share_directory("pinky_navigation"), "launch")
# Same as the list of nodes that the official bringup_launch.xml activates
LOCAL_NODES = "['map_server', 'amcl']"
NAV_NODES = "['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother']"

# Same table as two_pinkys.py: name, start position in city coordinates (x, y) [m], heading [deg]
ROBOTS = [("pinky1", -1.05, -0.5, 90.0),
          ("pinky2", 1.05, 0.5, -90.0)]


def city_to_map(x, y, yaw):
    """City coordinates → map coordinates. In Lesson 17 the map was made with the start place of pinky1 as (0, 0) and the direction it faced then as +x."""
    return y + 0.5, -x - 1.05, math.radians(yaw - 90.0)


def robot_params(name, x, y, yaw):
    """Makes a temporary file from the settings of Lesson 18 with only the lidar topic · initial pose · top-level name changed."""
    text = open(PARAMS).read()
    assert "topic: /scan" in text and "initial_pose: [0, 0, 0]" in text
    text = text.replace("topic: /scan", f"topic: /{name}/scan")                  # the lidar that the costmap reads
    mx, my, myaw = city_to_map(x, y, yaw)
    text = text.replace("initial_pose: [0, 0, 0]", f"initial_pose: {{x: {mx:.3f}, y: {my:.3f}, z: 0.0, yaw: {myaw:.4f}}}")   # initial pose of AMCL
    # Indent the whole settings one level under the robot name: "amcl:" is the settings of /amcl, and /pinky1/amcl reads "pinky1: amcl:"
    text = f"{name}:\n" + "".join("  " + line for line in text.splitlines(keepends=True))
    with tempfile.NamedTemporaryFile("w", prefix=f"nav2_{name}_", suffix=".yaml", delete=False) as f:
        f.write(text)
    return f.name


def generate_launch_description():
    ld = LaunchDescription([DeclareLaunchArgument("use_rviz", default_value="true"),
                            DeclareLaunchArgument("map", default_value=MAP),
                            DeclareLaunchArgument("rviz_config", default_value=os.path.join(HERE, "rviz", "nav2_namespaced.rviz"))])
    description = open(URDF).read()
    tf_remap = [("/tf", "tf"), ("/tf_static", "tf_static")]          # tf is also separate per robot: /pinky1/tf
    rviz = []
    for name, x, y, yaw in ROBOTS:
        ld.add_action(Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=name,
                           parameters=[{"use_sim_time": True, "robot_description": description}], remappings=tf_remap))
        # Turn autostart off: the nodes are only started, and the startup is sent after start_nav2.py below has checked
        common = {"namespace": name, "use_sim_time": "True", "params_file": robot_params(name, x, y, yaw),
                  "use_composition": "False", "autostart": "False"}
        # Wrapping in GroupAction keeps the values given to one robot (namespace · lifecycle_nodes) from leaking into the next
        ld.add_action(GroupAction([IncludeLaunchDescription(          # map server + AMCL
            AnyLaunchDescriptionSource(os.path.join(NAVIGATION, "localization_launch.xml")),
            launch_arguments={**common, "map": LaunchConfiguration("map"), "lifecycle_nodes": LOCAL_NODES}.items())]))
        ld.add_action(GroupAction([IncludeLaunchDescription(          # path planning + control + behavior tree
            AnyLaunchDescriptionSource(os.path.join(NAVIGATION, "navigation_launch.xml")),
            launch_arguments={**common, "lifecycle_nodes": NAV_NODES}.items())]))
        rviz.append(GroupAction([IncludeLaunchDescription(            # RViz2 (one window per robot)
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("nav2_bringup"), "launch", "rviz_launch.py")),
            launch_arguments={"namespace": name, "use_namespace": "True", "use_sim_time": "True",
                              "rviz_config": LaunchConfiguration("rviz_config")}.items())],
            condition=IfCondition(LaunchConfiguration("use_rviz"))))
    # Check ready to receive → startup → check active (one robot at a time)
    starter = ExecuteProcess(cmd=["python3", os.path.join(HERE, "start_nav2.py")] + [name for name, *_ in ROBOTS], output="screen")
    ld.add_action(starter)
    # RViz2 is started after Nav2 is ready. Then the Navigation 2 panel shows active from the start
    ld.add_action(RegisterEventHandler(OnProcessExit(target_action=starter, on_exit=rviz)))
    return ld
