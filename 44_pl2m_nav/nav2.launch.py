"""Lesson 44: Launches Nav2. The nodes and settings follow the launch file of the original package mobile_openarm_navigation.

    source /opt/ros/jazzy/setup.bash
    ros2 launch 44_pl2m_nav/nav2.launch.py                 # map server · AMCL · path planning · control + robot_state_publisher + RViz
    ros2 launch 44_pl2m_nav/nav2.launch.py rviz:=false     # without RViz
    ros2 launch 44_pl2m_nav/nav2.launch.py rsp:=false      # when another launch (MoveIt of Lesson 42) starts robot_state_publisher

What it launches
    robot_state_publisher   publishes the /tf between links from /joint_states (base_footprint → laser_link comes from here)
    map_server · amcl       publish the map, and estimate the position on the map with the lidar (map → odom in /tf)
    planner_server          finds the path to the destination
    controller_server       publishes the /cmd_vel that follows the path
    behavior_server         what to do when blocked (spin in place · back up · wait)
    bt_navigator            takes the /navigate_to_pose action and runs the ones above in order
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
REPO = os.path.abspath(os.path.join(HERE, ".."))


def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    params = os.path.join(HERE, "nav2_params.yaml")
    x, y, yaw = (float(v) for v in value("initial_pose").split(","))
    nodes, managed = [], []
    if value("rsp") == "true":
        urdf = open(os.path.join(REPO, "work", "pl2m", "pl2m.urdf")).read()
        nodes.append(Node(package="robot_state_publisher", executable="robot_state_publisher",
                          parameters=[{"robot_description": urdf, "use_sim_time": True}]))
    nodes.append(Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
                      parameters=[params, {"yaml_filename": value("map")}]))
    nodes.append(Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
                      parameters=[params, {"initial_pose": {"x": x, "y": y, "z": 0.0, "yaw": yaw}}]))
    managed += ["map_server", "amcl"]
    # Behavior tree that replans only when the path is blocked (same as the original): replanning every second reportedly made the robot wobble left and right just before arriving
    tree = os.path.join(get_package_share_directory("nav2_bt_navigator"), "behavior_trees",
                        "navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml")
    for package, name in (("nav2_controller", "controller_server"), ("nav2_planner", "planner_server"), ("nav2_smoother", "smoother_server"),
                          ("nav2_behaviors", "behavior_server"), ("nav2_bt_navigator", "bt_navigator")):
        extra = [{"default_nav_to_pose_bt_xml": tree}] if name == "bt_navigator" else []
        nodes.append(Node(package=package, executable=name, name=name, output="screen", parameters=[params] + extra))
        managed.append(name)
    nodes.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager", output="screen",
                      parameters=[{"use_sim_time": True, "autostart": True, "bond_timeout": 10.0, "node_names": managed}]))
    if value("rviz") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(HERE, "rviz", "nav2.rviz")],
                          parameters=[{"use_sim_time": True}]))
    return nodes


def generate_launch_description():
    from booth import MAP, SPAWN
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=MAP, description="map file (the one make_map.py made)"),
        DeclareLaunchArgument("initial_pose", default_value=",".join(str(v) for v in SPAWN), description="initial position for AMCL X,Y,heading[rad]"),
        DeclareLaunchArgument("rsp", default_value="true", description="whether to start robot_state_publisher"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=setup)])
