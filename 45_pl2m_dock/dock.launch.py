"""Lesson 45: Starts the nodes needed for docking.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    ros2 launch 45_pl2m_dock/dock.launch.py                 # robot_state_publisher + the marker-finding node
    ros2 launch 45_pl2m_dock/dock.launch.py rsp:=false      # when another launch (Nav2 · MoveIt) starts robot_state_publisher
    ros2 launch 45_pl2m_dock/dock.launch.py window:=true    # see the camera image in a window
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))


def setup(context):
    actions = []
    if LaunchConfiguration("rsp").perform(context) == "true":
        urdf = open(os.path.join(REPO, "work", "pl2m", "pl2m.urdf")).read()
        actions.append(Node(package="robot_state_publisher", executable="robot_state_publisher",
                            parameters=[{"robot_description": urdf, "use_sim_time": True}]))
    command = [sys.executable, "-u", os.path.join(HERE, "aruco_node.py")]
    if LaunchConfiguration("window").perform(context) == "true":
        command.append("--window")
    actions.append(ExecuteProcess(cmd=command, output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("rsp", default_value="true", description="whether to start robot_state_publisher"),
                              DeclareLaunchArgument("window", default_value="false", description="whether to show the camera image in a window"),
                              OpaqueFunction(function=setup)])
