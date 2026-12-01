"""Lesson 42: start MoveIt (move_group). The settings come unchanged from the original package mobile_openarm_moveit_config.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    ros2 launch 42_pl2m_moveit/moveit.launch.py                # move_group + robot_state_publisher + RViz
    ros2 launch 42_pl2m_moveit/moveit.launch.py rviz:=false    # without RViz

What it starts
    robot_state_publisher   publishes the /tf between links from /joint_states (RViz uses it to draw the robot)
    move_group              plans the path and sends the trajectory to the trajectory server (action) of Lesson 41
    rviz2                   shows the planned path

The original launch file also starts a node that adds obstacles from topics published by the MuJoCo simulator. Here that node is left out.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from mobile_openarm_moveit_config.config import parameters


def setup(context):
    params = parameters()                                  # URDF, SRDF, kinematics, joint limits, OMPL, controllers (action names)
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": params["robot_description"], "use_sim_time": True}]),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[params]),
    ]
    if LaunchConfiguration("rviz").perform(context) == "true":
        config = Path(get_package_share_directory("mobile_openarm_moveit_config")) / "config/moveit.rviz"
        nodes.append(Node(package="rviz2", executable="rviz2", arguments=["-d", str(config)], parameters=[params]))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("rviz", default_value="true"), OpaqueFunction(function=setup)])
