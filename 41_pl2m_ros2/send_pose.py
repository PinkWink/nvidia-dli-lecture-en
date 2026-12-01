#!/usr/bin/env python3
"""Lesson 41: Sends the trajectory server trajectories that move both arms to preset poses (doing MoveIt's job by hand).

    source /opt/ros/jazzy/setup.bash
    python3 41_pl2m_ros2/send_pose.py forward            # reach both arms forward, in 3 s
    python3 41_pl2m_ros2/send_pose.py side --seconds 2
    python3 41_pl2m_ros2/send_pose.py carry --grip 0.03  # carry pose + open the grippers 30 mm
    python3 41_pl2m_ros2/send_pose.py down
"""
import argparse
import math
import sys

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

POSES = {  # left arm joints 1 to 7 [rad]. Taken from POSES in Lesson 39 and REACH in Lesson 40
    "down": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "transport": [0.0, 0.0, 0.0, 1.2, 0.0, 0.0, 0.0],
    "carry": [0.93, -2.3726, -0.4355, 2.3729, 0.387, -0.7903, 1.3904],
    "forward": [-1.5708, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "side": [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0, 0.0],
}
MIRROR = [-1, -1, -1, 1, -1, -1, -1]          # right arm = left arm × these signs
POINTS = 20                                   # the trajectory is sent split into this many points


def smooth(ratio):
    return ratio * ratio * (3.0 - 2.0 * ratio)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("pose", choices=list(POSES))
    parser.add_argument("--seconds", type=float, default=3.0, help="length of the trajectory")
    parser.add_argument("--grip", type=float, help="open the grippers this far [m] (0 ~ 0.044)")
    args = parser.parse_args()

    rclpy.init()
    node = Node("send_pose")
    measured = {}
    node.create_subscription(JointState, "/joint_states", lambda msg: measured.update(zip(msg.name, msg.position)), 10)
    goals = {"left": POSES[args.pose], "right": [value * sign for value, sign in zip(POSES[args.pose], MIRROR)]}
    names = {side: [f"openarm_{side}_joint{i}" for i in range(1, 8)] for side in goals}
    clients = {side: ActionClient(node, FollowJointTrajectory, f"/{side}_joint_trajectory_controller/follow_joint_trajectory") for side in goals}
    for client in clients.values():
        if not client.wait_for_server(timeout_sec=5.0):
            sys.exit("No trajectory server: start trajectory_server.py first")
    while not all(name in measured for side in names for name in names[side]):
        rclpy.spin_once(node, timeout_sec=0.1)                # the current pose is needed to build the trajectory

    futures = {}
    for side, client in clients.items():
        begin = [measured[name] for name in names[side]]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names[side]
        for k in range(1, POINTS + 1):
            ratio = smooth(k / POINTS)
            t = args.seconds * k / POINTS
            point = JointTrajectoryPoint(positions=[a + (b - a) * ratio for a, b in zip(begin, goals[side])])
            point.time_from_start = Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))
            goal.trajectory.points.append(point)
        futures[side] = client.send_goal_async(goal)
    results = {}
    for side, future in futures.items():
        rclpy.spin_until_future_complete(node, future)
        if not future.result().accepted:
            sys.exit(f"{side}: the trajectory was not accepted")
        results[side] = future.result().get_result_async()
    for side, future in results.items():
        rclpy.spin_until_future_complete(node, future)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.05)               # receive the positions after stopping
    print(f"{'Arm':<6} {'Result':<8} {'Max error[°]':>12} {'Joint 1 err[°]':>14} {'Joint 2 err[°]':>14}")
    for side, future in results.items():
        result = future.result().result
        errors = [math.degrees(measured[name] - goal) for name, goal in zip(names[side], goals[side])]
        sign = 1 if side == "left" else -1                    # joints 1 and 2 have the opposite sign on the right arm
        print(f"{'Left' if side == 'left' else 'Right':<6} {'success' if result.error_code == result.SUCCESSFUL else 'failed':<8} "
              f"{max(abs(e) for e in errors):>12.2f} {errors[0] * sign:>14.2f} {errors[1] * sign:>14.2f}")

    if args.grip is not None:
        grips = {side: ActionClient(node, GripperCommand, f"/{side}_gripper_controller/gripper_cmd") for side in goals}
        waits = {}
        for side, client in grips.items():
            client.wait_for_server(timeout_sec=5.0)
            goal = GripperCommand.Goal()
            goal.command.position = args.grip
            waits[side] = client.send_goal_async(goal)
        for side, future in waits.items():
            rclpy.spin_until_future_complete(node, future)
            done = future.result().get_result_async()
            rclpy.spin_until_future_complete(node, done)
            result = done.result().result
            print(f"{'Left' if side == 'left' else 'Right'} gripper: position {result.position * 1000:.1f} mm, reached {'yes' if result.reached_goal else 'no'}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
