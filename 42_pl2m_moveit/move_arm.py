#!/usr/bin/env python3
"""Lesson 42: give MoveIt a goal and have it execute the path it plans.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    python3 42_pl2m_moveit/move_arm.py left ready                 # to a named pose (group_state in the SRDF)
    python3 42_pl2m_moveit/move_arm.py both carry                 # both arms together
    python3 42_pl2m_moveit/move_arm.py left --shift 0.10 0 0.05   # fingertip 10 cm forward and 5 cm up from where it is now
    python3 42_pl2m_moveit/move_arm.py left --xyz 0.45 0.20 0.80  # fingertip to this position relative to the base
    python3 42_pl2m_moveit/move_arm.py left ready --plan-only     # plan only, do not move

Two kinds of goals
    joint goal  "the angle of each of the 7 joints". A named pose is this kind
    pose goal   "where the fingertip (tcp) is and which way it faces". MoveIt finds the joint angles by inverse kinematics
The fingertip keeps its current orientation. Coordinates are relative to the robot base (base_footprint): x forward, y left, z up.
"""
import argparse
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import BoundingVolume, Constraints, JointConstraint, MoveItErrorCodes, OrientationConstraint, PositionConstraint
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

BASE = "base_footprint"
ERRORS = {value: name for name, value in vars(MoveItErrorCodes).items() if name.isupper() and isinstance(value, int)}


def tip(side):
    return f"openarm_{side}_hand_tcp"                        # fingertip: the point between the two fingers


def named_state(side, pose):
    """A named pose written in the SRDF → joint goal."""
    srdf = ET.parse(Path(get_package_share_directory("mobile_openarm_moveit_config")) / "config/mobile_openarm.srdf")
    state = srdf.find(f"group_state[@group='{side}_arm'][@name='{pose}']")
    if state is None:
        names = sorted({s.get("name") for s in srdf.findall("group_state") if s.get("group") == f"{side}_arm"})
        sys.exit(f"The SRDF has no pose '{pose}'. Available: {', '.join(names)}")
    return [JointConstraint(joint_name=j.get("name"), position=float(j.get("value")), tolerance_above=0.01, tolerance_below=0.01, weight=1.0)
            for j in state.findall("joint")]


def pose_goal(side, position, orientation):
    """A goal that puts the fingertip within 1 mm of position and within 0.02 rad of orientation."""
    where = PositionConstraint(link_name=tip(side), weight=1.0)
    where.header.frame_id = BASE
    center = Pose()
    center.position.x, center.position.y, center.position.z = position
    center.orientation.w = 1.0
    where.constraint_region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])], primitive_poses=[center])
    facing = OrientationConstraint(link_name=tip(side), orientation=orientation, weight=1.0,
                                   absolute_x_axis_tolerance=0.02, absolute_y_axis_tolerance=0.02, absolute_z_axis_tolerance=0.02)
    facing.header.frame_id = BASE
    return where, facing


class Arm(Node):
    def __init__(self):
        super().__init__("move_arm", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.client = ActionClient(self, MoveGroup, "/move_action")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def tip_pose(self, side, wait=5.0):
        """Current fingertip position and orientation (relative to the base). Read from /tf = computed from the measured joint angles."""
        end = time.time() + wait
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.tf.can_transform(BASE, tip(side), Time()):
                t = self.tf.lookup_transform(BASE, tip(side), Time()).transform
                return (t.translation.x, t.translation.y, t.translation.z), t.rotation
        sys.exit("Could not read the fingertip position from /tf: check that moveit.launch.py and the simulator are running")

    def move(self, group, constraints, plan_only=False, speed=0.3):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = group
        request.allowed_planning_time = 8.0
        request.num_planning_attempts = 5
        request.max_velocity_scaling_factor = speed           # fraction of the joint velocity limits to move at
        request.max_acceleration_scaling_factor = speed
        request.start_state.is_diff = True                    # start from the current pose
        request.goal_constraints = [constraints]
        goal.planning_options.plan_only = plan_only
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        if not self.client.wait_for_server(timeout_sec=30.0):
            sys.exit("MoveIt is not running: start ros2 launch 42_pl2m_moveit/moveit.launch.py first")
        sent = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent)
        if not sent.result().accepted:
            sys.exit("MoveIt did not accept the request")
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self, done)
        return done.result().result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("side", choices=["left", "right", "both"])
    parser.add_argument("pose", nargs="?", help="named pose (home, transport, ready, carry, hands_up)")
    parser.add_argument("--xyz", type=float, nargs=3, metavar=("X", "Y", "Z"), help="move the fingertip to this position relative to the base [m]")
    parser.add_argument("--shift", type=float, nargs=3, metavar=("DX", "DY", "DZ"), help="shift the fingertip by this much from where it is now [m]")
    parser.add_argument("--plan-only", action="store_true", help="plan only, do not move")
    parser.add_argument("--speed", type=float, default=0.3, help="fraction of the velocity and acceleration limits to move at (0 to 1)")
    parser.add_argument("--tries", type=int, default=3, help="number of planning attempts when planning fails (OMPL searches randomly and sometimes fails)")
    args = parser.parse_args()
    if sum(value is not None for value in (args.pose, args.xyz, args.shift)) != 1:
        parser.error("give exactly one of: a pose name, --xyz, --shift")
    if args.side == "both" and args.pose is None:
        parser.error("--xyz and --shift work on one arm at a time")

    rclpy.init()
    arm = Arm()
    sides = ["left", "right"] if args.side == "both" else [args.side]
    constraints, wanted = Constraints(), None
    if args.pose:
        for side in sides:
            constraints.joint_constraints += named_state(side, args.pose)
        what = f"{args.pose} pose"
    else:
        position, orientation = arm.tip_pose(args.side)
        wanted = tuple(args.xyz) if args.xyz else tuple(p + d for p, d in zip(position, args.shift))
        where, facing = pose_goal(args.side, wanted, orientation)
        constraints.position_constraints, constraints.orientation_constraints = [where], [facing]
        what = "fingertip to (" + ", ".join(f"{value:.3f}" for value in wanted) + ")"
    group = "both_arms" if args.side == "both" else f"{args.side}_arm"
    for attempt in range(1, args.tries + 1):
        result = arm.move(group, constraints, args.plan_only, args.speed)
        code = result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            break
        print(f"{group}: attempt {attempt} failed ({ERRORS.get(code, str(code))})" + (", planning again" if attempt < args.tries else ""))
    points = result.planned_trajectory.joint_trajectory.points
    print(f"{group}: {what}  →  {'success' if code == MoveItErrorCodes.SUCCESS else 'failed (' + ERRORS.get(code, str(code)) + ')'}")
    if points:
        last = points[-1].time_from_start
        print(f"  {len(points)} trajectory points, trajectory length {last.sec + last.nanosec * 1e-9:.2f} s"
              + (", velocities at every point" if len(points[0].velocities) else ", no velocities")
              + (f", planning time {result.planning_time:.2f} s" if result.planning_time > 0 else ""))
    if wanted and code == MoveItErrorCodes.SUCCESS and not args.plan_only:
        for _ in range(20):
            rclpy.spin_once(arm, timeout_sec=0.05)            # receive the /tf from after it stopped
        reached, _ = arm.tip_pose(args.side)
        error = [(a - b) * 1000 for a, b in zip(reached, wanted)]
        print(f"  fingertip reached ({reached[0]:.3f}, {reached[1]:.3f}, {reached[2]:.3f}),  difference from goal x {error[0]:+.1f} · y {error[1]:+.1f} · z {error[2]:+.1f} mm"
              f"  (distance {math.sqrt(sum(e * e for e in error)):.1f} mm)")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
