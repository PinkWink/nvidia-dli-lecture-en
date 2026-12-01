#!/usr/bin/env python3
"""Lesson 43: pick up a cup from the table. This is the pick procedure of the original (grasp in warehouse_skills), written out one step at a time.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    python3 43_pl2m_pick/pick_cup.py left                 # the pink cup with the left arm
    python3 43_pl2m_pick/pick_cup.py right                # the blue cup with the right arm
    python3 43_pl2m_pick/pick_cup.py left --no-payload    # do not report the weight to the robot after the pick
    python3 43_pl2m_pick/pick_cup.py left --mass 1.0      # report the cup as 1 kg (match the simulator's --cup-mass)
    python3 43_pl2m_pick/pick_cup.py left --put-back      # lift it, then put it back in place
    python3 43_pl2m_pick/pick_cup.py left --mass 1.0 --compare   # while holding, turn the weight report off and on and compare the hand tip height

Steps
    1. Tell the scene       put the table and cups into the MoveIt planning scene
    2. Open the gripper
    3. Approach start pose  10 cm behind the cup, hand facing forward to grip from the side (pose goal, MoveIt plans the path)
    4. Straight approach    hand tip in a straight line to the cup (Cartesian path)
    5. Close the gripper    command it to close to 12 mm. Blocked by the cup and stopped near 25 mm means gripped
    6. Report the weight    tell the robot (simulator) the weight in the hand. Tell MoveIt the cup is attached to the hand
    7. Lift · retreat       lift 4 cm, pull back 14 cm (Cartesian path)
"""
import argparse
import os
import sys
import time

import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, Constraints, MoveItErrorCodes, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "42_pl2m_moveit"))
from move_arm import BASE, ERRORS, Arm, pose_goal, tip
from scene import CUP_DIAMETER, CUP_HEIGHT, CUP_MASS, CUPS, GRASP, GRASP_FORWARD, TABLE_LEG, TABLE_TOP

FORWARD = Quaternion(x=GRASP_FORWARD[0], y=GRASP_FORWARD[1], z=GRASP_FORWARD[2], w=GRASP_FORWARD[3])


def pose_at(x, y, z):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    pose.orientation = FORWARD
    return pose


def box(name, center, size):
    item = CollisionObject(id=name, operation=CollisionObject.ADD)
    item.header.frame_id = "odom"
    item.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])]
    item.primitive_poses = [Pose()]
    item.primitive_poses[0].position.x, item.primitive_poses[0].position.y, item.primitive_poses[0].position.z = center
    item.primitive_poses[0].orientation.w = 1.0
    return item


def cylinder(name, center, diameter, height):
    item = box(name, center, (0, 0, 0))
    item.primitives = [SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[float(height), float(diameter) / 2])]
    return item


class Picker(Arm):
    def __init__(self):
        super().__init__()
        self.scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.cartesian = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.execute = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.grippers = {side: ActionClient(self, GripperCommand, f"/{side}_gripper_controller/gripper_cmd") for side in ("left", "right")}
        self.payload = self.create_publisher(JointState, "/payload", 10)
        self.measured, self.effort = {}, {}
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10)

    def on_joint_states(self, msg):
        self.measured.update(zip(msg.name, msg.position))
        self.effort.update(zip(msg.name, msg.effort))

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=20.0):
            sys.exit("MoveIt is not running: start ros2 launch 42_pl2m_moveit/moveit.launch.py first")
        done = client.call_async(request)
        rclpy.spin_until_future_complete(self, done)
        return done.result()

    def apply(self, world=(), attached=()):
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = list(world)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = list(attached)
        return self.call(self.scene, ApplyPlanningScene.Request(scene=scene)).success

    def add_scene(self):
        """Tell MoveIt about the table and the two cups."""
        items = [box("table_top", TABLE_TOP["center"], TABLE_TOP["size"]), box("table_leg", TABLE_LEG["center"], TABLE_LEG["size"])]
        items += [cylinder(name, center, CUP_DIAMETER, CUP_HEIGHT) for name, center, _ in CUPS.values()]
        return self.apply(world=items)

    def attach(self, side, name, attach=True):
        """Tell MoveIt the cup is attached to the hand (or detached). Once attached, touching the fingers is not a collision."""
        item = AttachedCollisionObject(link_name=f"openarm_{side}_hand")
        item.object.id = name
        item.object.operation = CollisionObject.ADD if attach else CollisionObject.REMOVE
        item.touch_links = [f"openarm_{side}_hand", f"openarm_{side}_left_finger", f"openarm_{side}_right_finger", tip(side)]
        return self.apply(attached=[item])

    def grip(self, side, opening):
        """Move the gripper to opening [m]. Returns (where it stopped, reached the goal, stalled against something)."""
        goal = GripperCommand.Goal()
        goal.command.position = float(opening)
        self.grippers[side].wait_for_server(timeout_sec=10.0)
        sent = self.grippers[side].send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent)
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self, done)
        result = done.result().result
        return result.position, result.reached_goal, result.stalled

    def straight(self, side, x, y, z, speed=0.3):
        """Move the hand tip in a straight line from where it is to (x, y, z). Returns the fraction of the line it could cover."""
        request = GetCartesianPath.Request()
        request.header.frame_id = BASE
        request.start_state.is_diff = True
        request.group_name, request.link_name = f"{side}_arm", tip(side)
        request.waypoints = [pose_at(x, y, z)]
        request.max_step = 0.01                                   # solve inverse kinematics every 1 cm
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = speed
        answer = self.call(self.cartesian, request)
        if answer.error_code.val != MoveItErrorCodes.SUCCESS or answer.fraction < 0.9:
            return answer.fraction if answer.error_code.val == MoveItErrorCodes.SUCCESS else 0.0
        self.execute.wait_for_server(timeout_sec=10.0)
        sent = self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=answer.solution))
        rclpy.spin_until_future_complete(self, sent)
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self, done)
        return answer.fraction if done.result().result.error_code.val == MoveItErrorCodes.SUCCESS else 0.0

    def to_pose(self, side, x, y, z, tries=3):
        """Send the hand tip to (x, y, z), facing forward to grip from the side (MoveIt plans the path)."""
        where, facing = pose_goal(side, (x, y, z), FORWARD)
        constraints = Constraints(position_constraints=[where], orientation_constraints=[facing])
        for _ in range(tries):
            code = self.move(f"{side}_arm", constraints).error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                return True
        print(f"  Failed: {ERRORS.get(code, code)}")
        return False

    def tell_payload(self, side, mass):
        """Tell the robot (simulator) the weight in the hand. Sent several times."""
        msg = JointState(name=[side], position=[float(mass)])
        for _ in range(5):
            self.payload.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def settle(self, seconds=1.0):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("side", choices=["left", "right"])
    parser.add_argument("--mass", type=float, default=CUP_MASS, help="cup weight to report to the robot [kg]")
    parser.add_argument("--no-payload", action="store_true", help="do not report the weight to the robot after the pick")
    parser.add_argument("--put-back", action="store_true", help="lift it, then put it back in place")
    parser.add_argument("--compare", action="store_true", help="while holding, turn the weight report off and on and compare the hand tip height")
    args = parser.parse_args()
    side = args.side
    name, (cx, cy, cz), _ = CUPS[side]
    z = cz + GRASP["z_offset"]                                    # hand tip height
    finger, follower = f"openarm_{side}_finger_joint1", f"openarm_{side}_finger_joint2"

    rclpy.init()
    arm = Picker()
    print(f"1. Tell the scene: table and cups  →  {'done' if arm.add_scene() else 'failed'}")
    position, _, _ = arm.grip(side, GRASP["open"])
    print(f"2. Open the gripper  →  finger {position * 1000:.1f} mm (second finger {arm.measured.get(follower, 0.0) * 1000:.1f} mm)")
    print(f"3. Approach start pose ({cx + GRASP['pre_offset_x']:.3f}, {cy:.3f}, {z:.3f})  →  ", end="", flush=True)
    if not arm.to_pose(side, cx + GRASP["pre_offset_x"], cy, z):
        sys.exit(1)
    print("arrived")
    fraction = arm.straight(side, cx, cy, z)
    arm.settle(0.5)
    at = arm.tip_pose(side)[0]
    print(f"4. Straight approach {-GRASP['pre_offset_x'] * 100:.0f} cm  →  covered {fraction * 100:.0f} % of the line, hand tip ({at[0]:.3f}, {at[1]:.3f}, {at[2]:.3f})")
    if fraction < 0.9:
        sys.exit("  cannot go in a straight line")
    position, reached, stalled = arm.grip(side, GRASP["close"])
    held = GRASP["close_min"] <= position <= GRASP["close_max"]
    print(f"5. Close the gripper  →  finger stopped at {position * 1000:.1f} mm (second finger {arm.measured.get(follower, 0.0) * 1000:.1f} mm): {'gripped' if held else 'missed'}")
    arm.settle(0.5)
    print(f"   Force on the finger joints: first {arm.effort.get(finger, 0.0):+.1f} N, second {arm.effort.get(follower, 0.0):+.1f} N")
    if not held:
        arm.grip(side, GRASP["open"])
        sys.exit(1)
    if not args.no_payload:
        arm.tell_payload(side, args.mass)
    arm.attach(side, name)
    print(f"6. Report the weight  →  robot: {'not told' if args.no_payload else f'{args.mass:g} kg'}, MoveIt: cup attached to the hand")
    up = arm.straight(side, cx, cy, z + GRASP["lift_z"])
    back = arm.straight(side, cx + GRASP["retreat_x"], cy, z + GRASP["lift_z"])
    print(f"7. Lift {GRASP['lift_z'] * 100:.0f} cm · retreat {-GRASP['retreat_x'] * 100:.0f} cm  →  {up * 100:.0f} % · {back * 100:.0f} % of the line")
    arm.settle(1.5)
    reached, _ = arm.tip_pose(side)
    wanted = (cx + GRASP["retreat_x"], cy, z + GRASP["lift_z"])
    print(f"   Hand tip height {reached[2]:.4f} m (goal {wanted[2]:.4f}, difference {(reached[2] - wanted[2]) * 1000:+.1f} mm),  finger {arm.measured.get(finger, 0.0) * 1000:.1f} mm")
    if args.compare:                                              # same arm pose, change only the reported weight
        import math
        print("   Arm joints 1 ~ 7 [°]: " + " ".join(f"{math.degrees(arm.measured[f'openarm_{side}_joint{i}']):.1f}" for i in range(1, 8)))
        print(f"   {'told [kg]':>12} {'height [m]':>13} {'drop [mm]':>13}")
        first = None
        for mass in (args.mass, args.mass / 2, 0.0, args.mass):
            arm.tell_payload(side, mass)
            arm.settle(2.0)
            height = arm.tip_pose(side)[0][2]
            first = height if first is None else first
            print(f"   {mass:>12.2f} {height:>13.4f} {(first - height) * 1000:>13.1f}")
    if args.put_back:
        arm.straight(side, cx, cy, z + GRASP["lift_z"])
        arm.straight(side, cx, cy, z + 0.004)                     # release 4 mm above
        position, _, _ = arm.grip(side, GRASP["open"])
        arm.attach(side, name, attach=False)
        if not args.no_payload:
            arm.tell_payload(side, 0.0)
        arm.straight(side, cx + GRASP["pre_offset_x"], cy, z)
        print(f"8. Put back in place  →  finger {position * 1000:.1f} mm, weight set back to 0 kg")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
