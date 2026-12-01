#!/usr/bin/env python3
"""Lesson 42: add an obstacle to MoveIt's planning scene, or remove it.

    python3 42_pl2m_moveit/add_obstacle.py            # add
    python3 42_pl2m_moveit/add_obstacle.py --remove   # remove

MoveIt cannot see inside the simulator. It plans around an object only after you tell it what is where.
"""
import os
import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from obstacle import BOX_CENTER, BOX_SIZE


def main():
    rclpy.init()
    node = Node("add_obstacle")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not client.wait_for_service(timeout_sec=20.0):
        sys.exit("MoveIt is not running: start ros2 launch 42_pl2m_moveit/moveit.launch.py first")
    box = CollisionObject(id="post_and_cup")
    box.header.frame_id = "odom"                             # relative to where the robot started
    if "--remove" in sys.argv:
        box.operation = CollisionObject.REMOVE
    else:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = BOX_CENTER
        pose.orientation.w = 1.0
        box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(BOX_SIZE))]
        box.primitive_poses = [pose]
        box.operation = CollisionObject.ADD
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [box]
    done = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, done)
    what = "removed" if "--remove" in sys.argv else f"added: center {BOX_CENTER}, size {BOX_SIZE}"
    print(f"Obstacle post_and_cup {what}" if done.result().success else "MoveIt did not accept it")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
