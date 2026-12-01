"""Lesson 47: Compares the cup positions found with the camera (/vision/detections) with the simulator's ground truth.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    python3 47_pl2m_vision/check_cups.py                    # collect 20 images and print the mean error per cup
    python3 47_pl2m_vision/check_cups.py --frames 50 --json result.json

The ground truth is read from /cups/truth (cups, booth coordinates) and /ground_truth (robot, booth coordinates) and converted to the robot frame. Used only for scoring.
"""
import argparse
import json
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage
from warehouse_interfaces.msg import Detection3DArray


class Checker(Node):
    def __init__(self):
        super().__init__("check_cups", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.robot, self.cups, self.rows = None, {}, []
        self.create_subscription(Odometry, "/ground_truth", self.on_robot, 50)
        self.create_subscription(TFMessage, "/cups/truth", self.on_cups, 50)
        self.create_subscription(Detection3DArray, "/vision/detections", self.on_detections, 50)

    def on_robot(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.robot = (p.x, p.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def on_cups(self, msg):
        for item in msg.transforms:
            t = item.transform.translation
            self.cups[item.child_frame_id] = (t.x, t.y, t.z)

    def truth(self, name):
        """Ground truth of a cup relative to the robot (forward, left, height)."""
        (x, y, z), (rx, ry, yaw) = self.cups[name], self.robot
        dx, dy = x - rx, y - ry
        return np.array([dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw), z])

    def on_detections(self, msg):
        if self.robot is None or not self.cups:
            return
        row = {}
        for item in msg.detections:
            if item.has_position and item.label in self.cups:
                p = item.position.point
                row[item.label] = (item.score, np.array([p.x, p.y, p.z]) - self.truth(item.label))
        self.rows.append(row)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=20, help="number of images to collect")
    parser.add_argument("--json", metavar="FILE", help="save the result to this file")
    args = parser.parse_args()
    rclpy.init()
    node = Checker()
    while rclpy.ok() and len(node.rows) < args.frames:
        rclpy.spin_once(node, timeout_sec=0.2)
    print(f"{len(node.rows)} images.  error = position from the camera - ground truth [mm] (robot frame: forward · left · height)")
    print(f"{'cup':<12}{'found':>10}{'score':>9}{'true fwd':>10}{'left':>9}{'err fwd':>11}{'left':>8}{'height':>8}{'horiz.':>10}")
    result = {}
    for name in sorted(node.cups):
        hits = [row[name] for row in node.rows if name in row]
        truth = node.truth(name)
        if not hits:
            print(f"{name:<12}{0:>10}        {truth[0]:>10.3f}{truth[1]:>+9.3f}   not found")
            result[name] = {"found": 0, "truth": truth.tolist()}
            continue
        error = np.mean([e for _, e in hits], axis=0) * 1000.0
        score = float(np.mean([s for s, _ in hits]))
        print(f"{name:<12}{len(hits):>10}{score:>9.2f}{truth[0]:>10.3f}{truth[1]:>+9.3f}{error[0]:>+11.1f}{error[1]:>+8.1f}{error[2]:>+8.1f}{math.hypot(error[0], error[1]):>10.1f}")
        result[name] = {"found": len(hits), "score": score, "truth": truth.tolist(), "error_mm": error.tolist()}
    if args.json:
        with open(args.json, "w") as file:
            json.dump({"frames": len(node.rows), "cups": result}, file, indent=1)
        print("Saved:", args.json)


if __name__ == "__main__":
    main()
