"""Lesson 54: Say a name and the robot finds it and approaches. It uses no map and no model we trained, only the head camera and pretrained models.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    ~/yolo_venv/bin/python 54_pl2m_models/find_go.py "a round white table"                 # find the round white table (consultation table) and go to 1 m in front of it
    ~/yolo_venv/bin/python 54_pl2m_models/find_go.py "a round white table" --stop 1.2      # stop 1.2 m in front
    ~/yolo_venv/bin/python 54_pl2m_models/find_go.py "a round white table" --no-depth      # without the depth sensor: the distance is guessed from the color image
    ~/yolo_venv/bin/python 54_pl2m_models/find_go.py "a round white table" --look-only     # without moving, only whether it is visible now
    ~/yolo_venv/bin/python 54_pl2m_models/find_go.py "a pink table"                        # the drink stand with the pink top: goes to the wrong thing (section 5 of Lesson 54)

What it does (look → move → look again, repeated. It does not look while moving)
    SEARCH    stands still and finds by name in one image. If nothing is found, turns 25° to the left and looks again
    AIM       turns so that the center of the found box comes to the center of the image
    APPROACH  measures the distance, moves forward half of what remains (at most 0.5 m), then looks again
Obstacles are not avoided. If something is in the way, the robot hits it (unlike Nav2 of Lesson 44).
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from try_models import HeadCamera

TURN_SPEED, DRIVE_SPEED = 0.35, 0.15            # turning speed [rad/s], driving speed [m/s]
SEARCH_TURN, SEARCH_LIMIT = math.radians(25.0), 15      # if not found, turn this much and look again. Give up if nothing is found after more than a full turn
AIM_TOLERANCE = math.radians(3.0)               # if the target is within this angle of the image center, do not turn
STEP_LIMIT = 0.5                                # limit on the distance moved in one step [m]
NEAR = 20                                       # of the distances inside the box, the value at this % from the near side is taken as the distance to the object
# Ground truth used for scoring: name → [(what, center (x, y), from center to edge [m])]. The robot's program does not use it
TARGETS = {"a round white table": [("consultation table 1", (6.28, -1.90), 0.30), ("consultation table 2", (6.38, -4.43), 0.30)],
           "a pink table": [("drink stand", (7.65, -1.60), 0.21)]}


class Seeker(HeadCamera):
    """The head camera (HeadCamera of Lesson 54) with wheels added."""

    def __init__(self):
        super().__init__()
        self.odom = None
        self.commands = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom = (p.x, p.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def move(self, linear, angular, done):
        """Moves at that speed until done() is true, then stops. Measured with odometry."""
        while not done():
            self.commands.publish(Twist(linear=Vector3(x=linear), angular=Vector3(z=angular)))
            rclpy.spin_once(self, timeout_sec=0.02)
        for _ in range(10):                                           # sends stop a few times and waits a moment (to take the image standing still)
            self.commands.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.05)
        end = self.get_clock().now().nanoseconds + int(0.6e9)
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_odom(self):
        while self.odom is None:                                      # until odometry arrives
            rclpy.spin_once(self, timeout_sec=0.1)

    def turn(self, angle):
        self.wait_odom()
        start = self.odom[2]
        turned = lambda: abs(math.atan2(math.sin(self.odom[2] - start), math.cos(self.odom[2] - start)))
        self.move(0.0, math.copysign(TURN_SPEED, angle), lambda: turned() >= abs(angle) - 0.02)

    def drive(self, distance):
        self.wait_odom()
        x, y = self.odom[:2]
        self.move(DRIVE_SPEED, 0.0, lambda: math.hypot(self.odom[0] - x, self.odom[1] - y) >= distance - 0.01)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("name", help='name of the thing to find (in English). Example: "a round white table"')
    parser.add_argument("--stop", type=float, default=1.0, help="stop this far in front [m]")
    parser.add_argument("--score", type=float, default=0.25, help="anything below this score is not counted as found")
    parser.add_argument("--no-depth", action="store_true", help="do not use the depth sensor; guess the distance from the color image")
    parser.add_argument("--median", action="store_true", help="for comparison: measure the distance as the median of the center part of the box (like the cups of Lesson 47)")
    parser.add_argument("--look-only", action="store_true", help="without moving, only print whether it is visible now")
    args = parser.parse_args()
    global NEAR
    NEAR = 50 if args.median else NEAR
    rclpy.init()
    robot = Seeker()
    import models
    find = models.Find()
    guess = models.Distance() if args.no_depth else None
    now = lambda: robot.get_clock().now().nanoseconds * 1e-9

    def look():
        """Stands still, takes one image and finds: (score, angle off to the left [rad], distance [m]) or None."""
        color, depth, matrix, _ = robot.frame()
        found = [row for row in find(color, [args.name], threshold=args.score)]
        if not found:
            return None
        _, score, (x1, y1, x2, y2) = found[0]
        u, w, h = (x1 + x2) / 2.0, x2 - x1, y2 - y1
        field = guess(color) if guess else depth
        patch = field[int(y1 + h / 4):int(y2 - h / 4) + 1, int(x1 + w / 4):int(x2 - w / 4) + 1]                # the center part of the box
        patch = patch[np.isfinite(patch) & (patch > 0.05)]
        # For a hollow object like a table, a lot of the background behind it gets into the box. Instead of the median (Lesson 47), the value at 20 % from the near side is used
        return score, math.atan2(matrix[0, 2] - u, matrix[0, 0]), float(np.percentile(patch, NEAR)) if patch.size else float("nan")

    started, turns = now(), 0
    print(f"Looking for: {args.name!r}.  Distance measured by {'guessing from the color image (Distance model)' if guess else 'the depth sensor'}", flush=True)
    while True:
        seen = look()
        if seen is None:
            print(f"[{now() - started:5.1f} s] SEARCH    not visible" + ("" if args.look_only else f": turning left {math.degrees(SEARCH_TURN):.0f}°"), flush=True)
            turns += 1
            if args.look_only or turns > SEARCH_LIMIT:
                break
            robot.turn(SEARCH_TURN)
            continue
        score, bearing, distance = seen
        print(f"[{now() - started:5.1f} s] SEEN      score {score:.2f} · to the left {math.degrees(bearing):+.1f}° · distance {distance:.2f} m", flush=True)
        if args.look_only:
            break
        if abs(bearing) > AIM_TOLERANCE:
            print(f"[{now() - started:5.1f} s] AIM       turning {math.degrees(bearing):+.1f}°", flush=True)
            robot.turn(bearing)
            continue
        if not math.isfinite(distance) or distance <= args.stop + 0.03:
            print(f"[{now() - started:5.1f} s] ARRIVED   stopped {distance:.2f} m in front of it", flush=True)
            break
        step = min((distance - args.stop) * (0.5 if distance - args.stop > 0.2 else 1.0), STEP_LIMIT)
        print(f"[{now() - started:5.1f} s] APPROACH  moving forward {step:.2f} m", flush=True)
        robot.drive(step)
    for _ in range(5):
        rclpy.spin_once(robot, timeout_sec=0.1)
    if robot.robot is not None and args.name in TARGETS:                  # scoring (ground truth): of those matching the name, the one on the side the robot is facing
        x, y, yaw = robot.robot
        off = lambda point: abs(math.atan2(math.sin(math.atan2(point[1] - y, point[0] - x) - yaw), math.cos(math.atan2(point[1] - y, point[0] - x) - yaw)))
        label, point, radius = min(TARGETS[args.name], key=lambda target: off(target[1]))
        print(f"Scoring (ground truth): robot ({x:.2f}, {y:.2f}).  In the facing direction, {label}: {math.hypot(point[0] - x, point[1] - y) - radius:.2f} m to the edge,  {math.degrees(off(point)):.1f}° off that direction", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
