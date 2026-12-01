"""Lesson 44: Gives Nav2 a destination and measures how far the arrival position is from the goal.

    python3 44_pl2m_nav/go_to.py drinks              # to the front of the drink station (station names: drinks · consult_1 · consult_2 · home)
    python3 44_pl2m_nav/go_to.py 6.0 -3.0 90         # go to (x, y) on the map and face 90°
    python3 44_pl2m_nav/go_to.py --tour 3            # three laps of drink station → consultation 1 → consultation 2 → start position, measuring the arrival error
    python3 44_pl2m_nav/go_to.py --tour 3 --save tour.json

What it measures
    arrival error    ground truth - goal.  Where the robot really stands at the moment Nav2 says "arrived"
    estimate error   estimate - ground truth.  How far the position AMCL believes (map → base_footprint in /tf) is from the real one
The ground truth (/ground_truth) is known only to the simulator. Here it is used only for scoring.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from booth import STATIONS, angle_difference

STATUS = {GoalStatus.STATUS_SUCCEEDED: "arrived", GoalStatus.STATUS_ABORTED: "aborted", GoalStatus.STATUS_CANCELED: "canceled"}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_error(pose, reference):
    """(distance [m], heading difference [rad]): how far pose is from reference."""
    return math.hypot(pose[0] - reference[0], pose[1] - reference[1]), angle_difference(pose[2], reference[2])


class Base(Node):
    """Moves the base (the mobile part) and reads its position. The docking · mission programs of later lessons build on this class."""

    def __init__(self, name="base"):
        super().__init__(name, parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.odom_msg = self.truth_msg = None
        self._ticked = [None, time.monotonic(), time.monotonic()]             # (last time value seen, when it became that value, when last asked)
        self.create_subscription(Odometry, "/odom", self._on_odom, 50)
        self.create_subscription(Odometry, "/ground_truth", lambda msg: setattr(self, "truth_msg", msg), 50)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def _on_odom(self, msg):
        self.odom_msg = msg

    # --- Time · waiting --------------------------------------------------
    def now(self):
        """Simulator time [s] (/clock). If the clock has not moved for 10 s although it keeps being asked, the simulator has stopped, so exit."""
        value, wall = self.get_clock().now().nanoseconds * 1e-9, time.monotonic()
        if value != self._ticked[0] or wall - self._ticked[2] > 2.0:        # the clock moved, or nobody asked for a while (while the arm works)
            self._ticked = [value, wall, wall]
        else:
            self._ticked[2] = wall
            if wall - self._ticked[1] > 10.0:
                sys.exit("The simulator clock (/clock) has been stopped for 10 s: check that the simulator is running")
        return value

    def spin(self, seconds=0.0):
        """Handle incoming messages for seconds (wall clock). With 0, handle only the backlog."""
        end = time.monotonic() + seconds
        for _ in range(300):                             # backlog: one is handled per call, so call many times (an empty call takes 0.03 ms)
            rclpy.spin_once(self, timeout_sec=0.0)
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_for(self, condition, timeout, what):
        end = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > end:
                sys.exit(f"Gave up waiting for {what}")
            rclpy.spin_once(self, timeout_sec=0.05)

    def ready(self, timeout=60.0):
        """Wait until Nav2 and localization are ready."""
        if not self.nav.wait_for_server(timeout_sec=timeout):
            sys.exit("Nav2 is not running: start ros2 launch 44_pl2m_nav/nav2.launch.py first")
        self.wait_for(lambda: self.odom_msg is not None and self.truth_msg is not None, timeout, "/odom · /ground_truth (simulator)")
        self.wait_for(lambda: self.tf.can_transform("map", "base_footprint", Time()), timeout, "map → base_footprint in /tf (AMCL)")

    # --- Reading the position -------------------------------------------
    def odom(self):
        """Odometry: (x, y, heading[rad]) relative to the start position."""
        p = self.odom_msg.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def speed(self):
        """(forward speed [m/s], turning speed [rad/s]) of the odometry."""
        return self.odom_msg.twist.twist.linear.x, self.odom_msg.twist.twist.angular.z

    def truth(self):
        """Ground truth: (x, y, heading[rad]) in the map frame. Used only for scoring."""
        p = self.truth_msg.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def estimate(self):
        """Estimate: (x, y, heading[rad]) on the map as AMCL believes. map → odom → base_footprint in /tf."""
        t = self.tf.lookup_transform("map", "base_footprint", Time()).transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    # --- Moving ---------------------------------------------------------
    def publish(self, linear, angular):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(linear), float(angular)
        self.cmd.publish(msg)

    def go_to(self, x, y, yaw, timeout=180.0, tries=2, near=None):
        """Give Nav2 a destination and wait until it ends. (result, time taken [s]). If aborted, send once more (same position, so resending is fine).

        With near = (distance [m], time [s]): when the estimated position stays within that distance of the goal without advancing even 2 cm for that time (turning in place is allowed),
        cancel the goal even though Nav2 has not said arrived, and end with "stopped near" (Lesson 45: the range the next mode can take over from).
        """
        start = self.now()
        for attempt in range(tries):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            sent = self.nav.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, sent, timeout_sec=10.0)
            if sent.result() is None or not sent.result().accepted:
                return "not accepted", self.now() - start
            done = sent.result().get_result_async()
            anchor = None                                   # (time, odometry x, y) when it stopped advancing near the goal
            while not done.done():
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.now() - start > timeout:
                    sent.result().cancel_goal_async()
                    return "timed out", self.now() - start
                if near and self.tf.can_transform("map", "base_footprint", Time()):
                    distance, _ = pose_error(self.estimate(), (x, y, yaw))
                    here = self.odom()
                    if distance > near[0]:
                        anchor = None
                    elif anchor is None or math.hypot(here[0] - anchor[1], here[1] - anchor[2]) > 0.02:
                        anchor = (self.now(), here[0], here[1])
                    elif self.now() - anchor[0] >= near[1]:
                        print(f"            Nav2 is {distance * 100:.0f} cm from the goal (estimate) and has not advanced for {near[1]:g} s: canceling the goal", flush=True)
                        cancel = sent.result().cancel_goal_async()          # cancel the goal and wait for the reply that it was canceled
                        rclpy.spin_until_future_complete(self, cancel, timeout_sec=5.0)
                        rclpy.spin_until_future_complete(self, done, timeout_sec=5.0)
                        return "stopped near", self.now() - start
            status = done.result().status
            if status == GoalStatus.STATUS_SUCCEEDED or attempt == tries - 1:
                return STATUS.get(status, f"status {status}"), self.now() - start
            self.get_logger().warning("Nav2 aborted: sending once more")
            self.spin(1.0)

    def arrival(self, goal):
        """Score the arrival position: (ground truth, estimate, arrival error, estimate error)."""
        self.spin(0.3)                                  # receive the newest /tf · ground truth
        truth, estimate = self.truth(), self.estimate()
        return truth, estimate, pose_error(truth, goal), pose_error(estimate, truth)


def show_arrival(goal, truth, estimate, arrival, guess):
    row = lambda name, pose: f"    {name:<16}{pose[0]:8.3f}{pose[1]:8.3f}{math.degrees(pose[2]):12.1f}"
    print(f"    {'':<16}{'x[m]':>8}{'y[m]':>8}{'heading[°]':>12}")
    print(row("Goal", goal))
    print(row("Estimate (AMCL)", estimate))
    print(row("Ground truth", truth))
    print(f"    Arrival error (ground truth - goal): distance {arrival[0] * 100:.1f} cm, heading {math.degrees(arrival[1]):+.1f}°")
    print(f"    Estimate error (estimate - ground truth): distance {guess[0] * 100:.1f} cm, heading {math.degrees(guess[1]):+.1f}°", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("target", nargs="*", help="station name, or x y heading[°]")
    parser.add_argument("--tour", type=int, metavar="N", help="N laps of drink station → consultation 1 → consultation 2 → start position")
    parser.add_argument("--save", metavar="JSON", help="save the --tour results to this file")
    args = parser.parse_args()
    if args.tour is None and len(args.target) not in (1, 3):
        parser.error("give one station name, or the three values x y heading[°]")
    if len(args.target) == 1 and args.target[0] not in STATIONS:
        parser.error(f"the station must be one of {', '.join(STATIONS)}")

    rclpy.init()
    base = Base()
    base.ready()
    if args.tour is None:
        if len(args.target) == 1:
            goal, label = STATIONS[args.target[0]]["goal"], STATIONS[args.target[0]]["label"]
        else:
            goal, label = (float(args.target[0]), float(args.target[1]), math.radians(float(args.target[2]))), "position on the map"
        print(f"Gave Nav2 a destination: {label} ({goal[0]:.2f}, {goal[1]:.2f}, {math.degrees(goal[2]):.0f}°)", flush=True)
        result, seconds = base.go_to(*goal)
        print(f"  →  {result} ({seconds:.1f} s)", flush=True)
        show_arrival(goal, *base.arrival(goal))
    else:
        rows = []
        print(f"{'Lap':>4} {'Destination':<13}{'Result':<10}{'Time[s]':>8}{'Arrival error[cm]':>19}{'Heading[°]':>12}{'Estimate error[cm]':>20}{'Heading[°]':>12}", flush=True)
        for lap in range(1, args.tour + 1):
            for name in ("drinks", "consult_1", "consult_2", "home"):
                goal = STATIONS[name]["goal"]
                result, seconds = base.go_to(*goal)
                truth, estimate, arrival, guess = base.arrival(goal)
                rows.append({"lap": lap, "station": name, "result": result, "seconds": round(seconds, 2), "goal": list(goal),
                             "truth": [round(v, 4) for v in truth], "estimate": [round(v, 4) for v in estimate]})
                print(f"{lap:>4} {name:<13}{result:<10}{seconds:>8.1f}{arrival[0] * 100:>19.1f}{math.degrees(arrival[1]):>+12.1f}"
                      f"{guess[0] * 100:>20.1f}{math.degrees(guess[1]):>+12.1f}", flush=True)
        good = [row for row in rows if row["result"] == "arrived"]
        errors = [pose_error(row["truth"], row["goal"]) for row in good]
        if errors:
            print(f"Arrived {len(good)} / {len(rows)} times.  Arrival error: distance mean {sum(e[0] for e in errors) / len(errors) * 100:.1f} cm · max {max(e[0] for e in errors) * 100:.1f} cm, "
                  f"heading max {max(abs(math.degrees(e[1])) for e in errors):.1f}°", flush=True)
        if args.save:
            with open(args.save, "w") as file:
                json.dump(rows, file, ensure_ascii=False)
            print("Saved:", args.save)
    base.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
