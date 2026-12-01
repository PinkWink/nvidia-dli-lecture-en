"""Lesson 36: runs the same driving test many times without a human and reports the pass rate.

    python3 36_auto_test/nav_test.py --trials 6

The simulator (pink_city.py --ros2 --sim-control) and Nav2 (Lesson 18) must be running.

One trial
    1. Move     teleport the robot to the start point with /set_entity_state
    2. Tell     tell Nav2 the new position (initialpose), and clear the traces of the last trial from the costmaps
    3. Drive    to the goal with navigate_to_pose
    4. Judge    pass if the "true position" read with /get_entity_state is within --tolerance of the goal
"""
import argparse
import json
import math
import random

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from simulation_interfaces.srv import GetEntityState, SetEntityState

BODY = "/World/pinky/base_footprint"       # the robot body. Used for both reading and moving the position (/World/pinky keeps its value while driving)
# Routes to test: name, start (x, y, heading[deg]), goal (x, y). All in map coordinates [m]
ROUTES = [("Start → Across from HQ", (0.0, 0.0, 0.0), (1.0, -2.1)),
          ("Across from HQ → Start", (1.0, -2.1, 180.0), (0.0, 0.0)),
          ("Start → Intersection", (0.0, 0.0, 0.0), (0.5, -1.05))]
STATUS = {4: "arrived", 5: "canceled", 6: "aborted"}   # status number when navigate_to_pose ends


def map_to_city(x, y, yaw_deg=0.0):
    """Map coordinates → simulator (city) coordinates. Lesson 18: map (x, y) = city (Y + 0.5, -X - 1.05)."""
    return -y - 1.05, x - 0.5, yaw_deg + 90.0


def city_to_map(x, y):
    return y + 0.5, -x - 1.05


class NavTest(Node):
    def __init__(self):
        super().__init__("nav_test", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.get_state = self.create_client(GetEntityState, "/get_entity_state")
        self.set_state = self.create_client(SetEntityState, "/set_entity_state")
        self.clear = [self.create_client(ClearEntireCostmap, f"/{name}/clear_entirely_{name}")
                      for name in ("local_costmap", "global_costmap")]
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.initial = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, latched)
        self.estimate = None                 # robot position that Nav2 (AMCL) believes (map coordinates)

    def on_amcl(self, message):
        self.estimate = (message.pose.pose.position.x, message.pose.pose.position.y)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9      # simulation time [s]

    def wait(self, seconds):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, request, limit=10.0):
        if not client.wait_for_service(timeout_sec=limit):
            raise RuntimeError(f"Service {client.srv_name} not found. Check that the simulator and Nav2 are running.")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=limit)
        if future.result() is None:
            raise RuntimeError(f"Service {client.srv_name} did not answer within {limit:.0f} s.")
        return future.result()

    def true_position(self):
        """The true position of the robot known to the simulator, in map coordinates."""
        answer = self.call(self.get_state, GetEntityState.Request(entity=BODY))
        if answer.result.result != 1:                        # 1 = success
            raise RuntimeError(f"Failed to read the position: {answer.result.error_message}")
        return city_to_map(answer.state.pose.position.x, answer.state.pose.position.y)

    def move_robot(self, x, y, yaw_deg):
        """1. Move: teleports the robot to map coordinates (x, y), then reads back to check that it is really there."""
        city_x, city_y, city_yaw = map_to_city(x, y, yaw_deg)
        request = SetEntityState.Request(entity=BODY)
        request.state.pose.position.x, request.state.pose.position.y = city_x, city_y
        request.state.pose.orientation.z = math.sin(math.radians(city_yaw) / 2)
        request.state.pose.orientation.w = math.cos(math.radians(city_yaw) / 2)
        answer = self.call(self.set_state, request)             # the velocity (twist) goes as 0 = moved while stopped
        if answer.result.result != 1:
            raise RuntimeError(f"Teleport failed: {answer.result.error_message}")
        self.wait(1.0)
        if math.dist(self.true_position(), (x, y)) > 0.05:
            raise RuntimeError("The robot was teleported but is not at that place.")

    def tell_nav2(self, x, y, yaw_deg):
        """2. Tell: tells Nav2 until its localization moves to the new place, then clears the costmaps. Returns True on success."""
        message = PoseWithCovarianceStamped()
        message.header.frame_id = "map"
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        message.pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
        message.pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
        message.pose.covariance[0] = message.pose.covariance[7] = 0.02      # uncertainty of x, y
        message.pose.covariance[35] = 0.02                                  # uncertainty of the heading
        self.estimate, end = None, self.now() + 10.0
        while self.now() < end:
            if self.estimate is not None and math.dist(self.estimate, (x, y)) < 0.10:
                break
            self.initial.publish(message)
            self.wait(0.5)
        else:
            return False
        for client in self.clear:
            self.call(client, ClearEntireCostmap.Request())
        self.wait(1.0)                       # time for the cleared costmaps to fill again with new lidar values
        return True

    def drive(self, x, y, limit):
        """3. Drive: sends the goal and waits until it ends. Returns (status name, time taken[s])."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.w = 1.0
        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("navigate_to_pose not found. Check that Nav2 is running.")
        sent = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=10.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return "rejected", 0.0
        start, result = self.now(), handle.get_result_async()
        while not result.done() and self.now() - start < limit:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not result.done():
            handle.cancel_goal_async()
            self.wait(1.0)
            return "timeout", self.now() - start
        return STATUS.get(result.result().status, str(result.result().status)), self.now() - start

    def trial(self, number, route, jitter, tolerance, limit, rng):
        name, (start_x, start_y, start_yaw), (goal_x, goal_y) = route
        start_x += rng.uniform(-jitter, jitter)
        start_y += rng.uniform(-jitter, jitter)
        self.move_robot(start_x, start_y, start_yaw)
        if self.tell_nav2(start_x, start_y, start_yaw):
            status, seconds = self.drive(goal_x, goal_y, limit)
        else:
            status, seconds = "localization failed", 0.0
        self.wait(1.0)
        error = math.dist(self.true_position(), (goal_x, goal_y))                       # 4. Judge
        estimate_error = math.dist(self.true_position(), self.estimate) if self.estimate else float("nan")
        passed = status == "arrived" and error <= tolerance
        print(f"{number:>3}  {name:<22} {status:<8} {seconds:5.1f} s  to goal {error * 100:5.1f} cm  "
              f"estimate error {estimate_error * 100:4.1f} cm  →  {'pass' if passed else 'fail'}", flush=True)
        return {"trial": number, "route": name, "start": [round(start_x, 3), round(start_y, 3)], "goal": [goal_x, goal_y],
                "status": status, "seconds": round(seconds, 1), "error_m": round(error, 3),
                "estimate_error_m": round(estimate_error, 3), "pass": passed}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--trials", type=int, default=6, help="number of trials (cycles through the 3 routes)")
    parser.add_argument("--tolerance", type=float, default=0.10, help="pass if the robot stops within this distance of the goal [m]")
    parser.add_argument("--jitter", type=float, default=0.0, help="shift the start position by up to this much each time [m]")
    parser.add_argument("--limit", type=float, default=90.0, help="maximum time to wait for one drive [s]")
    parser.add_argument("--seed", type=int, default=0, help="random seed for --jitter")
    parser.add_argument("--out", metavar="JSON", help="save the results to this file")
    args = parser.parse_args()

    rclpy.init()
    node = NavTest()
    rng = random.Random(args.seed)
    print(f"Trials: {args.trials}, pass criterion: arrived + within {args.tolerance * 100:.0f} cm of the goal", flush=True)
    results = [node.trial(k + 1, ROUTES[k % len(ROUTES)], args.jitter, args.tolerance, args.limit, rng)
               for k in range(args.trials)]
    passed = sum(r["pass"] for r in results)
    print(f"Passed {passed}/{len(results)} ({100 * passed / len(results):.0f}%)", flush=True)
    for name in dict.fromkeys(r["route"] for r in results):          # one line per route
        rows = [r for r in results if r["route"] == name]
        arrived = [r for r in rows if r["status"] == "arrived"]
        line = f"  {name:<22} passed {sum(r['pass'] for r in rows)}/{len(rows)}  arrived {len(arrived)}/{len(rows)}"
        if arrived:
            line += (f"  mean {sum(r['seconds'] for r in arrived) / len(arrived):.1f} s"
                     f"  mean to goal {100 * sum(r['error_m'] for r in arrived) / len(arrived):.1f} cm")
        print(line, flush=True)
    if args.out:
        with open(args.out, "w") as file:
            json.dump({"tolerance": args.tolerance, "jitter": args.jitter, "seed": args.seed, "results": results},
                      file, ensure_ascii=False, indent=1)
        print("Result saved:", args.out, flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
