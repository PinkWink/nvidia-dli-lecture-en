"""Lesson 22: a ROS 2 node that, given place names, drives there while keeping to its lane.

    source /opt/ros/jazzy/setup.bash
    python3 ~/nvidia-dli-lecture/22_city_mission/city_driver.py pinklab park         # stop by PinkLAB, then go to the park
    python3 ~/nvidia-dli-lecture/22_city_mission/city_driver.py apartment
    python3 ~/nvidia-dli-lecture/22_city_mission/city_driver.py --list               # list of places

It combines three things.
    Where am I         the map → base_footprint pose published by AMCL (Lesson 18)
    Which way to go    shortest path search on the road network (5 intersections · 8 roads)
    How to drive       between intersections, lane following with the camera (Lesson 21); inside an intersection, follow a fixed curve using the position on the map

Subscribes  /camera/image_raw, tf (map → base_footprint)
Publishes   /cmd_vel, /lane/debug
"""
import heapq
import math
import os
import time
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "21_lane_follow"))
import cv2
from lane_follow import HEIGHT, MODEL, PALETTE, ROWS, WIDTH, lane_target, segment

# ---------------------------------------------------------------- road network of the city (city coordinates, unit m)
RING, CORNER, LANE = 1.05, 0.30, 0.10          # distance to the ring road center line, corner radius, distance to the middle of a lane
START = (-1.05, -0.5, 90.0)                    # where the robot stood when the map was made = origin of the map coordinates (Lesson 17)
NODES = {"center": (0.0, 0.0), "north": (0.0, RING), "south": (0.0, -RING), "east": (RING, 0.0), "west": (-RING, 0.0)}      # intersections
ZONE = {"center": 0.48, "north": 0.36, "south": 0.36, "east": 0.36, "west": 0.36}                                          # radius counted as the intersection
PLACES = {            # place name → a point on the road in front of it
    "pinklab": (0.525, 0.0),        # in front of the head office (center ~ east road)
    "academy": (-0.655, 0.0),       # in front of Pink Academy (center ~ west road)
    "park": (0.0, -0.525),          # beside the park (center ~ south road)
    "apartment": (RING, -0.55),     # beside the apartments (east ~ south ring road)
}


def _ring_edge(a, b, corner, start_angle):
    """One section of the ring road: intersection a → straight → corner (quarter circle) → straight → intersection b."""
    points = [NODES[a]]
    for k in range(0, 19):
        r = math.radians(start_angle - 90.0 * k / 18)                # goes clockwise
        points.append((corner[0] + CORNER * math.cos(r), corner[1] + CORNER * math.sin(r)))
    points.append(NODES[b])
    return points


s = RING - CORNER
EDGES = {             # road name → (start intersection, end intersection, points of the center line)
    "center-west": ("center", "west", [NODES["center"], NODES["west"]]),
    "center-north": ("center", "north", [NODES["center"], NODES["north"]]),
    "center-east": ("center", "east", [NODES["center"], NODES["east"]]),
    "center-south": ("center", "south", [NODES["center"], NODES["south"]]),
    "west-north": ("west", "north", _ring_edge("west", "north", (-s, s), 180.0)),
    "north-east": ("north", "east", _ring_edge("north", "east", (s, s), 90.0)),
    "east-south": ("east", "south", _ring_edge("east", "south", (s, -s), 0.0)),
    "south-west": ("south", "west", _ring_edge("south", "west", (-s, -s), -90.0)),
}


def _dense(points, step=0.01):
    """Fills in between the points at 1 cm spacing → (N, 2) array and the cumulative distance to each point."""
    out = [np.array(points[0], float)]
    for p, q in zip(points[:-1], points[1:]):
        p, q = np.array(p, float), np.array(q, float)
        n = max(1, int(np.linalg.norm(q - p) / step))
        out += [p + (q - p) * k / n for k in range(1, n + 1)]
    out = np.array(out)
    return out, np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(out, axis=0), axis=1))])


LINES = {name: _dense(points) for name, (_, _, points) in EDGES.items()}
LENGTH = {name: float(LINES[name][1][-1]) for name in EDGES}


def right_of(d):
    """The direction to the right of the travel direction d."""
    return np.array([d[1], -d[0]])


def locate(xy, edge=None):
    """The road nearest to a point, and the distance from the start of that road → (road name, distance, offset from the road)."""
    best = None
    for name in ([edge] if edge else EDGES):
        line, dist = LINES[name]
        k = int(np.argmin(np.linalg.norm(line - np.array(xy), axis=1)))
        off = float(np.linalg.norm(line[k] - np.array(xy)))
        if best is None or off < best[2]:
            best = (name, float(dist[k]), off)
    return best


def tangent(edge, along, direction):
    """Travel direction at a point on a road (unit vector). direction: +1 start → end, -1 end → start."""
    line, dist = LINES[edge]
    k = int(np.clip(np.searchsorted(dist, along), 1, len(line) - 1))
    t = line[k] - line[k - 1]
    return direction * t / np.linalg.norm(t)


def end_node(edge, direction):
    return EDGES[edge][1] if direction > 0 else EDGES[edge][0]


def plan(edge, along, direction, place):
    """Shortest path (no U-turn) from the current (road, position, direction) to the place → [(road, direction), …]. The first item is the road being driven now."""
    goal_edge, goal_along, _ = locate(PLACES[place])
    remaining = LENGTH[edge] - along if direction > 0 else along
    ahead = (goal_along - along) * direction
    if goal_edge == edge and ahead > 0.02:
        return [(edge, direction)]                                    # it is ahead on the same road
    queue, seen, count = [(remaining, 0, [(edge, direction)], False)], set(), 0
    while queue:
        cost, _, path, done = heapq.heappop(queue)
        if done:
            return path                                               # the first one popped is the shortest path
        last_edge, last_dir = path[-1]
        if (last_edge, last_dir) in seen:
            continue
        seen.add((last_edge, last_dir))
        node = end_node(last_edge, last_dir)
        for name, (a, b, _) in EDGES.items():
            if name == last_edge or node not in (a, b):
                continue                                              # do not go back the way we came
            d = 1 if a == node else -1
            count += 1
            if name == goal_edge:
                reach = goal_along if d > 0 else LENGTH[name] - goal_along
                heapq.heappush(queue, (cost + reach, count, path + [(name, d)], True))
            heapq.heappush(queue, (cost + LENGTH[name], count + 1000000, path + [(name, d)], False))
    return None


def crossing(node, position, d_in, d_out):
    """Curve through an intersection: current position → entrance of the right lane of the exit road. (points of a Bezier curve)"""
    center = np.array(NODES[node])
    exit_point = center + d_out * (ZONE[node] + 0.04) + right_of(d_out) * LANE
    if abs(float(np.dot(d_in, d_out))) > 0.9:                         # straight
        corner = center + right_of(d_in) * LANE
    else:                                                             # right turn · left turn: the point where the incoming lane and the exit lane meet
        corner = center + right_of(d_in) * LANE + right_of(d_out) * LANE
    t = np.linspace(0.0, 1.0, 25)[:, None]
    return (1 - t) ** 2 * np.array(position) + 2 * (1 - t) * t * corner + t ** 2 * exit_point


def turn_name(d_in, d_out):
    cross = d_in[0] * d_out[1] - d_in[1] * d_out[0]
    return "straight" if abs(cross) < 0.3 else "left turn" if cross > 0 else "right turn"


def map_to_city(x, y, yaw):
    """Map coordinates (start point is the origin, initial heading is +x) → city coordinates."""
    a = math.radians(START[2])
    return START[0] + x * math.cos(a) - y * math.sin(a), START[1] + x * math.sin(a) + y * math.cos(a), yaw + a


class CityDriver(Node):
    def __init__(self, places):
        super().__init__("city_driver", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.speed = self.declare_parameter("speed", 0.15).value
        self.gain = self.declare_parameter("gain", 1.6).value
        self.net = cv2.dnn.readNetFromONNX(self.declare_parameter("model", MODEL).value)
        self.todo = list(places)
        self.route, self.state, self.path, self.error, self.wait_until = None, "ready", None, 0.0, None
        self.pose = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.command = self.create_publisher(Twist, "/cmd_vel", 10)
        self.debug = self.create_publisher(Image, "/lane/debug", 1)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_timer(3.0, self.report)
        self.get_logger().info("Places to visit: " + " → ".join(self.todo) + ". Waiting for the position (map → base_footprint) and the camera image.")

    # ------------------------------------------------------------ position
    def read_pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time()).transform
        except Exception:
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return map_to_city(t.translation.x, t.translation.y, yaw)

    # ------------------------------------------------------------ for every image
    def on_image(self, message):
        pose = self.read_pose()
        if pose is None or message.encoding not in ("rgb8", "bgr8"):
            return
        self.pose = pose
        position, heading = np.array(pose[:2]), np.array([math.cos(pose[2]), math.sin(pose[2])])
        image = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step // 3, 3)[:, :message.width]
        rgb = image if message.encoding == "rgb8" else image[:, :, ::-1]
        mask = segment(self.net, rgb)
        target = lane_target(mask)
        command = Twist()

        if self.state == "ready":
            self.start_next(position, heading)
        elif self.state == "arrived":
            if self.get_clock().now().nanoseconds * 1e-9 >= self.wait_until:
                self.start_next(position, heading)
        elif self.state == "Lane following":
            edge, direction = self.route[0]
            node = end_node(edge, direction)
            if len(self.route) == 1 and self.arrived(position, edge, direction):
                self.get_logger().info(f"Arrived: {self.goal}  (city coordinates {position[0]:+.2f}, {position[1]:+.2f})")
                self.state, self.wait_until = "arrived", self.get_clock().now().nanoseconds * 1e-9 + 2.0
            elif len(self.route) > 1 and np.linalg.norm(position - np.array(NODES[node])) < ZONE[node]:
                d_in = tangent(edge, LENGTH[edge] if direction > 0 else 0.0, direction)
                next_edge, next_dir = self.route[1]
                d_out = tangent(next_edge, 0.0 if next_dir > 0 else LENGTH[next_edge], next_dir)
                self.path, self.index = crossing(node, position, d_in, d_out), 0
                self.state = "Crossing intersection"
                self.get_logger().info(f"Intersection '{node}': {turn_name(d_in, d_out)} → {next_edge}")
            else:                                                     # lane following from Lesson 21
                if target is not None:
                    self.error = (target[0] - WIDTH / 2) / (WIDTH / 2)
                command.angular.z = float(np.clip(-self.gain * self.error, -1.5, 1.5))
                command.linear.x = float(self.speed * max(0.35, 1.0 - abs(self.error)))
        if self.state == "Crossing intersection":                                 # follow the fixed curve using the position on the map
            while self.index < len(self.path) - 1 and np.linalg.norm(self.path[self.index] - position) < 0.10:
                self.index += 1                                       # aim at the point 0.1 m ahead
            aim = self.path[self.index] - position
            turn = (math.atan2(aim[1], aim[0]) - pose[2] + math.pi) % (2 * math.pi) - math.pi
            command.angular.z = float(np.clip(2.5 * turn, -1.6, 1.6))
            command.linear.x = float(self.speed * max(0.25, 1.0 - abs(turn) / 0.8))
            if self.index >= len(self.path) - 1 and np.linalg.norm(aim) < 0.06:
                self.route.pop(0)
                self.state, self.error = "Lane following", 0.0
        self.command.publish(command)
        if self.debug.get_subscription_count() > 0:
            self.publish_debug(message, rgb, mask, target)

    def start_next(self, position, heading):
        """Finds the path to the next place."""
        if not self.todo:
            self.get_logger().info("Visited every place. Done.")
            self.state = "done"
            return
        self.goal = self.todo.pop(0)
        edge, along, off = locate(position)
        direction = 1 if float(np.dot(tangent(edge, along, 1), heading)) > 0 else -1
        self.route = plan(edge, along, direction, self.goal)
        nodes = [end_node(e, d) for e, d in self.route[:-1]]
        self.get_logger().info(f"Departing → {self.goal}: now on road '{edge}', intersections to pass " + (" → ".join(nodes) if nodes else "none"))
        self.state = "Lane following"

    def arrived(self, position, edge, direction):
        """Is this the moment of passing the place: the remaining distance to the place along the travel direction is 0 or less."""
        place = np.array(PLACES[self.goal])
        along = locate(place, edge)[1]
        return float(np.dot(place - position, tangent(edge, along, direction))) <= 0.0 and np.linalg.norm(place - position) < 0.3

    def publish_debug(self, message, rgb, mask, target):
        small = cv2.resize(rgb, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
        view = cv2.resize(cv2.addWeighted(small, 0.45, PALETTE[mask], 0.55, 0.0), (WIDTH * 2, HEIGHT * 2), interpolation=cv2.INTER_NEAREST)
        if self.state == "Lane following" and target is not None:
            y = (ROWS[0] + ROWS[1])
            cv2.line(view, (WIDTH, HEIGHT * 2 - 1), (int(target[0] * 2), y), (214, 72, 140), 4)
            cv2.circle(view, (int(target[0] * 2), y), 9, (214, 72, 140), -1)
        color = {"Lane following": (60, 170, 90), "Crossing intersection": (60, 110, 220)}.get(self.state, (120, 120, 130))
        cv2.rectangle(view, (0, 0), (WIDTH * 2 - 1, 34), color, -1)
        label = {"Lane following": "LANE FOLLOW (camera)", "Crossing intersection": "INTERSECTION (map position)", "arrived": "ARRIVED"}.get(self.state, "...")
        cv2.putText(view, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        out = Image()
        out.header = message.header
        out.height, out.width, out.encoding, out.step = view.shape[0], view.shape[1], "rgb8", view.shape[1] * 3
        out.data = view.tobytes()
        self.debug.publish(out)

    def report(self):
        if self.pose is not None and self.state in ("Lane following", "Crossing intersection"):
            self.get_logger().info(f"{self.state}: position ({self.pose[0]:+.2f}, {self.pose[1]:+.2f}), goal {self.goal}")

    def stop(self):
        try:
            for _ in range(5):                            # a single message can be missed, so send five, slightly apart
                self.command.publish(Twist())
                time.sleep(0.05)
        except Exception:
            pass


def main():
    names = [a for a in sys.argv[1:] if not a.startswith("-")]
    if "--list" in sys.argv or not names:
        print("Places:", ", ".join(f"{k} {v}" for k, v in PLACES.items()))
        print("Usage: python3 city_driver.py pinklab park")
        return
    unknown = [n for n in names if n not in PLACES]
    if unknown:
        raise SystemExit(f"Unknown place: {', '.join(unknown)}. Known places: {', '.join(PLACES)}")
    rclpy.init(args=[sys.argv[0]] + [a for a in sys.argv[1:] if a.startswith("-") or a not in names],
               signal_handler_options=SignalHandlerOptions.NO)          # we catch Ctrl+C ourselves and send a stop command before exiting
    node = CityDriver(names)
    try:
        while rclpy.ok() and node.state != "done":
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    node.stop()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
