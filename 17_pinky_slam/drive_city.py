"""Lesson 17: a driving node that tours Pink City automatically (use it when driving by hand while mapping is a chore).

    source /opt/ros/jazzy/setup.bash
    python3 ~/nvidia-dli-lecture/17_pinky_slam/drive_city.py

It reads the current position from /odom and sends /cmd_vel toward a fixed list of points, one after another.
Route: one lap of the ring road → horizontal road → vertical road → starting point. It takes about 100 seconds.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

START = (-1.05, -0.5)          # Start position of the robot (city coordinates). Start heading is +Y - must match ROBOT_START in pink_city.py
R = 1.05                       # Center line of the ring road
# Points to pass through (city coordinates)
CITY_POINTS = [(-R, 0.75), (-0.75, R), (0.75, R), (R, 0.75), (R, -0.75), (0.75, -R), (-0.75, -R), (-R, -0.75), (-R, -0.1),   # ring road
               (-0.9, 0.0), (0.9, 0.0), (R, 0.2), (R, 0.75), (0.75, R), (0.2, R),                                            # horizontal road
               (0.0, 0.85), (0.0, -0.85), (-0.2, -R), (-0.75, -R), (-R, -0.75), (-R, -0.5)]                                  # vertical road → starting point
# /odom uses coordinates where "the start position is the origin and the start heading is +x". Convert the city points to them.
POINTS = [(y - START[1], -(x - START[0])) for x, y in CITY_POINTS]
SPEED = 0.18                   # Forward speed [m/s]
REACHED = 0.08                 # Go on to the next point when within this distance [m]


class DriveCity(Node):
    def __init__(self):
        super().__init__("drive_city")
        self.index = 0
        self.done = False
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def on_odom(self, message):
        command = Twist()
        if self.index >= len(POINTS):
            self.done = True
        else:
            p, q = message.pose.pose.position, message.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            dx, dy = POINTS[self.index][0] - p.x, POINTS[self.index][1] - p.y
            if math.hypot(dx, dy) < REACHED:
                self.index += 1
                print(f"Passed point {self.index} / {len(POINTS)}", flush=True)
            else:
                error = (math.atan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi      # difference from the goal direction
                command.angular.z = max(-1.5, min(1.5, 2.5 * error))
                command.linear.x = SPEED * max(0.0, 1 - abs(error) / 0.6)                   # if far off, rotate in place first
        self.publisher.publish(command)


def main():
    rclpy.init()
    node = DriveCity()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    for _ in range(10):                                   # stop command
        node.publisher.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.05)
    print("Arrived. The robot has been stopped.", flush=True)


if __name__ == "__main__":
    main()
