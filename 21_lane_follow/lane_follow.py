"""Lesson 21: a ROS 2 node that recognizes the road in the camera image (segmentation) and follows the lane.

    source /opt/ros/jazzy/setup.bash
    python3 ~/nvidia-dli-lecture/21_lane_follow/lane_follow.py
    python3 ~/nvidia-dli-lecture/21_lane_follow/lane_follow.py --ros-args -p speed:=0.2 -p gain:=1.8

Subscribes  /camera/image_raw   sensor_msgs/Image   robot camera (Lesson 15)
Publishes   /cmd_vel            geometry_msgs/Twist  wheel velocity command (Lesson 14)
            /lane/debug         sensor_msgs/Image    the recognized result overlaid in color, with the target point drawn (view it in RViz2)

What it does (for every image)
    1. Shrinks the image to 320 × 180 and feeds it to the Lesson 20 model (road_seg.onnx) → a class number for every pixel
    2. Finds the center line and the right edge of the road in the band (rows 105 ~ 135) that looks about 0.2 ~ 0.3 m ahead of the robot
    3. Steers so that the middle of those two (= the middle of the right lane) comes to the center of the image

Requires: python3-opencv, python3-numpy (already there if ROS 2 is installed). PyTorch is not used.
"""
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.abspath(os.path.join(HERE, "..", "work", "road_model", "road_seg.onnx"))
WIDTH, HEIGHT, MEAN, STD = 320, 180, 0.5, 0.25            # same values as train.py in Lesson 20
ROAD, LANE = 2, 3                                         # class numbers: 2 road, 3 center line, 4 crosswalk (2 or higher = where cars drive)
ROWS = (105, 135)                                         # band where the target is searched (rows of the model output). About 0.2 ~ 0.3 m ahead of the robot
LANE_WIDTH = 190.0                                        # width that one lane (0.2 m) takes at that distance [pixels]
PALETTE = np.array([(40, 40, 48), (232, 150, 190), (90, 96, 110), (250, 204, 60), (255, 255, 255)], dtype=np.uint8)   # RGB


def segment(net, rgb):
    """One RGB image → class number image (180 × 320)."""
    small = cv2.resize(rgb, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
    x = ((small.astype(np.float32) / 255.0 - MEAN) / STD).transpose(2, 0, 1)[None]
    net.setInput(x)
    return net.forward()[0].argmax(0).astype(np.uint8)


def lane_target(mask):
    """Finds which column of the image is the middle of the right lane → (target column, center line column or None, road right edge column). None if not found."""
    band = mask[ROWS[0]:ROWS[1]]
    drivable = band >= ROAD
    if drivable.sum() < 200:
        return None                                       # the road is hardly visible
    columns = np.arange(WIDTH)
    road_columns = drivable.sum(0) > (ROWS[1] - ROWS[0]) * 0.4       # columns where 40 % or more of the band is road
    if not road_columns.any():
        return None
    yellow = band == LANE
    if yellow.sum() >= 12:                                # center line visible: aim at the middle of the center line and the right edge of the road
        lane_x = float((yellow.sum(0) * columns).sum() / yellow.sum())
        right = columns[road_columns & (columns > lane_x)]
        right_x = min(float(right.max()) if len(right) else lane_x + LANE_WIDTH, lane_x + LANE_WIDTH + 10.0)
        return (lane_x + right_x) / 2.0, lane_x, right_x
    left_x, right_x = float(columns[road_columns].min()), float(columns[road_columns].max())
    if right_x - left_x < 30:
        return None
    if right_x < WIDTH - 2:                               # no center line, but the right edge of the road is visible: half a lane width inside the edge
        return right_x - LANE_WIDTH / 2.0, None, right_x
    return left_x + LANE_WIDTH * 1.5, None, right_x       # only the left edge is visible: one and a half lanes from the left edge


class LaneFollow(Node):
    def __init__(self):
        super().__init__("lane_follow")
        self.speed = self.declare_parameter("speed", 0.15).value        # forward speed [m/s]
        self.gain = self.declare_parameter("gain", 1.6).value           # turning speed when the target is at the edge of the image [rad/s]
        model = self.declare_parameter("model", MODEL).value
        if not os.path.exists(model):
            raise SystemExit(f"Model not found: {model}\nRun first:  ~/isaacsim/python.sh 20_road_segmentation/train.py")
        self.net = cv2.dnn.readNetFromONNX(model)
        self.error = 0.0                                  # offset of the last seen target (-1 left edge ~ +1 right edge)
        self.count = 0
        self.lost = 0
        self.command = self.create_publisher(Twist, "/cmd_vel", 10)
        self.debug = self.create_publisher(Image, "/lane/debug", 1)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_timer(2.0, self.report)
        self.get_logger().info(f"Model {os.path.basename(model)}, speed {self.speed} m/s, gain {self.gain}. Waiting for /camera/image_raw.")

    def on_image(self, message):
        if message.encoding not in ("rgb8", "bgr8"):
            self.get_logger().warn(f"Unsupported image format: {message.encoding}", once=True)
            return
        image = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step // 3, 3)[:, :message.width]
        rgb = image if message.encoding == "rgb8" else image[:, :, ::-1]
        mask = segment(self.net, rgb)
        target = lane_target(mask)
        if target is not None:
            self.error = (target[0] - WIDTH / 2) / (WIDTH / 2)
            self.lost = 0
        else:
            self.lost += 1
        command = Twist()
        if self.lost < 30:                                # while briefly lost, keep the last direction. Stop if lost for long
            command.angular.z = float(np.clip(-self.gain * self.error, -1.5, 1.5))     # target on the right (+) → turn right (-)
            command.linear.x = float(self.speed * max(0.35, 1.0 - abs(self.error)))   # the more it has to turn, the slower
        self.command.publish(command)
        self.count += 1
        if self.debug.get_subscription_count() > 0:
            self.publish_debug(message, rgb, mask, target)

    def publish_debug(self, message, rgb, mask, target):
        """Overlays the recognized result on the image in color and draws the band · center line · road edge · target point."""
        small = cv2.resize(rgb, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
        view = cv2.addWeighted(small, 0.45, PALETTE[mask], 0.55, 0.0)
        view = cv2.resize(view, (WIDTH * 2, HEIGHT * 2), interpolation=cv2.INTER_NEAREST)
        y0, y1 = ROWS[0] * 2, ROWS[1] * 2
        cv2.rectangle(view, (0, y0), (WIDTH * 2 - 1, y1), (255, 255, 255), 1)
        if target is not None:
            x, lane_x, right_x = target
            if lane_x is not None:
                cv2.line(view, (int(lane_x * 2), y0 - 8), (int(lane_x * 2), y1 + 8), (250, 204, 60), 3)
            cv2.line(view, (int(right_x * 2), y0 - 8), (int(right_x * 2), y1 + 8), (255, 255, 255), 3)
            cv2.line(view, (WIDTH, HEIGHT * 2 - 1), (int(x * 2), (y0 + y1) // 2), (214, 72, 140), 4)
            cv2.circle(view, (int(x * 2), (y0 + y1) // 2), 9, (214, 72, 140), -1)
            cv2.circle(view, (int(x * 2), (y0 + y1) // 2), 9, (255, 255, 255), 2)
        out = Image()
        out.header = message.header
        out.height, out.width, out.encoding, out.step = view.shape[0], view.shape[1], "rgb8", view.shape[1] * 3
        out.data = view.tobytes()
        self.debug.publish(out)

    def report(self):
        if self.count:
            state = "Lane following" if self.lost < 30 else "Road lost, stopped"
            self.get_logger().info(f"{state}: {self.count / 2.0:.0f} images/s, offset {self.error:+.2f}")
        self.count = 0

    def stop(self):
        try:                                              # may already be closed after Ctrl+C
            for _ in range(5):                            # a single message can be missed, so send five, slightly apart
                self.command.publish(Twist())
                time.sleep(0.05)
        except Exception:
            pass


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # we catch Ctrl+C ourselves and send a stop command before exiting
    node = LaneFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:                                     # ignore errors that overlap with Ctrl+C, report any other error as is
        if rclpy.ok():
            raise
    node.stop()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
