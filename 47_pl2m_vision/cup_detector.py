"""Lesson 47: Finds cups in the head camera image (YOLO), gets their position relative to the robot from depth, and publishes it on /vision/detections.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash            # message type warehouse_interfaces/Detection3DArray
    ~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py                     # publish as they are found
    ~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py --print             # print the found cups every second
    ~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py --save cups.png     # save one image with boxes drawn on the found cups
    ~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py --window            # show the camera image in a window
    ~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py --timing            # print the time to process one image, stage by stage (Lesson 49)
    ~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py --surface           # for comparison: publish the point on the visible surface, without going in by the radius

Run it with the Python of the virtual environment where YOLO is installed (Lesson 28), and source ROS 2 in that terminal.
It uses only the color image, the depth image, the lens values (camera_info) and where the camera is mounted on the robot (/tf). It does not use the simulator's ground truth.
    color image → boxes and names            YOLO (trained on the data from make_dataset.py)
    box + depth → point in the camera frame  locate.py
    camera frame → robot frame               base_footprint → head_camera_optical_frame from /tf
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from warehouse_interfaces.msg import Detection3D, Detection3DArray

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from locate import CUP_RADIUS, cup_center

BASE, OPTICAL = "base_footprint", "head_camera_optical_frame"
WEIGHTS = os.path.join(HERE, "..", "work", "cup_train", "cups", "weights", "best.pt")
COLORS = {"cup_pink": (200, 90, 255), "cup_blue": (255, 160, 60), "cup_yellow": (60, 220, 255)}       # drawing colors (B, G, R)


def matrix_from(transform):
    """A transform from /tf → 4 × 4 matrix."""
    q, t = transform.rotation, transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    matrix = np.eye(4)
    matrix[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    matrix[:3, 3] = [t.x, t.y, t.z]
    return matrix


class CupDetector(Node):
    def __init__(self, weights, push=CUP_RADIUS, confidence=0.5, device=None, show=False, save=None, window=False, timing=False):
        super().__init__("cup_detector", parameter_overrides=[Parameter("use_sim_time", value=True)])
        from ultralytics import YOLO
        self.model, self.confidence, self.device = YOLO(weights, task="detect"), confidence, device
        self.model.predict(np.zeros((480, 640, 3), np.uint8), device=device, verbose=False)      # the first run takes long, so run it once in advance
        self.push, self.show, self.save, self.window = push, show, save, window
        self.matrix = self.base_from_camera = None
        self.waiting = {}                                                      # stamp → the color image · depth image of that stamp
        self.frames, self.spent, self.shown, self.found = 0, 0.0, None, []
        self.timing, self.stages = timing, np.zeros(6)                         # sum of the time spent per stage [s]
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(Detection3DArray, "/vision/detections", 10)
        self.picture = self.create_publisher(Image, "/vision/cups_image", 2)   # image with boxes drawn on the found cups (view it with rqt_image_view)
        self.create_subscription(CameraInfo, "/head_camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/head_camera/depth", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, "/head_camera/image_raw", self.on_image, qos_profile_sensor_data)

    def on_info(self, msg):
        self.matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)          # lens values: focal length and image center [pixels]

    def on_depth(self, msg):
        self.pair((msg.header.stamp.sec, msg.header.stamp.nanosec), depth=np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width))

    def on_image(self, msg):
        self.pair((msg.header.stamp.sec, msg.header.stamp.nanosec), color=msg)

    def pair(self, stamp, **part):
        """Color and depth arrive separately. Process them once the two with the same stamp are both here (which one arrives first is not fixed)."""
        self.waiting.setdefault(stamp, {}).update(part)
        for old in sorted(self.waiting)[:-5]:                                  # keep only the latest five that found no partner
            del self.waiting[old]
        if len(self.waiting[stamp]) == 2:
            both = self.waiting.pop(stamp)
            self.detect(both["color"], both["depth"])

    def detect(self, msg, depth):
        if self.matrix is None:
            return
        if self.base_from_camera is None:                                      # where the camera is mounted does not change, so read it only once
            if not self.tf.can_transform(BASE, OPTICAL, Time()):
                return
            self.base_from_camera = matrix_from(self.tf.lookup_transform(BASE, OPTICAL, Time()).transform)
        started = time.monotonic()
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
        picture = np.ascontiguousarray(image[:, :, ::-1])                      # YOLO and OpenCV take B, G, R order
        converted = time.monotonic()
        result = self.model.predict(picture, conf=self.confidence, device=self.device, verbose=False)[0]
        predicted = time.monotonic()
        out = Detection3DArray()
        out.header.stamp, out.header.frame_id = msg.header.stamp, BASE         # the stamp is when the image was taken
        self.found = []
        for box, number, score in zip(result.boxes.xyxy.cpu().numpy(), result.boxes.cls.int().tolist(), result.boxes.conf.tolist()):
            item = Detection3D(label=self.model.names[number], score=float(score), track_id=-1, camera="head_camera")
            item.bbox_xyxy = [float(v) for v in box]
            center = cup_center(box, depth, self.matrix, self.base_from_camera, self.push)
            if center is not None:
                item.has_position = True
                item.position = PointStamped()
                item.position.header.stamp, item.position.header.frame_id = msg.header.stamp, BASE
                item.position.point.x, item.position.point.y, item.position.point.z = (float(v) for v in center)
            out.detections.append(item)
            self.found.append((item.label, float(score), box, center))
        self.publisher.publish(out)
        self.frames, self.spent = self.frames + 1, self.spent + time.monotonic() - started
        speed = result.speed                                                   # measured by YOLO [ms]: preprocess · inference · postprocess
        self.stages += [converted - started, speed["preprocess"] / 1000.0, speed["inference"] / 1000.0, speed["postprocess"] / 1000.0,
                        predicted - converted, time.monotonic() - predicted]
        watched = self.picture.get_subscription_count() > 0                    # draw and publish only when someone is watching
        if self.window or self.save or watched:
            for label, score, box, center in self.found:
                x1, y1, x2, y2 = (int(v) for v in box)
                cv2.rectangle(picture, (x1, y1), (x2, y2), COLORS.get(label, (255, 255, 255)), 2)
                color = COLORS.get(label, (255, 255, 255))
                cv2.putText(picture, f"{label.replace('cup_', '')} {score:.2f}", (x1 - 12, y1 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
                if center is not None:                                         # below the box: position relative to the robot (forward, left) [m]
                    cv2.putText(picture, f"{center[0]:.2f}, {center[1]:+.2f}", (x1 - 22, y2 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
            if watched:
                self.picture.publish(Image(header=msg.header, height=msg.height, width=msg.width, encoding="bgr8", step=3 * msg.width, data=picture.tobytes()))
            if self.window:
                cv2.imshow("head_camera", picture)
                cv2.waitKey(1)
            if self.save and self.found:
                cv2.imwrite(self.save, picture)
                print(f"Saved: {self.save} ({len(self.found)} cups)", flush=True)
                self.save = None
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.show and (self.shown is None or now - self.shown >= 1.0):
            found = ",  ".join(f"{label} {score:.2f} forward {center[0]:.3f} · left {center[1]:+.3f} · height {center[2]:.3f} m" if center is not None else f"{label} {score:.2f} (no depth)"
                               for label, score, _, center in sorted(self.found, key=lambda item: item[0])) or "no cups"
            print(f"[{now:8.1f}s] {self.frames} images, {self.spent / self.frames * 1000:.0f} ms per image:  {found}", flush=True)
            if self.timing:
                convert, before, inference, after, predict, rest = self.stages / self.frames * 1000.0
                print(f"            image conversion {convert:.1f} ms · YOLO {predict:.1f} ms (preprocess {before:.1f} · inference {inference:.1f} · postprocess {after:.1f} · other {predict - before - inference - after:.1f}) · "
                      f"position and publishing {rest:.1f} ms", flush=True)
            self.shown, self.frames, self.spent, self.stages = now, 0, 0.0, np.zeros(6)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", default=WEIGHTS, help="trained model file")
    parser.add_argument("--surface", action="store_true", help="for comparison: publish the point on the visible surface as it is (without going in by the radius)")
    parser.add_argument("--confidence", type=float, default=0.5, help="drop detections with a score below this")
    parser.add_argument("--device", help="where to run YOLO: cpu or 0 (GPU). If not given, the GPU when there is one")
    parser.add_argument("--print", action="store_true", dest="show", help="print the found cups every second")
    parser.add_argument("--timing", action="store_true", help="print the time to process one image, stage by stage (shown together with --print)")
    parser.add_argument("--save", metavar="PNG", help="save one image with boxes drawn on the found cups")
    parser.add_argument("--window", action="store_true", help="show the camera image in a window")
    args = parser.parse_args()
    rclpy.init()
    node = CupDetector(os.path.abspath(args.weights), 0.0 if args.surface else CUP_RADIUS, args.confidence, args.device, args.show or args.timing, args.save, args.window, args.timing)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException, rclpy._rclpy_pybind11.RCLError):
        pass                                             # when ending with Ctrl+C


if __name__ == "__main__":
    main()
