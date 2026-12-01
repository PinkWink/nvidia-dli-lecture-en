"""Lesson 45: Finds ArUco markers in the front camera image and publishes their positions in the robot frame on /vision/markers.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash            # message type warehouse_interfaces/ArucoMarkerArray
    python3 45_pl2m_dock/aruco_node.py                            # publish as they are found
    python3 45_pl2m_dock/aruco_node.py --print                    # print the found markers every second
    python3 45_pl2m_dock/aruco_node.py --save markers.png         # save one image with outlines drawn on the markers
    python3 45_pl2m_dock/aruco_node.py --window                   # see the camera image in a window (outlines on the found markers)

It uses only the image, the lens values (camera_info) and where the camera is mounted on the robot (/tf). It does not use the simulator's ground truth, so the same code runs on a real robot.
    find the four corners in the image   cv2.aruco
    corners → pose in the camera frame   cv2.solvePnP (it knows that one side of the marker is 0.15 m)
    camera frame → robot frame           base_footprint → base_camera_optical_frame of /tf
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from warehouse_interfaces.msg import ArucoMarker, ArucoMarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from markers import MARKER_SIZE, MARKERS, aruco_dictionary

BASE, OPTICAL = "base_footprint", "base_camera_optical_frame"


def make_detector():
    """Image → (corners, ids). The way to call it changed from OpenCV 4.7, so both are handled."""
    dictionary = aruco_dictionary()
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return lambda gray: detector.detectMarkers(gray)[:2]
    parameters = cv2.aruco.DetectorParameters_create()
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)[:2]


def marker_pose(corners, matrix):
    """Four corners (pixels) → (position, rotation matrix) in the camera (optical) frame. The marker's z axis is the side the marker faces."""
    half = MARKER_SIZE / 2.0
    square = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], np.float32)   # clockwise from the top left
    ok, rotation, position = cv2.solvePnP(square, corners, matrix, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return (position.ravel(), cv2.Rodrigues(rotation)[0]) if ok else None


def matrix_from(transform):
    """Transform of /tf → 4 × 4 matrix."""
    q, t = transform.rotation, transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    matrix = np.eye(4)
    matrix[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    matrix[:3, 3] = [t.x, t.y, t.z]
    return matrix


class MarkerDetector(Node):
    def __init__(self, show=False, save=None, window=False):
        super().__init__("aruco_node", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.show, self.save, self.window = show, save, window
        self.detect = make_detector()
        self.matrix = self.base_from_camera = None
        self.frames, self.latency, self.seen, self.shown = 0, 0.0, {}, None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(ArucoMarkerArray, "/vision/markers", 10)
        self.create_subscription(CameraInfo, "/base_camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/base_camera/image_raw", self.on_image, qos_profile_sensor_data)

    def on_info(self, msg):
        self.matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)          # lens values: focal length and image center [pixels]

    def on_image(self, msg):
        if self.matrix is None:
            return
        if self.base_from_camera is None:                                      # where the camera is mounted does not change, so read it only once
            if not self.tf.can_transform(BASE, OPTICAL, Time()):
                return
            self.base_from_camera = matrix_from(self.tf.lookup_transform(BASE, OPTICAL, Time()).transform)
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
        corners, ids = self.detect(cv2.cvtColor(image, cv2.COLOR_RGB2GRAY))
        out = ArucoMarkerArray()
        out.header.stamp, out.header.frame_id, out.camera = msg.header.stamp, BASE, "base_camera"     # the stamp is when the image was captured
        for quad, marker in zip(corners, ids.ravel() if ids is not None else []):
            pose = marker_pose(quad[0], self.matrix) if int(marker) in MARKERS else None
            if pose is None:
                continue
            position = (self.base_from_camera @ np.r_[pose[0], 1.0])[:3]
            normal = (self.base_from_camera[:3, :3] @ pose[1])[:, 2]           # the side the marker faces (robot frame)
            item = ArucoMarker(id=int(marker), size=MARKER_SIZE, distance=float(np.linalg.norm(pose[0])))
            item.pose.position.x, item.pose.position.y, item.pose.position.z = (float(v) for v in position)
            item.normal_yaw = math.atan2(normal[1], normal[0])
            item.corners = [float(v) for v in quad.reshape(-1)]
            out.markers.append(item)
        self.publisher.publish(out)
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.frames, self.latency = self.frames + 1, self.latency + max(0.0, now - stamp)
        self.seen = {m.id: m for m in out.markers}
        if self.window:
            picture = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            cv2.aruco.drawDetectedMarkers(picture, corners, ids)
            cv2.imshow("base_camera", picture)
            cv2.waitKey(1)
        if self.save and out.markers:
            picture = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            cv2.aruco.drawDetectedMarkers(picture, corners, ids)
            cv2.imwrite(self.save, picture)
            print(f"Saved: {self.save} (markers {sorted(self.seen)})", flush=True)
            self.save = None
        if self.show and (self.shown is None or now - self.shown >= 1.0):
            found = ",  ".join(f"{m.id} at forward {m.pose.position.x:.3f} · left {m.pose.position.y:+.3f} · height {m.pose.position.z:.3f} m, normal {math.degrees(m.normal_yaw):+.1f}°"
                               for m in sorted(out.markers, key=lambda m: m.id)) or "none"
            print(f"[{now:8.1f}s] {self.frames} images, delay {self.latency / self.frames * 1000:.0f} ms, markers:  {found}", flush=True)
            self.shown, self.frames, self.latency = now, 0, 0.0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--print", action="store_true", dest="show", help="print the found markers every second")
    parser.add_argument("--save", metavar="PNG", help="save one image with outlines drawn on the markers")
    parser.add_argument("--window", action="store_true", help="show the camera image in a window")
    args = parser.parse_args()
    rclpy.init()
    node = MarkerDetector(args.show, args.save, args.window)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException, rclpy._rclpy_pybind11.RCLError):
        pass                                             # when quitting with Ctrl+C


if __name__ == "__main__":
    main()
