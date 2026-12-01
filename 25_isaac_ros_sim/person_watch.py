#!/usr/bin/env python3
"""Lesson 25: a ROS 2 node that reads the segmentation result and reports "what % of the image is people".

Run it inside the Isaac ROS container.
    python3 person_watch.py

/unet/raw_segmentation_mask is an image holding a class number for every pixel (PeopleSemSegNet: 0 = other, 1 = person).
Once a second it prints the share of person pixels · the horizontal range where people are · the number of images received.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

PERSON = 1          # class number of a person in PeopleSemSegNet


class PersonWatch(Node):
    def __init__(self):
        super().__init__("person_watch")
        self.count = 0
        self.last = None
        self.create_subscription(Image, "/unet/raw_segmentation_mask", self.on_mask, 10)
        self.create_timer(1.0, self.report)

    def on_mask(self, msg):
        self.count += 1
        self.last = msg

    def report(self):
        if self.last is None:
            self.get_logger().info("Waiting for the segmentation result...")
            return
        msg = self.last
        mask = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
        person = mask == PERSON
        ratio = 100.0 * person.mean()
        columns = np.flatnonzero(person.any(axis=0))
        where = f"columns {columns[0]} ~ {columns[-1]}" if len(columns) else "none"
        self.get_logger().info(f"Person {ratio:5.1f} %  ({where}, image {msg.width} x {msg.height})  {self.count} images in 1 s")
        self.count = 0


def main():
    rclpy.init()
    node = PersonWatch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
