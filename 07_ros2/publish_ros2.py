"""Lesson 7: Publish the lidar and camera of SimpleRobot as ROS 2 topics.

    source /opt/ros/jazzy/setup.bash                               # before Isaac Sim
    ~/isaacsim/python.sh 07_ros2/publish_ros2.py                   # keep publishing without a window (Ctrl+C to finish)
    ~/isaacsim/python.sh 07_ros2/publish_ros2.py --keyboard        # open a window and drive with W A S D
    ~/isaacsim/python.sh 07_ros2/publish_ros2.py --seconds 30      # finishes by itself after 30 seconds
    ~/isaacsim/python.sh 07_ros2/publish_ros2.py --save work/simple_robot.usd

    Published topics   /scan_lidar  sensor_msgs/msg/LaserScan  frame_id = sim_lidar
                       /rgb         sensor_msgs/msg/Image      frame_id = sim_camera  (640 × 480)

In the GUI you drag nodes into the Action Graph window and connect them with wires. In code you list the nodes, values and connections in og.Controller.edit.
"""
import argparse
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, help="finish after this time (keeps running if not given)")
    parser.add_argument("--keyboard", action="store_true", help="open a window and drive with W A S D")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--save", metavar="USD", help="save the scene before Play to this path")
    args = parser.parse_args()
    if "ROS_DISTRO" not in os.environ:
        sys.exit("No ROS 2 environment. Run this first in this terminal:  source /opt/ros/jazzy/setup.bash")
    app = SimulationApp({"headless": not (args.gui or args.keyboard)})

import omni.graph.core as og
from isaacsim.core.utils.extensions import enable_extension

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
for folder in ("04_build_robot", "05_control", "06_sensors"):
    sys.path.insert(0, os.path.join(HERE, "..", folder))
from add_sensors import CAMERA, LIDAR, add_camera, add_lidar, add_obstacles, add_sensor_mount
from build_robot import build_robot
from common.sim import Sim, new_scene, save_stage, set_view
from drive_robot import add_articulation_root, add_differential_controller, add_keyboard_control

SCAN_TOPIC, SCAN_FRAME = "scan_lidar", "sim_lidar"
IMAGE_TOPIC, IMAGE_FRAME = "rgb", "sim_camera"
# Connect each output of Read Lidar Beams to the input of the same name on Publish Laser Scan.
LIDAR_FIELDS = ("azimuthRange", "depthRange", "horizontalFov", "horizontalResolution", "intensitiesData",
                "linearDepthData", "numCols", "numRows", "rotationRate")


def add_lidar_publisher():
    """Lidar → LaserScan. Graph: Tick → Read Lidar Beams → Publish Laser Scan (+ simulation time)."""
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/World/ROS2_LidarStream", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadLidar", "isaacsim.sensors.physx.IsaacReadLidarBeams"),
                ("PublishScan", "isaacsim.ros2.bridge.ROS2PublishLaserScan"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ],
            keys.SET_VALUES: [
                ("ReadLidar.inputs:lidarPrim", LIDAR),
                ("PublishScan.inputs:topicName", SCAN_TOPIC),
                ("PublishScan.inputs:frameId", SCAN_FRAME),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "ReadLidar.inputs:execIn"),
                ("ReadLidar.outputs:execOut", "PublishScan.inputs:execIn"),
                ("SimTime.outputs:simulationTime", "PublishScan.inputs:timeStamp"),
            ] + [(f"ReadLidar.outputs:{name}", f"PublishScan.inputs:{name}") for name in LIDAR_FIELDS],
        },
    )


def add_camera_publisher(width=640, height=480):
    """Camera → Image. Graph: Tick → Create Render Product → ROS2 Camera Helper."""
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/World/ROS2_Camera", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),   # where the camera view is rendered
                ("CameraHelper", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ],
            keys.SET_VALUES: [
                ("RenderProduct.inputs:cameraPrim", CAMERA),
                ("RenderProduct.inputs:width", width),
                ("RenderProduct.inputs:height", height),
                ("CameraHelper.inputs:type", "rgb"),
                ("CameraHelper.inputs:topicName", IMAGE_TOPIC),
                ("CameraHelper.inputs:frameId", IMAGE_FRAME),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "RenderProduct.inputs:execIn"),
                ("RenderProduct.outputs:execOut", "CameraHelper.inputs:execIn"),
                ("RenderProduct.outputs:renderProductPath", "CameraHelper.inputs:renderProductPath"),
            ],
        },
    )


if __name__ == "__main__":
    enable_extension("isaacsim.ros2.bridge")     # the extension that contains the ROS 2 nodes
    app.update()

    stage = new_scene()
    build_robot(stage)
    add_articulation_root(stage)
    add_differential_controller()
    if args.keyboard:
        add_keyboard_control()
    add_sensor_mount(stage)
    add_camera(stage)
    add_lidar(stage, draw=args.gui or args.keyboard)
    add_obstacles(stage)
    add_lidar_publisher()
    add_camera_publisher()
    if args.save:
        save_stage(stage, args.save)

    if args.gui or args.keyboard:
        set_view(eye=(-5.0, -6.0, 5.0), target=(3.0, 0.0, 0.3))

    sim = Sim(app)
    sim.play()
    print(f"Publishing topics: /{SCAN_TOPIC} (frame_id {SCAN_FRAME}), /{IMAGE_TOPIC} (frame_id {IMAGE_FRAME})", flush=True)
    if args.keyboard:
        print("Click the viewport once, then drive with W (forward) S (backward) A (left) D (right). Close the window to finish.", flush=True)
    else:
        print("Press Ctrl+C to finish.", flush=True)
    try:
        if args.seconds:
            sim.run(args.seconds)
        else:
            sim.wait_until_closed()
    except KeyboardInterrupt:
        pass
    sim.stop()
    app.close()
