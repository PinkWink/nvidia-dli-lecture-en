"""Lesson 14: Connect Pinky Pro to ROS 2 — it moves on /cmd_vel and publishes its sensors · pose as topics.

    source /opt/ros/jazzy/setup.bash                                   # set up the ROS 2 environment first
    ~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py                   # run without a window (Ctrl+C to finish)
    ~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py --gui             # watch in a window
    ~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py --seconds 30      # finish after 30 seconds
    ~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py --no-sensors      # /cmd_vel · /odom · /tf only (lighter)

In another terminal
    ros2 topic list
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

Topics (the names follow the official repository https://github.com/pinklab-art/pinky_pro)
    receive /cmd_vel            geometry_msgs/Twist     → differential controller → wheels
    publish /odom · /tf         nav_msgs/Odometry · tf  ← robot pose
            /joint_states       sensor_msgs/JointState  ← wheel angles
            /scan               sensor_msgs/LaserScan   ← lidar
            /camera/image_raw   sensor_msgs/Image       ← camera
            /imu                sensor_msgs/Imu         ← IMU
            /clock              rosgraph_msgs/Clock     ← simulation time
"""
import argparse
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, help="finish after this time (runs until Ctrl+C if not given)")
    parser.add_argument("--no-sensors", action="store_true", help="do not create the sensor topics (/scan · /camera · /imu)")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--save", metavar="USD", help="save the scene before Play to this path")
    args = parser.parse_args()
    if "ROS_DISTRO" not in os.environ:
        print("ROS 2 environment not found. Run this first in the same terminal:  source /opt/ros/jazzy/setup.bash")
        sys.exit(1)
    # Without a window the simulation runs faster than real time. Limit it to 60 frames per second to match real time.
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

import omni.graph.core as og
from isaacsim.core.utils.extensions import enable_extension

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "11_pinky_import"))
sys.path.insert(0, os.path.join(HERE, "..", "12_pinky_sensors"))
from common.sim import Sim, new_scene, pose_of, save_stage, set_view
from import_pinky import (BODY, DEFAULT_URDF, MAX_ANGULAR, MAX_LINEAR, ROBOT, WHEEL_DISTANCE, WHEEL_JOINTS, WHEEL_RADIUS, find_urdf,
                          import_pinky)
from pinky_sensors import CAMERA, IMU, LIDAR, add_camera, add_imu, add_lidar, add_obstacles, of_robot

BASE = ROBOT + "/base_footprint"          # base link of the robot (the point on the ground). The Articulation Root is here
DRIVE_GRAPH = "/Graphs/ros2_cmd_vel"
STATE_GRAPH = "/Graphs/ros2_state"
SENSOR_GRAPH = "/Graphs/ros2_sensors"
LIDAR_FIELDS = ("azimuthRange", "depthRange", "horizontalFov", "horizontalResolution", "intensitiesData",
                "linearDepthData", "numCols", "numRows", "rotationRate")


def _namespaced(nodes, namespace):
    """Put the same name in the Node Namespace field of the ROS 2 nodes. With "pinky1" the topics become /pinky1/cmd_vel etc. (Lesson 35)."""
    return [(f"{node}.inputs:nodeNamespace", namespace) for node in nodes] if namespace else []


def add_cmd_vel_subscriber(robot=ROBOT, namespace="", graph=DRIVE_GRAPH):
    """/cmd_vel (Twist) → linear velocity x · angular velocity z → differential controller → wheel joints.

    This is the keyboard graph of Lesson 11 with the "keyboard" replaced by a "ROS 2 subscriber".
    robot · namespace · graph are used when loading several robots (Lesson 35).
    """
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),                    # ROS 2 settings such as ROS_DOMAIN_ID
                ("SubscribeTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),      # receives /cmd_vel
                ("BreakLinear", "omni.graph.nodes.BreakVector3"),                   # only x of (x, y, z)
                ("BreakAngular", "omni.graph.nodes.BreakVector3"),                  # only z of (x, y, z)
                ("DifferentialController", "isaacsim.robot.wheeled_robots.DifferentialController"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
            ],
            keys.SET_VALUES: [
                ("SubscribeTwist.inputs:topicName", "cmd_vel"),
                ("DifferentialController.inputs:wheelRadius", WHEEL_RADIUS),
                ("DifferentialController.inputs:wheelDistance", WHEEL_DISTANCE),
                ("DifferentialController.inputs:maxLinearSpeed", MAX_LINEAR),
                ("DifferentialController.inputs:maxAngularSpeed", MAX_ANGULAR),
                ("ArticulationController.inputs:targetPrim", robot),
                ("ArticulationController.inputs:jointNames", WHEEL_JOINTS),
            ] + _namespaced(["SubscribeTwist"], namespace),
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "SubscribeTwist.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                ("Context.outputs:context", "SubscribeTwist.inputs:context"),
                ("OnPlaybackTick.outputs:tick", "DifferentialController.inputs:execIn"),   # computes every frame, even with no message
                ("SubscribeTwist.outputs:linearVelocity", "BreakLinear.inputs:tuple"),
                ("SubscribeTwist.outputs:angularVelocity", "BreakAngular.inputs:tuple"),
                ("BreakLinear.outputs:x", "DifferentialController.inputs:linearVelocity"),
                ("BreakAngular.outputs:z", "DifferentialController.inputs:angularVelocity"),
                ("DifferentialController.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
            ],
        },
    )


def add_state_publishers(robot=ROBOT, namespace="", graph=STATE_GRAPH, clock=True):
    """Publish the robot state: /clock · /odom · /tf (odom → base_footprint) · /joint_states.

    With a namespace they go out as /pinky1/odom · /pinky1/tf. /clock gets no namespace: there is only one clock. Use clock=False from the second robot on.
    The tf of the links below base_footprint is computed by the ROS 2 robot_state_publisher from the URDF and /joint_states (same setup as the real robot).
    """
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("ComputeOdometry", "isaacsim.core.nodes.IsaacComputeOdometry"),     # pose · velocity seen from the start point
                ("PublishOdometry", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                ("PublishOdomTF", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),   # tf: odom → base_footprint
                ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
            ],
            keys.SET_VALUES: [
                ("ComputeOdometry.inputs:chassisPrim", of_robot(BASE, robot)),
                ("PublishOdometry.inputs:topicName", "odom"),
                ("PublishOdometry.inputs:odomFrameId", "odom"),
                ("PublishOdometry.inputs:chassisFrameId", "base_footprint"),
                ("PublishOdomTF.inputs:parentFrameId", "odom"),
                ("PublishOdomTF.inputs:childFrameId", "base_footprint"),
                ("PublishJointState.inputs:targetPrim", of_robot(BASE, robot)),               # the Prim that has the Articulation Root
                ("PublishJointState.inputs:topicName", "joint_states"),
            ] + _namespaced(["PublishOdometry", "PublishOdomTF", "PublishJointState"], namespace),
            keys.CONNECT: ([("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn")] if clock else []) + [
                ("OnPlaybackTick.outputs:tick", "ComputeOdometry.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
                ("ComputeOdometry.outputs:execOut", "PublishOdometry.inputs:execIn"),
                ("ComputeOdometry.outputs:execOut", "PublishOdomTF.inputs:execIn"),
                ("ComputeOdometry.outputs:position", "PublishOdometry.inputs:position"),
                ("ComputeOdometry.outputs:orientation", "PublishOdometry.inputs:orientation"),
                ("ComputeOdometry.outputs:linearVelocity", "PublishOdometry.inputs:linearVelocity"),
                ("ComputeOdometry.outputs:angularVelocity", "PublishOdometry.inputs:angularVelocity"),
                ("ComputeOdometry.outputs:position", "PublishOdomTF.inputs:translation"),
                ("ComputeOdometry.outputs:orientation", "PublishOdomTF.inputs:rotation"),
            ] + [("Context.outputs:context", f"{node}.inputs:context")
                 for node in ("PublishClock", "PublishOdometry", "PublishOdomTF", "PublishJointState")]
              + [("SimTime.outputs:simulationTime", f"{node}.inputs:timeStamp")
                 for node in ("PublishClock", "PublishOdometry", "PublishOdomTF", "PublishJointState")],
        },
    )


def add_sensor_publishers(width=640, height=360, robot=ROBOT, namespace="", graph=SENSOR_GRAPH, camera=True):
    """Publish the sensors: /scan (lidar) · /camera/image_raw (camera) · /imu (IMU). camera=False leaves the camera out."""
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("ReadLidar", "isaacsim.sensors.physx.IsaacReadLidarBeams"),
                ("PublishScan", "isaacsim.ros2.bridge.ROS2PublishLaserScan"),
                ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                ("CameraHelper", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ("ReadIMU", "isaacsim.sensors.physics.IsaacReadIMU"),
                ("PublishImu", "isaacsim.ros2.bridge.ROS2PublishImu"),
            ],
            keys.SET_VALUES: [
                ("ReadLidar.inputs:lidarPrim", of_robot(LIDAR, robot)),
                ("PublishScan.inputs:topicName", "scan"),
                ("PublishScan.inputs:frameId", "rplidar_link"),
                ("RenderProduct.inputs:cameraPrim", of_robot(CAMERA, robot)),
                ("RenderProduct.inputs:width", width),
                ("RenderProduct.inputs:height", height),
                ("CameraHelper.inputs:type", "rgb"),
                ("CameraHelper.inputs:topicName", "camera/image_raw"),
                ("CameraHelper.inputs:frameId", "front_camera_link"),
                ("ReadIMU.inputs:imuPrim", of_robot(IMU, robot)),
                ("PublishImu.inputs:topicName", "imu"),
                ("PublishImu.inputs:frameId", "imu_link"),
                ("RenderProduct.inputs:enabled", camera),
            ] + _namespaced(["PublishScan", "CameraHelper", "PublishImu"], namespace),
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "ReadLidar.inputs:execIn"),
                ("ReadLidar.outputs:execOut", "PublishScan.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "RenderProduct.inputs:execIn"),
                ("RenderProduct.outputs:execOut", "CameraHelper.inputs:execIn"),
                ("RenderProduct.outputs:renderProductPath", "CameraHelper.inputs:renderProductPath"),
                ("OnPlaybackTick.outputs:tick", "ReadIMU.inputs:execIn"),
                ("ReadIMU.outputs:execOut", "PublishImu.inputs:execIn"),
                ("ReadIMU.outputs:angVel", "PublishImu.inputs:angularVelocity"),
                ("ReadIMU.outputs:linAcc", "PublishImu.inputs:linearAcceleration"),
                ("ReadIMU.outputs:orientation", "PublishImu.inputs:orientation"),
                ("SimTime.outputs:simulationTime", "PublishScan.inputs:timeStamp"),
                ("SimTime.outputs:simulationTime", "PublishImu.inputs:timeStamp"),
            ] + [(f"ReadLidar.outputs:{name}", f"PublishScan.inputs:{name}") for name in LIDAR_FIELDS]
              + [("Context.outputs:context", f"{node}.inputs:context") for node in ("PublishScan", "CameraHelper", "PublishImu")],
        },
    )


if __name__ == "__main__":
    enable_extension("isaacsim.ros2.bridge")              # the extension that contains the ROS 2 nodes
    enable_extension("isaacsim.robot.wheeled_robots")
    app.update()

    stage = new_scene()
    import_pinky(stage, find_urdf(DEFAULT_URDF), height=0.0)   # start on the ground: the origin of /odom (the start pose) is then at ground height
    add_lidar(stage, draw=args.gui)
    add_camera(stage)
    add_imu(stage)
    add_obstacles(stage)
    add_cmd_vel_subscriber()
    add_state_publishers()
    if not args.no_sensors:
        add_sensor_publishers()
    if args.save:
        save_stage(stage, args.save)
    if args.gui:
        set_view(eye=(-0.7, -0.9, 0.8), target=(0.3, 0.0, 0.05))

    topics = "subscribes to /cmd_vel, publishes /odom · /tf · /joint_states · /clock" + ("" if args.no_sensors else " · /scan · /camera/image_raw · /imu") + "."
    print(f"ROS 2 connection: {topics}", flush=True)
    print(f"ROS_DOMAIN_ID = {os.environ.get('ROS_DOMAIN_ID', '0')}. Press Ctrl+C to finish.", flush=True)
    print(f"{'time[s]':>8} {'x[m]':>8} {'y[m]':>8} {'yaw[°]':>8}", flush=True)

    body = stage.GetPrimAtPath(BODY)
    sim = Sim(app)
    sim.play()

    def report(t):
        x, y, _, yaw = pose_of(body)
        print(f"{t:8.0f} {round(x, 3) + 0.0:8.3f} {round(y, 3) + 0.0:8.3f} {round(yaw, 1) + 0.0:8.1f}", flush=True)

    try:
        if args.seconds:
            sim.run(args.seconds, every=1.0, report=report)
        else:
            next_report = 1.0
            while app.is_running():
                app.update()
                if sim.time >= next_report:
                    report(sim.time)
                    next_report += 1.0
    except KeyboardInterrupt:
        pass
    sim.stop()
    app.close()
