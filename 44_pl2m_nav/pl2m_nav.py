"""Lesson 44: Mounts a lidar on the PL-2M in the booth and publishes the topics Nav2 uses.

    source /opt/ros/jazzy/setup.bash                               # before Isaac Sim
    ~/isaacsim/python.sh 44_pl2m_nav/pl2m_nav.py                   # booth + PL-2M + lidar
    ~/isaacsim/python.sh 44_pl2m_nav/pl2m_nav.py --gui             # watch in a window
    ~/isaacsim/python.sh 44_pl2m_nav/pl2m_nav.py --true-odom       # for comparison: publish /odom as the ground truth instead of computing it from the wheels
    ~/isaacsim/python.sh 44_pl2m_nav/pl2m_nav.py --log run.json    # record the ground truth and the odometry every 0.1 s

Topics in and out
    in     /cmd_vel   /joint_command
    out    /scan (lidar, 10 Hz)   /odom · /tf odom → base_footprint (position computed from how far the wheels turned)   /joint_states   /clock
           /ground_truth (ground truth known only to the simulator. Used only for scoring. The robot programs must not look at it)

Differences from Lesson 41
    /odom      Lesson 41 published the simulator ground truth as is. Here it is computed from the wheel encoders like a real robot (WheelOdometry).
    lidar      sees only the front 260°. The back is hidden by the robot torso.
"""
import argparse
import json
import math
import os
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
BASE_GRAPH = "/Graphs/ros2_state"                       # placed where STATE_GRAPH of Lesson 41 was: the interpolator reads the SimTime here
LASER_LINK = "/World/pl2m/lidar_mount/laser_link"      # empty link of the URDF = the lidar position. Its frame has +X toward the back of the robot (original URDF)
LIDAR = LASER_LINK + "/Lidar"
LIDAR_FOV, LIDAR_RANGE = 260.0, (0.05, 20.0)           # front 260° [°], measuring range [m] (lidar in the original settings)
SCAN_EVERY = 6                                         # once every 6 frames = 10 Hz

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--true-odom", action="store_true", help="publish /odom as the ground truth (for comparison)")
    parser.add_argument("--arms", choices=["transport", "down"], default="transport", help="initial arm pose")
    parser.add_argument("--compensate", choices=["both", "none"], default="both", help="arms that get gravity compensation")
    parser.add_argument("--full-lidar", action="store_true", help="set the lidar to 360° (for comparison, to see it catch its own body)")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--seconds", type=float, help="run only this long and exit (without it, until Ctrl+C or the window is closed)")
    parser.add_argument("--log", metavar="JSON", help="record the ground truth and the odometry every 0.1 s and save them to this file")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

import numpy as np
import omni.graph.core as og
import omni.kit.commands
import omni.physics.tensors
import omni.physx
from isaacsim.core.utils.extensions import enable_extension
from pxr import Gf, UsdGeom

sys.path.insert(0, HERE)
sys.path.insert(0, REPO)
for folder in ("37_pl2m_import", "38_pl2m_booth", "39_pl2m_drive", "40_pl2m_gravity", "41_pl2m_ros2"):
    sys.path.insert(0, os.path.join(REPO, folder))
import make_booth
from booth import SPAWN
from common.sim import Sim, new_scene, set_pose, set_view
from import_pl2m import DEFAULT_URDF, find_urdf, import_pl2m
from pl2m_drive import ARM_JOINTS, WHEEL_DISTANCE, WHEEL_JOINTS, WHEEL_RADIUS, set_arm_pose, set_wheel_velocity
from pl2m_gravity import ROOT, GravityCompensation, prepare_pl2m
from pl2m_ros2 import JointCommandInterpolator, add_cmd_vel, add_joint_command, enable_ros2


def add_lidar(stage, full=False, draw=False):
    """2D lidar: a child of laser_link. 1° spacing. The back 100° is hidden by the torso, so it fires only the front 260°."""
    enable_extension("isaacsim.sensors.physx")
    omni.kit.commands.execute(
        "RangeSensorCreateLidar", path="/Lidar", parent=LASER_LINK, min_range=LIDAR_RANGE[0], max_range=LIDAR_RANGE[1],
        horizontal_fov=360.0 if full else LIDAR_FOV, horizontal_resolution=1.0, vertical_fov=1.0, vertical_resolution=1.0,
        rotation_rate=0.0, high_lod=False, yaw_offset=0.0 if full else 180.0,      # +X of laser_link points back, so turn 180° to center the front
        draw_points=False, draw_lines=draw, enable_semantics=False)
    return stage.GetPrimAtPath(LIDAR)


def add_base_publishers():
    """Publishes /clock · /joint_states · /odom · /tf · /ground_truth · /scan. BasePose fills in the position values every step."""
    keys = og.Controller.Keys
    stamped = ["PublishClock", "PublishJointState", "PublishOdometry", "PublishOdomTF", "PublishTruth", "PublishScan"]
    fields = ("azimuthRange", "depthRange", "horizontalFov", "horizontalResolution", "intensitiesData", "linearDepthData", "numCols", "numRows", "rotationRate")
    og.Controller.edit({"graph_path": BASE_GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                            ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                            ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                            ("PublishOdometry", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                            ("PublishOdomTF", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                            ("PublishTruth", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                            ("ScanGate", "isaacsim.core.nodes.IsaacSimulationGate"),
                            ("ReadLidar", "isaacsim.sensors.physx.IsaacReadLidarBeams"),
                            ("PublishScan", "isaacsim.ros2.bridge.ROS2PublishLaserScan")],
        keys.SET_VALUES: [("PublishJointState.inputs:targetPrim", ROOT), ("PublishJointState.inputs:topicName", "joint_states"),
                          ("PublishOdometry.inputs:topicName", "odom"), ("PublishOdometry.inputs:odomFrameId", "odom"),
                          ("PublishOdometry.inputs:chassisFrameId", "base_footprint"), ("PublishOdometry.inputs:publishRawVelocities", True),
                          ("PublishOdomTF.inputs:parentFrameId", "odom"), ("PublishOdomTF.inputs:childFrameId", "base_footprint"),
                          ("PublishTruth.inputs:topicName", "ground_truth"), ("PublishTruth.inputs:odomFrameId", "map"),
                          ("PublishTruth.inputs:chassisFrameId", "base_footprint"), ("PublishTruth.inputs:publishRawVelocities", True),
                          ("ScanGate.inputs:step", SCAN_EVERY),
                          ("ReadLidar.inputs:lidarPrim", LIDAR),
                          ("PublishScan.inputs:topicName", "scan"), ("PublishScan.inputs:frameId", "laser_link")],
        keys.CONNECT: [("OnPlaybackTick.outputs:tick", f"{node}.inputs:execIn") for node in stamped[:-1] + ["ScanGate"]]
        + [("ScanGate.outputs:execOut", "ReadLidar.inputs:execIn"), ("ReadLidar.outputs:execOut", "PublishScan.inputs:execIn")]
        + [(f"ReadLidar.outputs:{name}", f"PublishScan.inputs:{name}") for name in fields]
        + [("Context.outputs:context", f"{node}.inputs:context") for node in stamped]
        + [("SimTime.outputs:simulationTime", f"{node}.inputs:timeStamp") for node in stamped]})


class WheelOdometry:
    """Computes the robot position from how far the wheels turned (encoder odometry). The start position is (0, 0, 0). Same formula as the original simulator."""

    def __init__(self, view):
        names = list(view.shared_metatype.dof_names)
        self.view, self.dofs = view, [names.index(name) for name in WHEEL_JOINTS]       # left · right wheel
        self.before = view.get_dof_positions()[0][self.dofs].copy()
        self.x = self.y = self.yaw = self.linear = self.angular = 0.0

    def step(self, dt):
        now = self.view.get_dof_positions()[0][self.dofs]
        turned = (now - self.before + math.pi) % (2.0 * math.pi) - math.pi   # the joint angle wraps past one turn: use only the change in one step
        left, right = turned * WHEEL_RADIUS                              # distance the two wheels rolled [m]
        self.before = now.copy()
        forward, turn = (left + right) / 2.0, (right - left) / WHEEL_DISTANCE
        middle = self.yaw + turn / 2.0                                   # the middle heading during this step
        self.x += forward * math.cos(middle)
        self.y += forward * math.sin(middle)
        self.yaw += turn
        self.linear, self.angular = forward / dt, turn / dt


class BasePose:
    """Every physics step, reads the ground truth and the odometry and puts them into the inputs of the ROS 2 publish nodes."""

    def __init__(self, sim, start, true_odom=False):
        self.sim, self.start, self.true_odom = sim, start, true_odom
        self.physics = omni.physics.tensors.create_simulation_view("numpy")       # keep a reference or the view dies (Lesson 40)
        self.view = self.physics.create_articulation_view(ROOT)
        self.odometry = WheelOdometry(self.view)
        attribute = lambda name: og.Controller.attribute(f"{BASE_GRAPH}/{name}")
        self.inputs = {key: attribute(name) for key, name in (
            ("odom_position", "PublishOdometry.inputs:position"), ("odom_orientation", "PublishOdometry.inputs:orientation"),
            ("odom_linear", "PublishOdometry.inputs:linearVelocity"), ("odom_angular", "PublishOdometry.inputs:angularVelocity"),
            ("tf_translation", "PublishOdomTF.inputs:translation"), ("tf_rotation", "PublishOdomTF.inputs:rotation"),
            ("truth_position", "PublishTruth.inputs:position"), ("truth_orientation", "PublishTruth.inputs:orientation"),
            ("truth_linear", "PublishTruth.inputs:linearVelocity"), ("truth_angular", "PublishTruth.inputs:angularVelocity"))}
        self.log, self.logged = [], -1.0
        self._sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_step)

    def truth(self):
        """Ground truth: (x, y, heading[rad]) of base_footprint in the booth frame."""
        x, y, _, qx, qy, qz, qw = self.view.get_root_transforms()[0]
        return float(x), float(y), math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

    def odom_from_truth(self, truth):
        """The ground truth moved to be relative to the start position (--true-odom)."""
        dx, dy = truth[0] - self.start[0], truth[1] - self.start[1]
        cos, sin = math.cos(self.start[2]), math.sin(self.start[2])
        return dx * cos + dy * sin, -dx * sin + dy * cos, truth[2] - self.start[2]

    def _on_step(self, dt):
        self.odometry.step(dt)
        truth = self.truth()
        odom = self.odom_from_truth(truth) if self.true_odom else (self.odometry.x, self.odometry.y, self.odometry.yaw)
        quaternion = lambda yaw: [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]        # (x, y, z, w)
        velocity = self.view.get_root_velocities()[0]
        forward = float(velocity[0]) * math.cos(truth[2]) + float(velocity[1]) * math.sin(truth[2])
        for key, value in (("odom_position", [odom[0], odom[1], 0.0]), ("odom_orientation", quaternion(odom[2])),
                           ("odom_linear", [self.odometry.linear, 0.0, 0.0]), ("odom_angular", [0.0, 0.0, self.odometry.angular]),
                           ("tf_translation", [odom[0], odom[1], 0.0]), ("tf_rotation", quaternion(odom[2])),
                           ("truth_position", [truth[0], truth[1], 0.0]), ("truth_orientation", quaternion(truth[2])),
                           ("truth_linear", [forward, 0.0, 0.0]), ("truth_angular", [0.0, 0.0, float(velocity[5])])):
            self.inputs[key].set(value)
        if self.sim.time - self.logged >= 0.1 - 1e-6:
            self.logged = self.sim.time
            self.log.append([round(self.sim.time, 3)] + [round(v, 4) for v in truth] + [round(v, 4) for v in (self.odometry.x, self.odometry.y, self.odometry.yaw)])

    def stop(self):
        self._sub = None


def build_scene(app, stage, start=SPAWN, arms="transport", full_lidar=False, draw_lidar=False, ros=True):
    """Booth + cups + PL-2M + lidar + ROS 2 graph. Later lessons also call this function to build the same scene."""
    mjcf = make_booth.read_mjcf(make_booth.build_mjcf())
    make_booth.add_booth(stage, mjcf)
    make_booth.add_lights(stage, mjcf)
    make_booth.add_cups(stage)
    robot = import_pl2m(stage, find_urdf(DEFAULT_URDF))
    set_pose(robot, translate=(start[0], start[1], 0.002), rotate_xyz=(0.0, 0.0, math.degrees(start[2])))
    prepare_pl2m(stage)                                  # leave gravity on for the arm links (Lesson 40)
    if arms != "down":
        set_arm_pose(stage, arms)                        # arm pose for moving: elbows folded, close to the body
    add_lidar(stage, full_lidar, draw_lidar)
    if ros:
        add_joint_command()
        add_cmd_vel()
        add_base_publishers()
    return robot


if __name__ == "__main__":
    enable_ros2(app)
    stage = new_scene()
    build_scene(app, stage, arms=args.arms, full_lidar=args.full_lidar, draw_lidar=args.gui)
    if args.gui:
        set_view(eye=(7.2, -7.2, 4.6), target=(6.4, -2.6, 0.4))       # a viewpoint that shows the start position · drink station · consultation table 1 together
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    compensation = GravityCompensation(joints=ARM_JOINTS if args.compensate == "both" else [])
    interpolator = JointCommandInterpolator(sim)
    pose = BasePose(sim, SPAWN, args.true_odom)
    print(f"Ready: start position ({SPAWN[0]:.2f}, {SPAWN[1]:.2f}), /odom = {'ground truth' if args.true_odom else 'computed from the wheels'}, "
          f"lidar {'360' if args.full_lidar else f'{LIDAR_FOV:g}'}°. Press Ctrl+C to quit", flush=True)
    stop, clock = [], sim.time
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    while app.is_running() and not stop and (not args.seconds or sim.time - clock < args.seconds):
        app.update()
    truth, odom = pose.truth(), pose.odom_from_truth(pose.truth())
    print(f"Ground truth at the end ({truth[0]:.3f}, {truth[1]:.3f}, {math.degrees(truth[2]):.1f}°).  Relative to the start position ({odom[0]:.3f}, {odom[1]:.3f}, {math.degrees(odom[2]):.1f}°), "
          f"computed from the wheels ({pose.odometry.x:.3f}, {pose.odometry.y:.3f}, {math.degrees(pose.odometry.yaw):.1f}°)", flush=True)
    if args.log:
        with open(args.log, "w") as file:
            json.dump({"columns": ["time", "true_x", "true_y", "true_yaw", "odom_x", "odom_y", "odom_yaw"], "start": list(SPAWN), "rows": pose.log}, file)
        print("Saved:", args.log, flush=True)
    pose.stop()
    interpolator.stop()
    compensation.stop()
    sim.stop()
    app.close()
