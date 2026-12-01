"""Lesson 47: Publishes the PL-2M head camera (color + depth) to ROS 2. The cup finder (cup_detector.py) receives these images.

    source /opt/ros/jazzy/setup.bash                                              # before Isaac Sim
    ~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks             # start in front of the drink station (the Nav2 goal)
    ~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked    # start at the docked position at the drink station
    ~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked --shuffle 3
                                                                                  # put the cups anywhere on the drink station (3 = random seed)
    ~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --shuffle 3 --front        # put them only in the front row the arm can reach (Lesson 48)
    ~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked --cups cup_pink=7.60,-1.60 cup_blue=7.80,-1.70
                                                                                  # set the cup positions directly (booth coordinates x,y)
    ~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --gui                      # show in a window (--view booth: drink station and consultation table 1 together)

Added to the Lesson 46 scene (booth · PL-2M · lidar · markers · front camera · grasp settings)
    Head camera    At head_camera_link (1.10 m above the ground, tilted 14.3° down). 640 × 480, vertical field of view 60°, 10 images per second
    Topics         /head_camera/image_raw (color)   /head_camera/depth (depth [m])   /head_camera/camera_info
                   /cups/truth (ground truth of the cups. Used only for scoring)
"""
import argparse
import math
import os
import random
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
HEAD_GRAPH = "/Graphs/ros2_head_camera"
HEAD_LINK = "/World/pl2m/openarm_body_link0/head_camera_link"     # camera position in the URDF: on top of the torso, +X is forward
HEAD_CAMERA = HEAD_LINK + "/Camera"
HEAD_SIZE, HEAD_FOVY, HEAD_EVERY = (640, 480), 60.0, 6           # size [pixels], vertical field of view [°] (original cameras.yaml), one image every 6 frames
STAND = (7.65, -1.60, 0.62, 0.42)                                 # drink station top: center (x, y), size (x, y) [m]
STAND_TOP = 0.75                                                  # height of the drink station top [m]
FRONT = (0.06, 0.11)                                              # front row: the cup center is this far in from the front face of the drink station [m]. Inside the range the arm can reach (5 ~ 12 cm) (Lesson 48)

if __name__ == "__main__":
    sys.path.insert(0, os.path.join(REPO, "44_pl2m_nav"))
    from booth import STATIONS
    parser = argparse.ArgumentParser()
    parser.add_argument("--start", choices=list(STATIONS), default="home", help="start position")
    parser.add_argument("--docked", action="store_true", help="start at the position where docking at the --start station is finished")
    parser.add_argument("--offset", type=float, nargs=2, metavar=("SIDE", "YAW"), default=(0.0, 0.0), help="shift the start position SIDE [m] to the left and turn it YAW [°] to the left")
    parser.add_argument("--shuffle", type=int, metavar="SEED", help="put the three cups anywhere on the drink station")
    parser.add_argument("--front", action="store_true", help="with --shuffle: put them only in the front row of the drink station (6 ~ 11 cm from the front face)")
    parser.add_argument("--cups", nargs="+", metavar="NAME=X,Y", default=[], help="set the cup positions (booth coordinates). Example: cup_pink=7.60,-1.60")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--view", choices=["drinks", "booth"], default="drinks", help="window viewpoint: drinks close to the drink station, booth drink station and consultation table 1 together")
    parser.add_argument("--seconds", type=float, help="run only this long, then quit")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

import omni.graph.core as og
import usdrt.Sdf
from pxr import Gf, UsdGeom

sys.path.insert(0, HERE)
sys.path.insert(0, REPO)
for folder in ("38_pl2m_booth", "39_pl2m_drive", "40_pl2m_gravity", "41_pl2m_ros2", "43_pl2m_pick", "44_pl2m_nav", "45_pl2m_dock", "46_pl2m_mission"):
    sys.path.insert(0, os.path.join(REPO, folder))
import make_booth
import pl2m_pick as grasp
from common.sim import Sim, new_scene, set_pose, set_view
from markers import docked_pose
from pl2m_dock import VIEWS, build_dock_scene, start_pose
from pl2m_drive import ARM_JOINTS
from pl2m_mission import CUP_NAMES, cup_states, prepare_grasp
from pl2m_nav import BasePose
from pl2m_ros2 import JointCommandInterpolator, enable_ros2


def add_head_camera(stage):
    """Head camera: a child of head_camera_link. Rotated so that the link's +X is the way the camera looks (same rotation as the front camera of Lesson 45)."""
    camera = UsdGeom.Camera.Define(stage, HEAD_CAMERA)
    aperture = 20.955                                                       # horizontal sensor size [mm] (USD default)
    vertical = aperture * HEAD_SIZE[1] / HEAD_SIZE[0]
    camera.CreateHorizontalApertureAttr(aperture)
    camera.CreateVerticalApertureAttr(vertical)
    camera.CreateFocalLengthAttr(vertical / 2.0 / math.tan(math.radians(HEAD_FOVY / 2.0)))     # vertical field of view 60° → 13.6 mm
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 50.0))
    UsdGeom.Xformable(camera.GetPrim()).AddOrientOp().Set(Gf.Quatf(0.5, Gf.Vec3f(0.5, -0.5, -0.5)))
    return camera.GetPrim()


def add_head_publishers():
    """Publishes /head_camera/image_raw (color) · /head_camera/depth (depth) · /head_camera/camera_info (lens values).

    The three topics come from the same frame, so their stamps (header.stamp) are the same. The receiver pairs the color and depth with the same stamp.
    """
    keys = og.Controller.Keys
    helpers = {"ColorHelper": ("isaacsim.ros2.bridge.ROS2CameraHelper", "head_camera/image_raw"),
               "DepthHelper": ("isaacsim.ros2.bridge.ROS2CameraHelper", "head_camera/depth"),
               "InfoHelper": ("isaacsim.ros2.bridge.ROS2CameraInfoHelper", "head_camera/camera_info")}
    og.Controller.edit({"graph_path": HEAD_GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct")]
        + [(node, kind) for node, (kind, _) in helpers.items()],
        keys.SET_VALUES: [("RenderProduct.inputs:cameraPrim", HEAD_CAMERA),
                          ("RenderProduct.inputs:width", HEAD_SIZE[0]), ("RenderProduct.inputs:height", HEAD_SIZE[1]),
                          ("ColorHelper.inputs:type", "rgb"), ("DepthHelper.inputs:type", "depth")]      # depth: distance measured forward from the camera [m], 32-bit float
        + [(f"{node}.inputs:topicName", topic) for node, (_, topic) in helpers.items()]
        + [(f"{node}.inputs:frameId", "head_camera_optical_frame") for node in helpers]
        + [(f"{node}.inputs:frameSkipCount", HEAD_EVERY - 1) for node in helpers],
        keys.CONNECT: [("OnPlaybackTick.outputs:tick", "RenderProduct.inputs:execIn")]
        + [("RenderProduct.outputs:execOut", f"{node}.inputs:execIn") for node in helpers]
        + [("RenderProduct.outputs:renderProductPath", f"{node}.inputs:renderProductPath") for node in helpers]
        + [("Context.outputs:context", f"{node}.inputs:context") for node in helpers]})


def add_truth_publisher():
    """/cups/truth: ground truth of the three cups (booth coordinates). Same format as /tf (TFMessage), with the names cup_pink · cup_blue · cup_yellow. Used only for scoring."""
    keys = og.Controller.Keys
    og.Controller.edit({"graph_path": "/Graphs/ros2_cup_truth", "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                            ("Publish", "isaacsim.ros2.bridge.ROS2PublishTransformTree")],
        keys.SET_VALUES: [("Publish.inputs:topicName", "cups/truth"),
                          ("Publish.inputs:targetPrims", [usdrt.Sdf.Path(f"/World/Cups/{name}") for name in CUP_NAMES])],
        keys.CONNECT: [("OnPlaybackTick.outputs:tick", "Publish.inputs:execIn"),
                       ("Context.outputs:context", "Publish.inputs:context"),
                       ("SimTime.outputs:simulationTime", "Publish.inputs:timeStamp")]})


def shuffled_cups(seed, front=False, gap=0.09, margin=0.05):
    """Picks random positions for the three cups on the drink station. More than gap apart and more than margin from the edge. With front, only in the front row."""
    rng, spots = random.Random(seed), []
    cx, cy, sx, sy = STAND
    low, high = (cy - sy / 2 + FRONT[0], cy - sy / 2 + FRONT[1]) if front else (cy - sy / 2 + margin, cy + sy / 2 - margin)     # the robot approaches from the -y side
    while len(spots) < len(CUP_NAMES):
        spot = (rng.uniform(cx - sx / 2 + margin, cx + sx / 2 - margin), rng.uniform(low, high))
        if all(math.hypot(spot[0] - x, spot[1] - y) >= gap for x, y in spots):
            spots.append(spot)
    return dict(zip(CUP_NAMES, spots))


def move_cups(stage, spots):
    """Moves the cups. spots = {name: (x, y)}, the height is on top of the drink station top."""
    for name, (x, y) in spots.items():
        set_pose(stage.GetPrimAtPath(f"/World/Cups/{name}"), translate=(x, y, STAND_TOP + make_booth.CUP_SIZE[1] / 2.0))


def build_vision_scene(app, stage, start):
    """The Lesson 46 scene + head camera. Later lessons also call this function to build the same scene."""
    build_dock_scene(app, stage, start)
    prepare_grasp(stage)
    add_head_camera(stage)
    add_head_publishers()
    add_truth_publisher()


if __name__ == "__main__":
    enable_ros2(app)
    stage = new_scene()
    if args.docked:
        x, y, yaw = docked_pose(args.start)
        start = (x - args.offset[0] * math.sin(yaw), y + args.offset[0] * math.cos(yaw), yaw + math.radians(args.offset[1]))
    else:
        start = start_pose(args.start, *args.offset)
    build_vision_scene(app, stage, start)
    spots = shuffled_cups(args.shuffle, args.front) if args.shuffle is not None else {}
    for item in args.cups:
        name, value = item.split("=")
        spots[name] = tuple(float(v) for v in value.split(","))
    move_cups(stage, spots)
    if args.gui:
        set_view(*VIEWS[args.view])
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    compensation = grasp.PayloadCompensation(stage, joints=ARM_JOINTS)
    interpolator = JointCommandInterpolator(sim)
    pose = BasePose(sim, start)
    print(f"Ready: start position {args.start}{' (docked position)' if args.docked else ''} ({start[0]:.3f}, {start[1]:.3f}, {math.degrees(start[2]):.1f}°), "
          f"head camera {HEAD_SIZE[0]} × {HEAD_SIZE[1]}. Press Ctrl+C to quit", flush=True)
    print("Cups: " + ",  ".join(f"{name} ({x:.3f}, {y:.3f})" for name, (x, y, _, _) in cup_states(stage).items()), flush=True)
    stop, clock, told = [], sim.time, cup_states(stage)
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    while app.is_running() and not stop and (not args.seconds or sim.time - clock < args.seconds):
        app.update()
        for name, (x, y, z, tilt) in cup_states(stage).items():        # report whenever a cup moves more than 2 cm up or down, or 10 cm sideways (same as Lesson 46)
            before = told[name]
            if abs(z - before[2]) > 0.02 or math.hypot(x - before[0], y - before[1]) > 0.10:
                told[name] = (x, y, z, tilt)
                print(f"{sim.time:8.1f}s  {name}: ({x:.3f}, {y:.3f}), height {z:.3f} m, tilt {tilt:.0f}°", flush=True)
    truth = pose.truth()
    print(f"Robot ground truth at the end ({truth[0]:.3f}, {truth[1]:.3f}, {math.degrees(truth[2]):.1f}°)", flush=True)
    print("Cups at the end: " + ",  ".join(f"{name} ({x:.3f}, {y:.3f}) height {z:.3f} m · tilt {tilt:.0f}°" for name, (x, y, z, tilt) in cup_states(stage).items()), flush=True)
    pose.stop()
    interpolator.stop()
    compensation.stop()
    sim.stop()
    app.close()
