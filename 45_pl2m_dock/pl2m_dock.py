"""Lesson 45: Attaches ArUco markers for docking to the booth and publishes the PL-2M front camera image to ROS 2.

    source /opt/ros/jazzy/setup.bash                                        # before Isaac Sim
    ~/isaacsim/python.sh 45_pl2m_dock/pl2m_dock.py                          # start at the home position (when going with Nav2 and docking)
    ~/isaacsim/python.sh 45_pl2m_dock/pl2m_dock.py --start drinks           # start in front of the drink station (the Nav2 destination): when watching docking only
    ~/isaacsim/python.sh 45_pl2m_dock/pl2m_dock.py --start drinks --offset 0.10 -6
                                                                            # start 10 cm to the left of that position, turned 6° to the right
    ~/isaacsim/python.sh 45_pl2m_dock/pl2m_dock.py --gui                    # see it in a window
    ~/isaacsim/python.sh 45_pl2m_dock/pl2m_dock.py --gui --view drinks      # see it from near the drink station (--view booth: the drink station and consultation table 1 together)

Added to the scene of Lesson 44 (booth · PL-2M · lidar · wheel odometry)
    6 markers       2 per station. Front face of the table, 0.3 m high. Only a picture with no collider, so the lidar does not see them
    front camera    at base_camera_link. 640 × 480, vertical field of view 65°, 10 images per second
    topics          /base_camera/image_raw   /base_camera/camera_info
"""
import argparse
import math
import os
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
CAMERA_GRAPH = "/Graphs/ros2_camera"
CAMERA_LINK = "/World/pl2m/base_link/base_camera_link"          # camera position in the URDF: front of the base, +X is forward
CAMERA = CAMERA_LINK + "/Camera"
CAMERA_SIZE, CAMERA_FOVY, CAMERA_EVERY = (640, 480), 65.0, 6    # size [pixels], vertical field of view [°] (original cameras.yaml), one image per 6 frames

if __name__ == "__main__":
    sys.path.insert(0, os.path.join(REPO, "44_pl2m_nav"))
    from booth import STATIONS
    parser = argparse.ArgumentParser()
    parser.add_argument("--start", choices=list(STATIONS), default="home", help="start position (for a station, the position of the Nav2 destination)")
    parser.add_argument("--offset", type=float, nargs=2, metavar=("SIDE", "YAW"), default=(0.0, 0.0),
                        help="move the start position SIDE [m] to the left and turn it YAW [°] to the left (imitates the arrival error of Nav2)")
    parser.add_argument("--true-odom", action="store_true", help="publish /odom as ground truth (for comparison)")
    parser.add_argument("--no-markers", action="store_true", help="do not attach the markers (for comparison, to see what happens when the markers are not found)")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--view", choices=["start", "drinks", "booth"], default="start",
                        help="viewpoint of the window: start behind the start position, drinks near the drink station, booth the drink station and consultation table 1 together")
    parser.add_argument("--seconds", type=float, help="run only this long, then quit")
    parser.add_argument("--log", metavar="JSON", help="record ground truth and odometry every 0.1 s and save them to this file")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

import omni.graph.core as og
from pxr import Gf, UsdGeom, UsdShade

sys.path.insert(0, HERE)
sys.path.insert(0, REPO)
for folder in ("38_pl2m_booth", "39_pl2m_drive", "40_pl2m_gravity", "41_pl2m_ros2", "44_pl2m_nav"):
    sys.path.insert(0, os.path.join(REPO, folder))
from booth import STATIONS
from common.sim import Sim, new_scene, set_view
from markers import MARKER_HEIGHT, MARKERS, PLATE_SIZE, marker_image
from pl2m_drive import ARM_JOINTS
from pl2m_gravity import GravityCompensation
from pl2m_nav import BasePose, build_scene
from pl2m_ros2 import JointCommandInterpolator, enable_ros2


VIEWS = {"drinks": ((5.9, -4.6, 2.2), (7.6, -2.2, 0.6)),          # where the drink station and the markers on its front face are visible
         "booth": ((6.6, -5.6, 3.4), (6.9, -2.2, 0.5))}          # where the drink station and consultation table 1 are visible together


def add_markers(stage, folder=os.path.join(REPO, "work", "booth", "markers")):
    """Makes the marker pictures as PNG and stands a square plate with that picture on the front face of the table."""
    import cv2
    import make_booth
    os.makedirs(folder, exist_ok=True)
    UsdGeom.Scope.Define(stage, "/World/Markers")
    for marker, (station, (x, y), facing, _) in MARKERS.items():
        png = os.path.join(folder, f"aruco_{marker}.png")
        cv2.imwrite(png, marker_image(marker))
        material = make_booth.make_material(stage, f"aruco_{marker}", texture=png, roughness=0.9)
        plate = make_booth.add_quad(stage, f"/World/Markers/aruco_{marker}", PLATE_SIZE / 2, PLATE_SIZE / 2)
        # the plate's +Z is the side it faces (facing), the plate's +X is the viewer's right, the plate's +Y is up
        make_booth.place(plate, (x, y, MARKER_HEIGHT), make_booth.rotation_from_axes([-math.sin(facing), math.cos(facing), 0.0, 0.0, 0.0, 1.0]))
        UsdShade.MaterialBindingAPI.Apply(plate).Bind(material)
    return len(MARKERS)


def add_camera(stage):
    """Front camera: a child of base_camera_link. Rotated so that the link's +X is the direction the camera looks (same rotation as Lesson 12)."""
    camera = UsdGeom.Camera.Define(stage, CAMERA)
    aperture = 20.955                                                       # horizontal sensor size [mm] (USD default)
    vertical = aperture * CAMERA_SIZE[1] / CAMERA_SIZE[0]
    camera.CreateHorizontalApertureAttr(aperture)
    camera.CreateVerticalApertureAttr(vertical)
    camera.CreateFocalLengthAttr(vertical / 2.0 / math.tan(math.radians(CAMERA_FOVY / 2.0)))     # vertical field of view 65° → 12.3 mm
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 50.0))
    UsdGeom.Xformable(camera.GetPrim()).AddOrientOp().Set(Gf.Quatf(0.5, Gf.Vec3f(0.5, -0.5, -0.5)))
    return camera.GetPrim()


def add_camera_publishers():
    """Publishes /base_camera/image_raw (image) · /base_camera/camera_info (lens values)."""
    keys = og.Controller.Keys
    helpers = ["ImageHelper", "InfoHelper"]
    og.Controller.edit({"graph_path": CAMERA_GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                            ("ImageHelper", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                            ("InfoHelper", "isaacsim.ros2.bridge.ROS2CameraInfoHelper")],
        keys.SET_VALUES: [("RenderProduct.inputs:cameraPrim", CAMERA),
                          ("RenderProduct.inputs:width", CAMERA_SIZE[0]), ("RenderProduct.inputs:height", CAMERA_SIZE[1]),
                          ("ImageHelper.inputs:type", "rgb"), ("ImageHelper.inputs:topicName", "base_camera/image_raw"),
                          ("InfoHelper.inputs:topicName", "base_camera/camera_info")]
        + [(f"{node}.inputs:frameId", "base_camera_optical_frame") for node in helpers]
        + [(f"{node}.inputs:frameSkipCount", CAMERA_EVERY - 1) for node in helpers],
        keys.CONNECT: [("OnPlaybackTick.outputs:tick", "RenderProduct.inputs:execIn")]
        + [("RenderProduct.outputs:execOut", f"{node}.inputs:execIn") for node in helpers]
        + [("RenderProduct.outputs:renderProductPath", f"{node}.inputs:renderProductPath") for node in helpers]
        + [("Context.outputs:context", f"{node}.inputs:context") for node in helpers]})


def start_pose(station, side=0.0, yaw_degrees=0.0):
    """Start position (x, y, heading): side to the left of the station's Nav2 destination, turned yaw to the left."""
    x, y, yaw = STATIONS[station]["goal"]
    return x - side * math.sin(yaw), y + side * math.cos(yaw), yaw + math.radians(yaw_degrees)


def build_dock_scene(app, stage, start, markers=True):
    """Scene of Lesson 44 + markers + front camera. Later lessons also call this function to make the same scene."""
    build_scene(app, stage, start=start)
    if markers:
        add_markers(stage)
    add_camera(stage)
    add_camera_publishers()


if __name__ == "__main__":
    enable_ros2(app)
    stage = new_scene()
    start = start_pose(args.start, *args.offset)
    build_dock_scene(app, stage, start, markers=not args.no_markers)
    if args.gui and args.view == "start":
        back = (math.cos(start[2]), math.sin(start[2]))
        set_view(eye=(start[0] - 2.6 * back[0] + 1.6 * back[1], start[1] - 2.6 * back[1] - 1.6 * back[0], 2.0),
                 target=(start[0] + 0.8 * back[0], start[1] + 0.8 * back[1], 0.5))
    elif args.gui:
        set_view(*VIEWS[args.view])
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    compensation = GravityCompensation(joints=ARM_JOINTS)
    interpolator = JointCommandInterpolator(sim)
    pose = BasePose(sim, start, args.true_odom)
    print(f"Ready: start position {args.start} ({start[0]:.3f}, {start[1]:.3f}, {math.degrees(start[2]):.1f}°), {0 if args.no_markers else len(MARKERS)} markers, "
          f"camera {CAMERA_SIZE[0]} × {CAMERA_SIZE[1]}. Press Ctrl+C to quit", flush=True)
    stop, clock = [], sim.time
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    while app.is_running() and not stop and (not args.seconds or sim.time - clock < args.seconds):
        app.update()
    truth = pose.truth()
    print(f"Ground truth at the end ({truth[0]:.3f}, {truth[1]:.3f}, {math.degrees(truth[2]):.1f}°)", flush=True)
    if args.log:
        import json
        with open(args.log, "w") as file:
            json.dump({"columns": ["time", "true_x", "true_y", "true_yaw", "odom_x", "odom_y", "odom_yaw"], "start": list(start), "rows": pose.log}, file)
        print("Saved:", args.log, flush=True)
    pose.stop()
    interpolator.stop()
    compensation.stop()
    sim.stop()
    app.close()
