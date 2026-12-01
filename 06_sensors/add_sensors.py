"""Lesson 6: Add an RGB camera and a 2D lidar to SimpleRobot and read the distance to the obstacles.

    ~/isaacsim/python.sh 06_sensors/add_sensors.py                         # print lidar distances + save a camera image
    ~/isaacsim/python.sh 06_sensors/add_sensors.py --no-obstacle-physics   # no colliders on the obstacles: the lidar passes through
    ~/isaacsim/python.sh 06_sensors/add_sensors.py --gui                   # watch in a window
    ~/isaacsim/python.sh 06_sensors/add_sensors.py --keyboard              # open a window and drive with W A S D
    ~/isaacsim/python.sh 06_sensors/add_sensors.py --save work/simple_robot.usd

GUI actions and code
    Create > Xform (Front_Sensor) + Rigid Body          → UsdGeom.Xform + UsdPhysics.RigidBodyAPI
    Create > Physics > Joint > Fixed Joint              → UsdPhysics.FixedJoint
    Create > Camera                                     → UsdGeom.Camera
    Create > Sensors > PhysX Lidar > Rotating           → RangeSensorCreateLidar command
"""
import argparse
import math
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-obstacle-physics", action="store_true", help="do not give the obstacles colliders")
    parser.add_argument("--image", default="work/robot_camera.png", help="path to save the camera image")
    parser.add_argument("--keyboard", action="store_true", help="open a window and drive with W A S D")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open after the run until you close it)")
    parser.add_argument("--save", metavar="USD", help="save the scene before Play to this path")
    args = parser.parse_args()
    app = SimulationApp({"headless": not (args.gui or args.keyboard)})

import numpy as np
import omni.kit.commands
import omni.usd
from isaacsim.core.utils.extensions import enable_extension
from pxr import Gf, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "04_build_robot"))
sys.path.insert(0, os.path.join(HERE, "..", "05_control"))
from build_robot import BODY, BODY_SCALE, ROBOT, build_robot
from common.sim import Sim, new_scene, pose_of, save_stage, set_pose, set_view
from drive_robot import add_articulation_root, add_differential_controller, add_keyboard_control

FRONT_SENSOR = ROBOT + "/Front_Sensor"
MOUNT = FRONT_SENSOR + "/Sensor_Mount"
CAMERA = MOUNT + "/Robot_Camera"
LIDAR = FRONT_SENSOR + "/Lidar"
SENSOR_POSITION = (0.9, 0.0, 0.3)        # sensor position seen from the body center: front end, on top of the body
LIDAR_MAX_RANGE = 100.0
OBSTACLES = [                            # (shape, position) — placed in front of the robot (+X)
    ("Cube", (4.0, 0.5, 0.5)),
    ("Cone", (5.0, -1.5, 0.5)),
    ("Cylinder", (3.5, -3.0, 0.5)),
    ("Cube", (6.0, 2.0, 0.5)),
]


def add_sensor_mount(stage):
    """Sensor position: attach a rigid body Xform to the body with a Fixed Joint and add a 10 cm cube to mark the spot."""
    front = UsdGeom.Xform.Define(stage, FRONT_SENSOR)
    set_pose(front.GetPrim(), translate=SENSOR_POSITION)
    UsdPhysics.RigidBodyAPI.Apply(front.GetPrim())

    joint = UsdPhysics.FixedJoint.Define(stage, FRONT_SENSOR + "/FixedJoint")   # a joint with no motion
    joint.CreateBody0Rel().SetTargets([BODY])
    joint.CreateBody1Rel().SetTargets([FRONT_SENSOR])
    joint.CreateLocalPos0Attr(Gf.Vec3f(*[p / s for p, s in zip(SENSOR_POSITION, BODY_SCALE)]))
    joint.CreateLocalRot0Attr(Gf.Quatf(1.0))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0.0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1.0))

    mount = UsdGeom.Cube.Define(stage, MOUNT)
    mount.CreateSizeAttr(1.0)
    mount.CreateDisplayColorAttr([Gf.Vec3f(0.2, 0.5, 0.9)])
    set_pose(mount.GetPrim(), scale=(0.1, 0.1, 0.1))
    # Give it a collider only. Putting another rigid body under a rigid body (Front_Sensor) raises an error in 5.1.
    UsdPhysics.CollisionAPI.Apply(mount.GetPrim())


def add_camera(stage):
    """RGB camera: rotate it to look forward (+X) with +Z up."""
    camera = UsdGeom.Camera.Define(stage, CAMERA)
    camera.CreateFocalLengthAttr(18.15)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 1000.0))
    xform = UsdGeom.Xformable(camera.GetPrim())
    xform.AddTranslateOp().Set(Gf.Vec3d(0.5, 0.0, 0.0))    # the mount is scaled 0.1, so this is really 5 cm = the front face of the cube
    # A USD camera looks along its own -Z with +Y up. Same rotation as Orient (90, -90, 0) in the GUI.
    xform.AddOrientOp().Set(Gf.Quatf(0.5, Gf.Vec3f(0.5, -0.5, -0.5)))
    return camera.GetPrim()


def add_lidar(stage, draw=False):
    """PhysX rotating lidar: 360° horizontally in 0.4° steps, 20 turns per second."""
    enable_extension("isaacsim.sensors.physx")
    omni.kit.commands.execute(
        "RangeSensorCreateLidar", path="/Lidar", parent=FRONT_SENSOR,
        min_range=0.4, max_range=LIDAR_MAX_RANGE, horizontal_fov=360.0, horizontal_resolution=0.4,
        vertical_fov=30.0, vertical_resolution=4.0, rotation_rate=20.0, high_lod=False, yaw_offset=0.0,
        draw_points=draw, draw_lines=draw, enable_semantics=False)
    lidar = stage.GetPrimAtPath(LIDAR)
    lidar.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0.0, 0.0, 0.1))   # above the mount. Too low and it hits the wheels
    return lidar


def add_obstacles(stage, physics=True):
    """Four obstacles. The PhysX lidar sees collision shapes only, so an obstacle needs a collider to be detected."""
    for i, (shape, position) in enumerate(OBSTACLES):
        obstacle = getattr(UsdGeom, shape).Define(stage, f"/World/Obstacle_{i}")
        if shape == "Cube":
            obstacle.CreateSizeAttr(1.0)
        else:
            obstacle.CreateRadiusAttr(0.5)
            obstacle.CreateHeightAttr(1.0)
            obstacle.CreateAxisAttr(UsdGeom.Tokens.z)
        obstacle.CreateDisplayColorAttr([Gf.Vec3f(0.8, 0.3, 0.25)])
        set_pose(obstacle.GetPrim(), translate=position)
        if physics:
            UsdPhysics.CollisionAPI.Apply(obstacle.GetPrim())


def camera_direction(stage):
    """Direction the camera looks (unit vector in world coordinates)."""
    m = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(CAMERA))
    forward = Gf.Vec3d(-m[2][0], -m[2][1], -m[2][2])
    return forward.GetNormalized()


def read_full_scan(app):
    """One full lidar turn. Each frame gives 120°, so collect until 360° is filled. → (bearing[°], distance[m])"""
    from isaacsim.sensors.physx import _range_sensor
    interface = _range_sensor.acquire_lidar_sensor_interface()
    scan = {}
    for _ in range(30):
        app.update()
        azimuth = np.degrees(interface.get_azimuth_data(LIDAR))
        depth = interface.get_linear_depth_data(LIDAR)[:, 0]
        for a, d in zip(azimuth, depth):
            scan[round(float(a), 1)] = float(d)
        if len(scan) >= 900:
            break
    angles = np.array(sorted(scan))
    return angles, np.array([scan[a] for a in angles])


def save_camera_image(app, path, size=(640, 480)):
    """Save the view of Robot_Camera as a PNG."""
    import omni.replicator.core as rep
    from PIL import Image
    render_product = rep.create.render_product(CAMERA, size)
    annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    annotator.attach([render_product])
    for _ in range(60):                      # until rendering settles
        app.update()
    data = annotator.get_data()
    path = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    Image.fromarray(np.asarray(data)[:, :, :3]).save(path)
    annotator.detach()
    return path


def report_lidar(stage, angles, ranges):
    lx, ly, lz, _ = pose_of(stage.GetPrimAtPath(LIDAR))
    hits = ranges < LIDAR_MAX_RANGE - 1e-3
    print(f"Lidar position: ({lx:.2f}, {ly:.2f}, {lz:.2f}) m, {len(angles)} beams (0.4° apart), {int(hits.sum())} of them hit an object", flush=True)
    print(f"{'Obstacle':>10} {'Bearing[°]':>10} {'Distance[m]':>11}", flush=True)
    for i, (shape, (ox, oy, _)) in enumerate(OBSTACLES):
        bearing = math.degrees(math.atan2(oy - ly, ox - lx))        # direction from the lidar to the obstacle center (+ left)
        measured = ranges[int(np.argmin(np.abs(angles - bearing)))]
        text = f"{measured:11.2f}" if measured < LIDAR_MAX_RANGE - 1e-3 else f"{'no hit':>11}"
        print(f"{f'{i} {shape}':>10} {bearing:10.1f} {text}", flush=True)
    return int(hits.sum())


if __name__ == "__main__":
    stage = new_scene()
    build_robot(stage)
    add_articulation_root(stage)
    add_differential_controller()
    if args.keyboard:
        add_keyboard_control()
    add_sensor_mount(stage)
    add_camera(stage)
    add_lidar(stage, draw=args.gui or args.keyboard)
    add_obstacles(stage, physics=not args.no_obstacle_physics)
    if args.save:
        save_stage(stage, args.save)

    if args.gui or args.keyboard:
        set_view(eye=(-5.0, -6.0, 5.0), target=(3.0, 0.0, 0.3))

    sim = Sim(app)
    sim.play()
    sim.run(1.0)                             # until the robot settles on the ground
    if args.keyboard:
        print("Click the viewport once, then drive with W (forward) S (backward) A (left) D (right). Close the window to finish.", flush=True)
        sim.wait_until_closed()
    else:
        dx, dy, dz = (round(v, 2) + 0.0 for v in camera_direction(stage))     # + 0.0: turns -0.00 into 0.00
        print(f"Camera looks toward: ({dx:.2f}, {dy:.2f}, {dz:.2f})  ← (1, 0, 0) means the front of the robot", flush=True)
        angles, ranges = read_full_scan(app)
        hit_count = report_lidar(stage, angles, ranges)
        print("Camera image saved:", save_camera_image(app, args.image), flush=True)
        if hit_count:
            print("Result: The lidar sees the obstacles.", flush=True)
        else:
            print("Result: The lidar sees nothing. Without colliders on the obstacles, the beams pass straight through.", flush=True)
        if args.gui:
            sim.wait_until_closed()
    sim.stop()
    app.close()
