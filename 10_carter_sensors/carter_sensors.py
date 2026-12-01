"""Lesson 10: Add an RGB camera and a 2D lidar to the Carter imported from URDF and read the distance to the obstacles.

    ~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py                         # print lidar distances + save a camera image
    ~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py --no-obstacle-physics   # no colliders on the obstacles: the lidar passes through
    ~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py --gui                   # watch in a window
    ~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py --keyboard              # open a window and drive with W A S D
    ~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py --save work/carter_sensors.usd

GUI actions and code
    Right-click chassis_link > Create > Camera           → UsdGeom.Camera (child of chassis_link)
    Create > Sensors > PhysX Lidar > Rotating            → RangeSensorCreateLidar command
    Create > Mesh > Cube · Cylinder · Cone               → UsdGeom.Cube · Cylinder · Cone
    Add > Physics > Rigid Body with Colliders Preset     → UsdPhysics.RigidBodyAPI + CollisionAPI
"""
import argparse
import math
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-obstacle-physics", action="store_true", help="do not give the obstacles colliders")
    parser.add_argument("--image", default="work/carter_camera.png", help="path to save the camera image")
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
sys.path.insert(0, os.path.join(HERE, "..", "08_urdf_import"))
sys.path.insert(0, os.path.join(HERE, "..", "09_carter_drive"))
from common.sim import Sim, new_scene, pose_of, save_stage, set_pose, set_view
from drive_carter import add_differential_controller, add_keyboard_control
from import_carter import BODY, DEFAULT_URDF, find_urdf, import_carter

CAMERA = BODY + "/RGB_Sensor"
LIDAR = BODY + "/Lidar"
CAMERA_POSITION = (0.1, 0.0, 0.33)       # rounded rectangle on the front of the body (where the stereo camera goes)
LIDAR_POSITION = (-0.05, 0.0, 0.42)      # cylinder on top of the body (where the lidar goes)
LIDAR_MAX_RANGE = 100.0
OBSTACLES = [                            # (shape, position)
    ("Cube", (2.0, 0.6, 0.5)),
    ("Cylinder", (2.5, -1.0, 0.5)),
    ("Cone", (-1.5, 1.5, 0.5)),
    ("Cube", (0.5, -2.2, 0.5)),
]


def add_camera(stage):
    """RGB camera as a child of chassis_link: it moves with the body. Looks forward (+X) with +Z up."""
    camera = UsdGeom.Camera.Define(stage, CAMERA)
    camera.CreateFocalLengthAttr(18.15)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 1000.0))
    xform = UsdGeom.Xformable(camera.GetPrim())
    xform.AddTranslateOp().Set(Gf.Vec3d(*CAMERA_POSITION))
    # A USD camera looks along its own -Z with +Y up. Same rotation as Orient (90, -90, 0) in the GUI.
    xform.AddOrientOp().Set(Gf.Quatf(0.5, Gf.Vec3f(0.5, -0.5, -0.5)))
    return camera.GetPrim()


def add_lidar(stage, draw=False):
    """PhysX rotating lidar: 360° horizontally in 0.4° steps, 20 turns per second."""
    enable_extension("isaacsim.sensors.physx")
    omni.kit.commands.execute(
        "RangeSensorCreateLidar", path="/Lidar", parent=BODY,
        min_range=0.4, max_range=LIDAR_MAX_RANGE, horizontal_fov=360.0, horizontal_resolution=0.4,
        vertical_fov=30.0, vertical_resolution=4.0, rotation_rate=20.0, high_lod=False, yaw_offset=0.0,
        draw_points=draw, draw_lines=draw, enable_semantics=False)
    lidar = stage.GetPrimAtPath(LIDAR)
    lidar.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*LIDAR_POSITION))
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
        if physics:                                   # same as Rigid Body with Colliders Preset
            UsdPhysics.RigidBodyAPI.Apply(obstacle.GetPrim())
            UsdPhysics.CollisionAPI.Apply(obstacle.GetPrim())


def camera_direction(stage):
    """Direction the camera looks (unit vector in world coordinates)."""
    m = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(CAMERA))
    return Gf.Vec3d(-m[2][0], -m[2][1], -m[2][2]).GetNormalized()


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
    """Save the view of RGB_Sensor as a PNG."""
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
    lx, ly, lz, _ = (round(v, 2) + 0.0 for v in pose_of(stage.GetPrimAtPath(LIDAR)))     # + 0.0: turns -0.00 into 0.00
    hits = ranges < LIDAR_MAX_RANGE - 1e-3
    print(f"Lidar position: ({lx:.2f}, {ly:.2f}, {lz:.2f}) m, {len(angles)} beams (0.4° apart), {int(hits.sum())} of them hit an object", flush=True)
    print(f"{'Obstacle':>12} {'Bearing[°]':>10} {'Center[m]':>10} {'Measured[m]':>11}", flush=True)
    for i, (shape, _) in enumerate(OBSTACLES):
        ox, oy, _, _ = pose_of(stage.GetPrimAtPath(f"/World/Obstacle_{i}"))
        bearing = math.degrees(math.atan2(oy - ly, ox - lx))        # direction from the lidar to the obstacle center (+ left)
        center = math.hypot(ox - lx, oy - ly)
        measured = ranges[int(np.argmin(np.abs(angles - bearing)))]
        text = f"{measured:11.2f}" if measured < LIDAR_MAX_RANGE - 1e-3 else f"{'no hit':>11}"
        print(f"{f'{i} {shape}':>12} {bearing:10.1f} {center:10.2f} {text}", flush=True)
    return int(hits.sum())


if __name__ == "__main__":
    stage = new_scene()
    import_carter(stage, find_urdf(DEFAULT_URDF))
    add_differential_controller(max_linear=0.5, max_angular=0.5)
    if args.keyboard:
        add_keyboard_control()
    add_camera(stage)
    add_lidar(stage, draw=args.gui or args.keyboard)
    add_obstacles(stage, physics=not args.no_obstacle_physics)
    if args.save:
        save_stage(stage, args.save)
    if args.gui or args.keyboard:
        set_view(eye=(-3.5, -4.5, 4.0), target=(0.8, 0.0, 0.3))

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
