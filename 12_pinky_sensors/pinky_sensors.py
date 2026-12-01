"""Lesson 12: Add lidar · camera · ultrasonic · IMU sensors to Pinky Pro and read their values.

    ~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py                         # print the sensor values + save a camera image
    ~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py --wall 0.5              # move the front wall to 0.5 m and check the ultrasonic value
    ~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py --no-obstacle-physics   # no colliders on the obstacles: lidar · ultrasonic pass through
    ~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py --gui                   # watch in a window
    ~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py --keyboard              # open a window and drive with W A S D

The URDF only has the sensor frames (empty links). The Isaac Sim sensors are created as children of those frames.
    rplidar_link       → Create > Sensors > PhysX Lidar > Rotating    (RPLidar C1: 360°, 0.05 ~ 12 m)
    front_camera_link  → Create > Camera                               (horizontal field of view 66°)
    ultrasonic_link    → a PhysX Lidar narrowed to a small fan, used like an ultrasonic sensor (15°, 0.02 ~ 4 m)
    imu_link           → Create > Sensors > Imu Sensor                 (acceleration · angular velocity · orientation)
"""
import argparse
import math
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--wall", type=float, default=1.0, help="distance to the wall in front of the robot [m]")
    parser.add_argument("--no-obstacle-physics", action="store_true", help="do not give the obstacles colliders")
    parser.add_argument("--image", default="work/pinky_camera.png", help="path to save the camera image")
    parser.add_argument("--keyboard", action="store_true", help="open a window and drive with W A S D")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open until you close it)")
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
sys.path.insert(0, os.path.join(HERE, "..", "11_pinky_import"))
from common.sim import Sim, new_scene, pose_of, save_stage, set_pose, set_view
from import_pinky import (BODY, DEFAULT_URDF, ROBOT, add_differential_controller, add_keyboard_control, find_urdf, import_pinky,
                          set_velocity)

LIDAR_LINK = ROBOT + "/rplidar_mount/rplidar_link"            # empty link in the URDF = sensor frame
CAMERA_LINK = ROBOT + "/front_camera_mount/front_camera_link"
ULTRASONIC_LINK = BODY + "/ultrasonic_link"
IMU_LINK = BODY + "/imu_link"
IMU = IMU_LINK + "/Imu_Sensor"
LIDAR = LIDAR_LINK + "/Lidar"
CAMERA = CAMERA_LINK + "/Camera"
ULTRASONIC = ULTRASONIC_LINK + "/Ultrasonic"
LIDAR_RANGE = (0.15, 12.0)        # RPLidar C1 starts at 0.05 m, but 0.15 m keeps it from seeing the robot's own body (LED bar · screen)
ULTRASONIC_RANGE = (0.02, 4.0)
ULTRASONIC_FOV = 15.0             # angle the ultrasonic beam spreads over [°]
CAMERA_HFOV = 66.0                # horizontal_fov 1.1519 rad in the official Gazebo config
OBSTACLES = [                     # (shape, position, size) — obstacles sized for a small robot. Must be taller than the lidar height (0.125 m) to be seen
    ("Cube", (0.5, 0.3, 0.1), (0.1, 0.1, 0.2)),
    ("Cylinder", (0.4, -0.3, 0.1), (0.1, 0.1, 0.2)),
    ("Cone", (-0.4, 0.3, 0.1), (0.15, 0.15, 0.2)),
    ("Cube", (0.0, -0.5, 0.1), (0.1, 0.1, 0.2)),
]
WALL = "/World/Wall"


def of_robot(path, robot):
    """Turn a Prim path of the default robot (/World/pinky) into the same place on another robot (Lesson 35: several robots)."""
    return robot + path[len(ROBOT):]


def add_lidar(stage, draw=False, robot=ROBOT):
    """2D lidar: a child of rplidar_link. Scans 360° horizontally in 0.5° steps, 10 turns per second."""
    enable_extension("isaacsim.sensors.physx")
    omni.kit.commands.execute(
        "RangeSensorCreateLidar", path="/Lidar", parent=of_robot(LIDAR_LINK, robot),
        min_range=LIDAR_RANGE[0], max_range=LIDAR_RANGE[1], horizontal_fov=360.0, horizontal_resolution=0.5,
        vertical_fov=1.0, vertical_resolution=1.0, rotation_rate=10.0, high_lod=False, yaw_offset=0.0,
        draw_points=False, draw_lines=draw, enable_semantics=False)
    return stage.GetPrimAtPath(of_robot(LIDAR, robot))


def add_ultrasonic(stage, draw=False):
    """Ultrasonic sensor: there is no dedicated sensor, so a PhysX Lidar is made into a narrow fan (15°) and the nearest value is the distance."""
    enable_extension("isaacsim.sensors.physx")
    omni.kit.commands.execute(
        "RangeSensorCreateLidar", path="/Ultrasonic", parent=ULTRASONIC_LINK,
        min_range=ULTRASONIC_RANGE[0], max_range=ULTRASONIC_RANGE[1], horizontal_fov=ULTRASONIC_FOV, horizontal_resolution=1.0,
        vertical_fov=1.0, vertical_resolution=1.0, rotation_rate=0.0, high_lod=False, yaw_offset=0.0,
        draw_points=False, draw_lines=draw, enable_semantics=False)
    return stage.GetPrimAtPath(ULTRASONIC)


def add_imu(stage, robot=ROBOT):
    """IMU: a child of imu_link. Measures the acceleration · angular velocity · orientation at this frame."""
    enable_extension("isaacsim.sensors.physics")
    omni.kit.commands.execute("IsaacSensorCreateImuSensor", path="/Imu_Sensor", parent=of_robot(IMU_LINK, robot))
    return stage.GetPrimAtPath(of_robot(IMU, robot))


def read_imu():
    """One IMU reading: (acceleration [m/s²], angular velocity [rad/s]). In the sensor's own frame."""
    from isaacsim.sensors.physics import _sensor
    reading = _sensor.acquire_imu_sensor_interface().get_sensor_reading(IMU)
    acc = (reading.lin_acc_x, reading.lin_acc_y, reading.lin_acc_z)
    gyro = (reading.ang_vel_x, reading.ang_vel_y, reading.ang_vel_z)
    return [round(float(v), 2) + 0.0 for v in acc], [round(float(v), 2) + 0.0 for v in gyro]


def add_camera(stage, robot=ROBOT):
    """Camera: a child of front_camera_link. Rotated so that the +X of the link is the direction the camera looks."""
    camera = UsdGeom.Camera.Define(stage, of_robot(CAMERA, robot))
    aperture = 20.955                                                   # horizontal sensor size [mm] (USD default)
    camera.CreateHorizontalApertureAttr(aperture)
    camera.CreateVerticalApertureAttr(aperture * 9.0 / 16.0)             # 16 : 9 (1280 × 720)
    camera.CreateFocalLengthAttr(aperture / 2.0 / math.tan(math.radians(CAMERA_HFOV / 2.0)))   # field of view 66° → 16.1 mm
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    # A USD camera looks along its own -Z with +Y up. Same rotation as Orient (90, -90, 0) in the GUI.
    UsdGeom.Xformable(camera.GetPrim()).AddOrientOp().Set(Gf.Quatf(0.5, Gf.Vec3f(0.5, -0.5, -0.5)))
    return camera.GetPrim()


def add_obstacles(stage, wall_distance=1.0, physics=True):
    """Four small obstacles and a wall in front of the robot. PhysX sensors only see objects that have colliders."""
    prims = []
    for i, (shape, position, size) in enumerate(OBSTACLES):
        obstacle = getattr(UsdGeom, shape).Define(stage, f"/World/Obstacle_{i}")
        if shape == "Cube":
            obstacle.CreateSizeAttr(1.0)
        else:
            obstacle.CreateRadiusAttr(0.5)
            obstacle.CreateHeightAttr(1.0)
            obstacle.CreateAxisAttr(UsdGeom.Tokens.z)
        set_pose(obstacle.GetPrim(), translate=position, scale=size)
        obstacle.CreateDisplayColorAttr([Gf.Vec3f(0.8, 0.3, 0.25)])
        prims.append(obstacle.GetPrim())
    wall = UsdGeom.Cube.Define(stage, WALL)
    wall.CreateSizeAttr(1.0)
    wall.CreateDisplayColorAttr([Gf.Vec3f(0.3, 0.45, 0.8)])
    set_pose(wall.GetPrim(), translate=(wall_distance + 0.01, 0.0, 0.1), scale=(0.02, 0.3, 0.2))   # so that the front face is at wall_distance
    prims.append(wall.GetPrim())
    if physics:
        for prim in prims:
            UsdPhysics.CollisionAPI.Apply(prim)


def read_scan(app, path, full_circle):
    """Values of a PhysX Lidar. A rotating one gives only part per frame, so collect until a full turn is filled. → (angle[°], distance[m])"""
    from isaacsim.sensors.physx import _range_sensor
    interface = _range_sensor.acquire_lidar_sensor_interface()
    scan = {}
    for _ in range(60):
        app.update()
        azimuth = np.degrees(interface.get_azimuth_data(path))
        depth = interface.get_linear_depth_data(path)
        if depth.size == 0:
            continue
        for a, d in zip(azimuth, depth[:, 0]):
            scan[round(float(a), 1)] = float(d)
        if not full_circle or len(scan) >= 720:
            break
    angles = np.array(sorted(scan))
    return angles, np.array([scan[a] for a in angles])


def save_camera_image(app, path, size=(1280, 720)):
    import omni.replicator.core as rep
    from PIL import Image
    render_product = rep.create.render_product(CAMERA, size)
    annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    annotator.attach([render_product])
    for _ in range(60):
        app.update()
    data = annotator.get_data()
    path = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    Image.fromarray(np.asarray(data)[:, :, :3]).save(path)
    annotator.detach()
    return path


def report_lidar(stage, angles, ranges):
    """Print the distance the lidar measured for each obstacle. The bearing is 0° at the front of the robot (+X), + to the left."""
    lidar = stage.GetPrimAtPath(LIDAR)
    to_lidar = omni.usd.get_world_transform_matrix(lidar).GetInverse()
    lx, ly, lz, _ = pose_of(lidar)
    hits = ranges < LIDAR_RANGE[1] - 1e-3
    print(f"Lidar position: ({round(lx, 3) + 0.0:.3f}, {round(ly, 3) + 0.0:.3f}, {lz:.3f}) m, "
          f"{len(angles)} beams (0.5° apart), {int(hits.sum())} of them hit an object", flush=True)
    print(f"{'Object':>11} {'Bearing[°]':>10} {'Center[m]':>10} {'Measured[m]':>11}", flush=True)
    names = [f"{i} {shape}" for i, (shape, _, _) in enumerate(OBSTACLES)] + ["Wall"]
    paths = [f"/World/Obstacle_{i}" for i in range(len(OBSTACLES))] + [WALL]
    for name, path in zip(names, paths):
        ox, oy, _, _ = pose_of(stage.GetPrimAtPath(path))
        bearing = math.degrees(math.atan2(oy - ly, ox - lx))
        local = to_lidar.Transform(Gf.Vec3d(ox, oy, lz))            # direction in the lidar's own frame (rplidar_link is turned 180°)
        azimuth = math.degrees(math.atan2(local[1], local[0]))
        diff = np.abs((angles - azimuth + 180.0) % 360.0 - 180.0)
        measured = ranges[int(np.argmin(diff))]
        text = f"{measured:11.2f}" if measured < LIDAR_RANGE[1] - 1e-3 else f"{'no hit':>11}"
        print(f"{name:>12} {bearing:9.1f} {math.hypot(ox - lx, oy - ly):10.2f} {text}", flush=True)
    return int(hits.sum())


if __name__ == "__main__":
    stage = new_scene()
    import_pinky(stage, find_urdf(DEFAULT_URDF))
    add_differential_controller()
    if args.keyboard:
        add_keyboard_control()
    show = args.gui or args.keyboard
    add_lidar(stage, draw=show)
    add_ultrasonic(stage, draw=show)
    add_camera(stage)
    add_imu(stage)
    add_obstacles(stage, wall_distance=args.wall, physics=not args.no_obstacle_physics)
    if args.save:
        save_stage(stage, args.save)
    if show:
        set_view(eye=(-0.7, -0.9, 0.8), target=(0.3, 0.0, 0.05))

    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    if args.keyboard:
        print("Click the viewport once, then drive with W (forward) S (backward) A (left) D (right). Close the window to finish.", flush=True)
        sim.wait_until_closed()
    else:
        angles, ranges = read_scan(app, LIDAR, full_circle=True)
        hit_count = report_lidar(stage, angles, ranges)
        _, sonar = read_scan(app, ULTRASONIC, full_circle=False)
        nearest = float(sonar.min()) if sonar.size else ULTRASONIC_RANGE[1]
        ux = pose_of(stage.GetPrimAtPath(ULTRASONIC))[0]
        if nearest < ULTRASONIC_RANGE[1] - 1e-3:
            print(f"Ultrasonic: nearest of {sonar.size} beams {nearest:.3f} m (actual sensor-to-wall distance {args.wall - ux:.3f} m)", flush=True)
        else:
            print(f"Ultrasonic: no hit on any of the {sonar.size} beams (max {ULTRASONIC_RANGE[1]:g} m)", flush=True)
        print("Camera image saved:", save_camera_image(app, args.image), flush=True)
        acc, gyro = read_imu()
        print("IMU (at rest)        : acceleration ({:.2f}, {:.2f}, {:.2f}) m/s², angular velocity ({:.2f}, {:.2f}, {:.2f}) rad/s".format(*acc, *gyro),
              flush=True)
        set_velocity(0.0, 1.0)                   # turn left in place at 1 rad/s
        sim.run(1.0)
        acc, gyro = read_imu()
        print("IMU (turning 1 rad/s): acceleration ({:.2f}, {:.2f}, {:.2f}) m/s², angular velocity ({:.2f}, {:.2f}, {:.2f}) rad/s".format(*acc, *gyro),
              flush=True)
        set_velocity(0.0, 0.0)
        if hit_count:
            print("Result: The lidar and the ultrasonic sensor see the obstacles.", flush=True)
        else:
            print("Result: The lidar and the ultrasonic sensor see nothing. Without colliders, the beams pass straight through.", flush=True)
        if args.gui:
            sim.wait_until_closed()
    sim.stop()
    app.close()
