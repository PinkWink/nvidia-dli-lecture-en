"""Builds in code the SimpleRobot that Lesson 4 made with the mouse: body · 4 wheels · revolute joints · rear-wheel drive.

    ~/isaacsim/python.sh 04_build_robot/build_robot.py                         # drive forward for 4 s with the rear wheels at 50 °/s
    ~/isaacsim/python.sh 04_build_robot/build_robot.py --left 50 --right -50   # turn in place
    ~/isaacsim/python.sh 04_build_robot/build_robot.py --no-joints --seconds 1.5   # no joints: the parts fall separately
    ~/isaacsim/python.sh 04_build_robot/build_robot.py --left 50 --right -50 --round-wheels   # compare with perfectly round wheels
    ~/isaacsim/python.sh 04_build_robot/build_robot.py --gui                   # watch in a window
    ~/isaacsim/python.sh 04_build_robot/build_robot.py --save work/simple_robot.usd

GUI actions and code
    Create > Xform, drag to make a child         → UsdGeom.Xform / use paths like /World/SimpleRobot/...
    Create > Mesh > Cube · Cylinder              → CreateMeshPrimWithDefaultXform command (the very command the menu calls)
    Rigid Body with Colliders Preset             → UsdPhysics.RigidBodyAPI + CollisionAPI (convexHull approximation for a Mesh)
    Create > Physics > Joint > Revolute Joint    → UsdPhysics.RevoluteJoint (Body 0 · Body 1 · Axis · Local Rotation)
    Add > Physics > Angular Drive                → UsdPhysics.DriveAPI (Damping · Target Velocity)
"""
import argparse
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--left", type=float, default=50.0, help="Target Velocity of the rear left wheel [°/s]")
    parser.add_argument("--right", type=float, default=50.0, help="Target Velocity of the rear right wheel [°/s]")
    parser.add_argument("--no-joints", action="store_true", help="do not create the joints")
    parser.add_argument("--round-wheels", action="store_true", help="make the wheels perfectly round cylinders (UsdGeom.Cylinder) instead of a Mesh")
    parser.add_argument("--seconds", type=float, default=4.0, help="time to simulate [s]")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open after the run until you close it)")
    parser.add_argument("--save", metavar="USD", help="save the scene to this path before Play")
    args = parser.parse_args()
    app = SimulationApp({"headless": not args.gui})

# The imports below work only after SimulationApp has been created.
import omni.kit.commands
from pxr import Gf, UsdGeom, UsdPhysics

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from common.sim import Sim, new_scene, pose_of, save_stage, set_pose, set_view

ROBOT = "/World/SimpleRobot"
BODY = ROBOT + "/Cube"
BODY_SCALE = (2.0, 1.0, 0.5)             # body: length 2 m · width 1 m · height 0.5 m
WHEEL_SCALE = (0.75, 0.75, 0.25)         # wheel: diameter 0.75 m · width 0.25 m
WHEEL_RADIUS = 0.375
WHEEL_DISTANCE = 1.5                     # distance between the left and right wheels
WHEELS = {                               # name: position seen from the body center (x forward, y left)
    "Front_Left": (0.5, 0.75, 0.0),
    "Front_Right": (0.5, -0.75, 0.0),
    "Rear_Left": (-0.5, 0.75, 0.0),
    "Rear_Right": (-0.5, -0.75, 0.0),
}
DRIVEN = ("Rear_Left", "Rear_Right")     # driven wheels


def quat_x(degrees):
    """Rotation by degrees about the X axis (the value that goes into a joint's Local Rotation)."""
    q = Gf.Rotation(Gf.Vec3d(1, 0, 0), degrees).GetQuat()
    return Gf.Quatf(q.GetReal(), Gf.Vec3f(*q.GetImaginary()))


def add_mesh(stage, path, shape):
    """Create > Mesh > Cube · Cylinder. It is the same command as the menu, so the Mesh matches the GUI one down to every point.

    The Cylinder is not a perfect circle but a 32-sided prism (diameter 1 m · height 1 m, axis Z).
    """
    omni.kit.commands.execute("CreateMeshPrimWithDefaultXform", prim_type=shape, prim_path=path,
                              select_new_prim=False, prepend_default_prim=False)
    return stage.GetPrimAtPath(path)


def make_rigid(prim):
    """Rigid Body with Colliders Preset."""
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.CollisionAPI.Apply(prim)
    if prim.IsA(UsdGeom.Mesh):      # collision shape of a moving Mesh: the convex hull that wraps its points
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")


def build_robot(stage, joints=True, round_wheels=False):
    """Builds the SimpleRobot. Returns: {wheel name: joint Prim}.

    With round_wheels=True the wheels are perfectly round UsdGeom.Cylinder prims instead of 32-sided Meshes.
    Driving straight is the same, but turning in place turns more (see "Wheel shape and turning" in the README).
    """
    # ── Xform that groups the whole robot. Place it slightly above the wheel radius of 0.375 m ──
    robot = UsdGeom.Xform.Define(stage, ROBOT)
    set_pose(robot.GetPrim(), translate=(0.0, 0.0, 0.4))

    # ── Body ──────────────────────────────────────────────────────────
    body = add_mesh(stage, BODY, "Cube")
    UsdGeom.Gprim(body).CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.7, 0.2)])
    set_pose(body, scale=BODY_SCALE)
    make_rigid(body)

    joint_prims = {}
    for name, position in WHEELS.items():
        # ── Wheel: lay the cylinder down by 90° about X ──────────────
        path = f"{ROBOT}/{name}_Wheel"
        if round_wheels:
            cylinder = UsdGeom.Cylinder.Define(stage, path)
            cylinder.CreateRadiusAttr(0.5)
            cylinder.CreateHeightAttr(1.0)
            cylinder.CreateAxisAttr(UsdGeom.Tokens.z)
            wheel = cylinder.GetPrim()
        else:
            wheel = add_mesh(stage, path, "Cylinder")
        UsdGeom.Gprim(wheel).CreateDisplayColorAttr([Gf.Vec3f(0.15, 0.15, 0.17)])
        set_pose(wheel, translate=position, rotate_xyz=(90.0, 0.0, 0.0), scale=WHEEL_SCALE)
        make_rigid(wheel)
        if not joints:
            continue

        # ── Revolute joint: Body 0 = body, Body 1 = wheel ────────────
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{ROBOT}/{name}_Wheel/{name}_Joint")
        joint.CreateBody0Rel().SetTargets([BODY])
        joint.CreateBody1Rel().SetTargets([wheel.GetPath()])
        joint.CreateAxisAttr("Y")                               # wheel axis = the robot's left direction
        # The joint position is written in each body's coordinates. The body has a Scale, so divide by it.
        local = [p / s for p, s in zip(position, BODY_SCALE)]   # (0.5, 0.75, 0) → (0.25, 0.75, 0)
        joint.CreateLocalPos0Attr(Gf.Vec3f(*local))
        joint.CreateLocalRot0Attr(quat_x(0.0))                  # Local Rotation 0 = (0, 0, 0)
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr(quat_x(-90.0))                # Local Rotation 1 = (-90, 0, 0): undoes the 90° lay-down
        joint_prims[name] = joint.GetPrim()

        # ── Rear-wheel drive: a large Damping gives velocity control ──
        if name in DRIVEN:
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(0.0)
            drive.CreateDampingAttr(10000.0)
            drive.CreateTargetVelocityAttr(0.0)
    return joint_prims


def set_wheel_speed(joint_prims, left, right):
    """Rear wheel Target Velocity [°/s]."""
    UsdPhysics.DriveAPI(joint_prims["Rear_Left"], "angular").GetTargetVelocityAttr().Set(left)
    UsdPhysics.DriveAPI(joint_prims["Rear_Right"], "angular").GetTargetVelocityAttr().Set(right)


def print_header():
    print(f"{'time[s]':>8} {'x[m]':>8} {'y[m]':>8} {'z[m]':>8} {'yaw[°]':>8}", flush=True)


def print_pose(time, prim):
    x, y, z, yaw = pose_of(prim)
    print(f"{time:8.2f} {x:8.3f} {y:8.3f} {z:8.3f} {yaw:8.1f}", flush=True)


if __name__ == "__main__":
    stage = new_scene()
    joint_prims = build_robot(stage, joints=not args.no_joints, round_wheels=args.round_wheels)
    if joint_prims:
        set_wheel_speed(joint_prims, args.left, args.right)
    if args.save:
        save_stage(stage, args.save)

    if args.gui:
        set_view(eye=(4.0, -6.0, 4.0), target=(1.0, 0.0, 0.3))

    body = stage.GetPrimAtPath(BODY)
    sim = Sim(app)
    sim.play()
    print_header()
    print_pose(sim.time, body)
    sim.run(args.seconds, every=0.5, report=lambda t: print_pose(t, body))

    x, y, z, yaw = pose_of(body)
    if args.no_joints:
        wheel_z = pose_of(stage.GetPrimAtPath(ROBOT + "/Front_Left_Wheel"))[2]
        print(f"Result: there are no joints, so the parts fell separately (body z = {z:.2f} m, wheel z = {wheel_z:.2f} m).", flush=True)
    else:
        print(f"Result: in {args.seconds:g} s the robot moved {x:.2f} m forward, yaw {yaw:+.1f}°.", flush=True)

    if args.gui:
        if joint_prims:
            set_wheel_speed(joint_prims, 0.0, 0.0)      # stop so it does not leave the screen
        sim.wait_until_closed()
    sim.stop()
    app.close()
