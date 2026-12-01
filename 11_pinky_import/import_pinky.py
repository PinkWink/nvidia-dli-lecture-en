"""Lesson 11: Import PinkLAB's Pinky Pro from a URDF, stand it on the ground, and drive it with motors (differential controller).

    ~/isaacsim/python.sh 11_pinky_import/import_pinky.py                           # read the URDF → import → straight at 0.1 m/s for 3 s
    ~/isaacsim/python.sh 11_pinky_import/import_pinky.py --read-only               # only read the URDF and exit (does not start Isaac Sim)
    ~/isaacsim/python.sh 11_pinky_import/import_pinky.py --wheels 360 360          # give both wheels 360 °/s directly
    ~/isaacsim/python.sh 11_pinky_import/import_pinky.py --linear 0 --angular 1    # turn left in place
    ~/isaacsim/python.sh 11_pinky_import/import_pinky.py --keyboard                # open a window and drive with W A S D
    ~/isaacsim/python.sh 11_pinky_import/import_pinky.py --save work/pinky_scene.usd

The Pinky Pro URDF is built from pinky_description in the official repository https://github.com/pinklab-art/pinky_pro.
How to build it: section 1 of 11_pinky_import/README.md (or bash 11_pinky_import/prepare_pinky.sh).

GUI actions and the code
    File > Import > pinky.urdf · Moveable Base · Target      → URDFParseFile · URDFImportRobot commands (same as Lesson 8)
    Tools > Robotics > OmniGraph Controllers > Differential Controller → og.Controller.edit(...) (same as Lesson 9)
    Solver Type of physicsScene = PGS                               → solverType of PhysxSceneAPI
"""
import argparse
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_URDF = os.path.join(HERE, "..", "work", "pinky_description", "urdf", "pinky.urdf")
ROBOT = "/World/pinky"
BODY = ROBOT + "/base_link"
JOINTS = ROBOT + "/joints"
# The Differential Controller outputs wheel velocities as [left, right]. The joint names are listed in the same order.
WHEEL_JOINTS = ["l_wheel_joint", "r_wheel_joint"]
WHEEL_RADIUS = 0.028          # wheel collision shape in pinky.urdf: <sphere radius="0.028">
WHEEL_DISTANCE = 0.0961       # distance between the ground contact points of the two wheels (wheel_separation in the official Gazebo config)
MAX_LINEAR = 0.2              # speed limit used in this lesson [m/s]
MAX_ANGULAR = 2.0             # [rad/s]
START_HEIGHT = 0.05           # height to place the imported robot at so it is not buried in the ground [m]
GRAPH = "/Graphs/differential_controller"


def find_urdf(path):
    path = os.path.abspath(os.path.expanduser(path))
    if not os.path.exists(path):
        print(f"URDF file not found: {path}")
        print("Build the Pinky Pro URDF first (needs ROS 2 Jazzy):")
        print("  bash ~/nvidia-dli-lecture/11_pinky_import/prepare_pinky.sh")
        sys.exit(1)
    return path


def read_urdf(path):
    """Read the <link> and <joint> elements and print them as tables. A link with no shape is an empty placeholder link for a sensor."""
    robot = ET.parse(path).getroot()
    links = robot.findall("link")
    joints = robot.findall("joint")
    print(f"URDF: {path}", flush=True)
    print(f"Robot name: {robot.get('name')}, {len(links)} links, {len(joints)} joints", flush=True)

    print(f"{'Link':<20} {'Mass[kg]':>8}  Shape", flush=True)
    for link in links:
        mass = link.find("inertial/mass")
        visual = link.find("visual/geometry/mesh")
        shape = link.find("collision/geometry/*")
        if visual is None and shape is None:
            text = "none (empty placeholder link)"
        else:
            text = os.path.basename(visual.get("filename")) if visual is not None else "-"
            if shape is not None and shape.tag == "sphere":
                text += f", collision = sphere (radius {shape.get('radius')} m)"
        print(f"{link.get('name'):<20} {(mass.get('value') if mass is not None else '-'):>8}  {text}", flush=True)

    print(f"{'Joint':<32} {'Type':<11} {'Parent → Child':<40} Axis", flush=True)
    for joint in joints:
        axis = joint.find("axis")
        pair = f"{joint.find('parent').get('link')} → {joint.find('child').get('link')}"
        print(f"{joint.get('name'):<32} {joint.get('type'):<11} {pair:<40} {axis.get('xyz') if axis is not None else '-'}",
              flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", default=DEFAULT_URDF, help="URDF file to import")
    parser.add_argument("--read-only", action="store_true", help="only read the URDF and exit (does not start Isaac Sim)")
    parser.add_argument("--wheels", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                        help="set the Target Velocity of the left · right wheels directly, without the controller [°/s]")
    parser.add_argument("--linear", type=float, default=0.1, help="linear velocity v [m/s] (+ forward)")
    parser.add_argument("--angular", type=float, default=0.0, help="angular velocity ω [rad/s] (+ turns left)")
    parser.add_argument("--seconds", type=float, default=3.0, help="time to simulate [s]")
    parser.add_argument("--keyboard", action="store_true", help="open a window and drive with W A S D")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open until you close it)")
    parser.add_argument("--save", metavar="USD", help="save the scene before Play to this path")
    args = parser.parse_args()
    urdf_path = find_urdf(args.urdf)
    read_urdf(urdf_path)
    if args.read_only:
        sys.exit(0)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not (args.gui or args.keyboard)})

import omni.graph.core as og
import omni.kit.commands
import omni.usd
from isaacsim.core.utils.extensions import enable_extension
from pxr import PhysxSchema, UsdPhysics

sys.path.insert(0, os.path.join(HERE, ".."))
from common.sim import Sim, new_scene, pose_of, save_stage, set_pose, set_view


def use_pgs_solver(stage, scene_path="/World/PhysicsScene"):
    """Switch the physics solver to PGS (GUI: Solver Type of physicsScene).

    With the default solver (TGS) the rear caster of this robot slowly turns by itself while the robot is awake, so the heading drifts 0.26° per second even at rest.
    With PGS it is 0 (measured on the lesson PC).
    """
    PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath(scene_path)).CreateSolverTypeAttr("PGS")


def import_pinky(stage, urdf_path, height=START_HEIGHT, path=ROBOT):
    """Do what the URDF Importer window does, with commands (same order as the Carter in Lesson 8).

    path: Prim path to put the robot at. Give a different one for each robot when adding several (Lesson 35).
    """
    use_pgs_solver(stage)
    enable_extension("isaacsim.asset.importer.urdf")
    from isaacsim.asset.importer.urdf import _urdf

    _, config = omni.kit.commands.execute("URDFCreateImportConfig")
    config.fix_base = False                       # Links: Moveable Base
    config.merge_fixed_joints = True              # default of the window: massless empty links stay as Xforms under the parent link
    config.make_default_prim = False
    config.create_physics_scene = False

    _, robot = omni.kit.commands.execute("URDFParseFile", urdf_path=urdf_path, import_config=config)
    interface = _urdf.acquire_urdf_interface()
    for name in robot.joints:
        drive = robot.joints[name].drive
        if name in WHEEL_JOINTS:
            drive.set_target_type(_urdf.UrdfJointTargetType.JOINT_DRIVE_VELOCITY)    # Target: Velocity
            drive.set_drive_type(_urdf.UrdfJointDriveType.JOINT_DRIVE_FORCE)         # Drive Type: Force (default of the window)
            drive.strength = interface.compute_natural_stiffness(robot, name, drive.natural_frequency)
        else:
            drive.set_target_type(_urdf.UrdfJointTargetType.JOINT_DRIVE_NONE)        # Target: None (caster)

    _, imported = omni.kit.commands.execute("URDFImportRobot", urdf_path=urdf_path, urdf_robot=robot, import_config=config)
    if imported != path:
        omni.kit.commands.execute("MovePrim", path_from=imported, path_to=path)
    prim = stage.GetPrimAtPath(path)
    set_pose(prim, translate=(0.0, 0.0, height))
    return prim


def report_import(stage):
    """Result of the import: rigid links · sensor frames (Xform) · revolute joints."""
    robot = stage.GetPrimAtPath(ROBOT)
    bodies = [p for p in robot.GetChildren() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    print(f"Imported robot: {ROBOT}, {len(bodies)} rigid links", flush=True)
    print(f"{'Rigid link':<20} Sensor frames under it (Xform)", flush=True)
    for body in bodies:
        frames = [c.GetName() for c in body.GetChildren() if c.GetName() not in ("visuals", "collisions")]
        print(f"{body.GetName():<20} {', '.join(frames) if frames else '-'}", flush=True)
    print(f"{'Revolute joint':<21} {'Axis':<4} {'Stiffness':>9} {'Damping':>9}", flush=True)
    for joint in stage.GetPrimAtPath(JOINTS).GetChildren():
        if joint.IsA(UsdPhysics.RevoluteJoint):
            drive = UsdPhysics.DriveAPI(joint, "angular")
            print(f"{joint.GetName():<22} {joint.GetAttribute('physics:axis').Get():<3} "
                  f"{drive.GetStiffnessAttr().Get():9.2f} {drive.GetDampingAttr().Get():9.3f}", flush=True)


def set_wheel_velocity(stage, left, right):
    """Drive > Angular > Target Velocity of the joint [°/s]."""
    for name, value in zip(WHEEL_JOINTS, (left, right)):
        UsdPhysics.DriveAPI(stage.GetPrimAtPath(f"{JOINTS}/{name}"), "angular").GetTargetVelocityAttr().Set(value)


def add_differential_controller(linear=0.0, angular=0.0, max_linear=MAX_LINEAR, max_angular=MAX_ANGULAR):
    """(v, ω) → left · right wheel velocities → joints. Same graph as Lesson 9, with the values set for Pinky Pro."""
    enable_extension("isaacsim.robot.wheeled_robots")
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("DifferentialController", "isaacsim.robot.wheeled_robots.DifferentialController"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
            ],
            keys.SET_VALUES: [
                ("DifferentialController.inputs:wheelRadius", WHEEL_RADIUS),
                ("DifferentialController.inputs:wheelDistance", WHEEL_DISTANCE),
                ("DifferentialController.inputs:linearVelocity", linear),
                ("DifferentialController.inputs:angularVelocity", angular),
                ("DifferentialController.inputs:maxLinearSpeed", max_linear),
                ("DifferentialController.inputs:maxAngularSpeed", max_angular),
                ("ArticulationController.inputs:targetPrim", ROBOT),
                ("ArticulationController.inputs:jointNames", WHEEL_JOINTS),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "DifferentialController.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                ("DifferentialController.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
            ],
        },
    )


def add_keyboard_control(key_linear=MAX_LINEAR, key_angular=MAX_ANGULAR):
    """W - S → linear velocity, A - D → angular velocity. A value goes out only while the key is held down."""
    keys = og.Controller.Keys
    nodes, values, connects = [], [], []
    for key in "WASD":
        nodes += [(key, "omni.graph.nodes.ReadKeyboardState"), (f"ToDouble{key}", "omni.graph.nodes.ToDouble")]
        values += [(f"{key}.inputs:key", key)]
        connects += [(f"{key}.outputs:isPressed", f"ToDouble{key}.inputs:value")]
    for name, plus, minus, scale, target in (("Linear", "W", "S", key_linear, "linearVelocity"),
                                             ("Angular", "A", "D", key_angular, "angularVelocity")):
        nodes += [(f"Sub{name}", "omni.graph.nodes.Subtract"), (f"Scale{name}", "omni.graph.nodes.ConstantDouble"),
                  (f"Speed{name}", "omni.graph.nodes.Multiply")]
        values += [(f"Scale{name}.inputs:value", scale)]
        connects += [(f"ToDouble{plus}.outputs:converted", f"Sub{name}.inputs:a"),
                     (f"ToDouble{minus}.outputs:converted", f"Sub{name}.inputs:b"),
                     (f"Sub{name}.outputs:difference", f"Speed{name}.inputs:a"),
                     (f"Scale{name}.inputs:value", f"Speed{name}.inputs:b"),
                     (f"Speed{name}.outputs:product", f"{GRAPH}/DifferentialController.inputs:{target}")]
    og.Controller.edit(GRAPH, {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connects})


def set_velocity(linear, angular):
    og.Controller.attribute(GRAPH + "/DifferentialController.inputs:linearVelocity").set(linear)
    og.Controller.attribute(GRAPH + "/DifferentialController.inputs:angularVelocity").set(angular)


def print_header():
    print(f"{'Time[s]':>8} {'x[m]':>8} {'y[m]':>8} {'z[m]':>8} {'Yaw[°]':>8}", flush=True)


def print_pose(time, prim):
    x, y, z, yaw = pose_of(prim)
    print(f"{time:8.1f} {round(x, 3) + 0.0:8.3f} {round(y, 3) + 0.0:8.3f} {round(z, 3) + 0.0:8.3f} {round(yaw, 1) + 0.0:8.1f}",
          flush=True)


if __name__ == "__main__":
    stage = new_scene()
    import_pinky(stage, urdf_path)
    report_import(stage)
    use_controller = args.wheels is None
    if args.keyboard:
        add_differential_controller()
        add_keyboard_control()
    elif use_controller:
        add_differential_controller()             # stays still at first; the velocity is given after it settles on the ground
    if args.save:
        save_stage(stage, args.save)
    if args.gui or args.keyboard:
        set_view(eye=(-0.35, -0.45, 0.35), target=(0.1, 0.0, 0.04))

    body = stage.GetPrimAtPath(BODY)
    sim = Sim(app)
    sim.play()
    sim.run(1.0)                              # until it settles on the ground
    if args.keyboard:
        print("Click the viewport once, then drive with W (forward) S (backward) A (left) D (right). Close the window to finish.", flush=True)
        sim.wait_until_closed()
    else:
        if use_controller:
            set_velocity(args.linear, args.angular)
        else:
            set_wheel_velocity(stage, *args.wheels)
        start = sim.time
        x0, y0, _, yaw0 = pose_of(body)
        print_header()
        print_pose(0.0, body)
        sim.run(args.seconds, every=0.5, report=lambda t: print_pose(t - start, body))
        x, y, z, yaw = pose_of(body)
        turn = (yaw - yaw0 + 180.0) % 360.0 - 180.0          # into -180° ~ +180°
        if use_controller:
            print(f"Result: v = {args.linear:g} m/s, ω = {args.angular:g} rad/s for {args.seconds:g} s → "
                  f"moved ({x - x0:.3f}, {y - y0:.3f}) m, turned {turn:+.1f}°.", flush=True)
        else:
            print(f"Result: left {args.wheels[0]:g} °/s, right {args.wheels[1]:g} °/s for {args.seconds:g} s → "
                  f"moved ({x - x0:.3f}, {y - y0:.3f}) m, turned {turn:+.1f}°.", flush=True)
        if args.gui:
            if use_controller:
                set_velocity(0.0, 0.0)
            else:
                set_wheel_velocity(stage, 0.0, 0.0)
            sim.wait_until_closed()
    sim.stop()
    app.close()
