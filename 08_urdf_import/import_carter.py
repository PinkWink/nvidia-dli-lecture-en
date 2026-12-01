"""Lesson 8: Read carter.urdf and import it into an Isaac Sim scene with the URDF Importer.

    ~/isaacsim/python.sh 08_urdf_import/import_carter.py                 # read the URDF → import → set it down on the ground
    ~/isaacsim/python.sh 08_urdf_import/import_carter.py --read-only     # only read the URDF and finish (does not start Isaac Sim)
    ~/isaacsim/python.sh 08_urdf_import/import_carter.py --fixed-base    # Static Base: fix the body in the air
    ~/isaacsim/python.sh 08_urdf_import/import_carter.py --gui           # watch in a window
    ~/isaacsim/python.sh 08_urdf_import/import_carter.py --save work/carter_scene.usd

GUI actions and code
    File > Import > carter.urdf                         → URDFParseFile command (reads the URDF into robot data)
    Links: Moveable Base                                → import_config.fix_base = False
    Target in the joint table (Velocity / None)         → robot.joints[name].drive.set_target_type(...)
    Joint Configuration: Natural Frequency · Force      → drive.set_drive_type(...) · compute_natural_stiffness(...)
    Import button                                       → URDFImportRobot command
"""
import argparse
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_URDF = os.path.join(HERE, "..", "work", "carter", "urdf", "carter.urdf")
ROBOT = "/World/carter"
BODY = ROBOT + "/chassis_link"
JOINTS = ROBOT + "/joints"
WHEEL_JOINTS = ("left_wheel", "right_wheel")      # wheels turned by a motor: Target = Velocity
START_HEIGHT = 0.3                                # height that keeps the imported robot from being buried in the ground [m]


def find_urdf(path):
    path = os.path.abspath(os.path.expanduser(path))
    if not os.path.exists(path):
        print(f"URDF file not found: {path}")
        print("First copy the Carter that ships with Isaac Sim:")
        print("  mkdir -p ~/nvidia-dli-lecture/work")
        print("  cp -r ~/isaacsim/exts/isaacsim.asset.importer.urdf/data/urdf/robots/carter ~/nvidia-dli-lecture/work/")
        sys.exit(1)
    return path


def read_urdf(path):
    """A URDF is XML. Read <link> and <joint>, print them as tables and return (link names, joint info)."""
    robot = ET.parse(path).getroot()
    links = robot.findall("link")
    joints = robot.findall("joint")
    print(f"URDF: {path}", flush=True)
    print(f"Robot name: {robot.get('name')}, {len(links)} links, {len(joints)} joints", flush=True)

    print(f"{'Link':<18} {'Mass[kg]':>8}  Collision shape", flush=True)
    for link in links:
        mass = link.find("inertial/mass")
        shape = link.find("collision/geometry/*")
        if shape is None:
            text = "none"
        elif shape.tag == "cylinder":
            text = f"cylinder (radius {shape.get('radius')} m, width {shape.get('length')} m)"
        elif shape.tag == "box":
            text = f"box ({shape.get('size')} m)"
        else:
            text = shape.tag
        print(f"{link.get('name'):<18} {(mass.get('value') if mass is not None else '-'):>8}  {text}", flush=True)

    print(f"{'Joint':<12} {'Type':<11} {'Parent → child':<36} {'Axis':<7} Position (x y z)", flush=True)
    info = []
    for joint in joints:
        axis = joint.find("axis")
        origin = joint.find("origin")
        row = {
            "name": joint.get("name"),
            "type": joint.get("type"),
            "parent": joint.find("parent").get("link"),
            "child": joint.find("child").get("link"),
            "axis": axis.get("xyz") if axis is not None else "-",
            "xyz": origin.get("xyz") if origin is not None else "0 0 0",
        }
        info.append(row)
        print(f"{row['name']:<12} {row['type']:<11} {row['parent'] + ' → ' + row['child']:<36} {row['axis']:<7} {row['xyz']}",
              flush=True)
    return [link.get("name") for link in links], info


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", default=DEFAULT_URDF, help="URDF file to import")
    parser.add_argument("--read-only", action="store_true", help="only read the URDF and finish (does not start Isaac Sim)")
    parser.add_argument("--fixed-base", action="store_true", help="import as Static Base (fixes the body)")
    parser.add_argument("--seconds", type=float, default=2.0, help="time to simulate [s]")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open after the run until you close it)")
    parser.add_argument("--save", metavar="USD", help="save the scene before Play to this path")
    args = parser.parse_args()
    urdf_path = find_urdf(args.urdf)
    read_urdf(urdf_path)
    if args.read_only:
        sys.exit(0)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui})

import omni.kit.commands
import omni.usd
from isaacsim.core.utils.extensions import enable_extension
from pxr import UsdPhysics

sys.path.insert(0, os.path.join(HERE, ".."))
from common.sim import Sim, new_scene, pose_of, save_stage, set_pose, set_view


def import_carter(stage, urdf_path, fixed_base=False, height=START_HEIGHT):
    """Do what the URDF Importer window does, with commands. Returns the Prim path of the imported robot."""
    enable_extension("isaacsim.asset.importer.urdf")
    from isaacsim.asset.importer.urdf import _urdf

    _, config = omni.kit.commands.execute("URDFCreateImportConfig")
    config.fix_base = fixed_base                  # Links: Moveable Base (False) / Static Base (True)
    config.merge_fixed_joints = False             # keep links attached by fixed joints (com_offset · imu) as separate links
    config.make_default_prim = False              # do not change the default prim of the scene (/World)
    config.create_physics_scene = False           # new_scene() already made the physics scene

    # Read the URDF into robot data, then set how each joint is driven (the joint table in the Importer window)
    _, robot = omni.kit.commands.execute("URDFParseFile", urdf_path=urdf_path, import_config=config)
    interface = _urdf.acquire_urdf_interface()
    for name in robot.joints:
        drive = robot.joints[name].drive
        if name in WHEEL_JOINTS:
            drive.set_target_type(_urdf.UrdfJointTargetType.JOINT_DRIVE_VELOCITY)    # Target: Velocity (driven by velocity)
            # Same as the window defaults: Drive Type = Force, strength computed from Natural Frequency (25).
            # With Force this is (frequency² = 625) × (inertia turned by the joint 0.493) = about 308.
            drive.set_drive_type(_urdf.UrdfJointDriveType.JOINT_DRIVE_FORCE)
            drive.strength = interface.compute_natural_stiffness(robot, name, drive.natural_frequency)
        else:
            drive.set_target_type(_urdf.UrdfJointTargetType.JOINT_DRIVE_NONE)        # Target: None (no motor, caster)

    _, path = omni.kit.commands.execute("URDFImportRobot", urdf_path=urdf_path, urdf_robot=robot, import_config=config)
    prim = stage.GetPrimAtPath(path)
    if str(prim.GetPath()) != ROBOT:              # if it is created as /carter, move it under /World
        omni.kit.commands.execute("MovePrim", path_from=path, path_to=ROBOT)
        prim = stage.GetPrimAtPath(ROBOT)
    set_pose(prim, translate=(0.0, 0.0, height))
    return prim


def report_import(stage):
    """Import result: links (Xform) · joints (joints folder) · where the Articulation Root is."""
    robot = stage.GetPrimAtPath(ROBOT)
    links = [p.GetName() for p in robot.GetChildren() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    print(f"Imported robot: {ROBOT}, {len(links)} links (rigid bodies): {', '.join(links)}", flush=True)
    roots = [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    print(f"Articulation Root: {', '.join(roots) if roots else 'none'}", flush=True)
    print(f"{'Joint':<12} {'USD type':<22} {'Axis':<4} {'Body 0 → Body 1':<36} {'Stiffness':>9} {'Damping':>9}", flush=True)
    for joint in stage.GetPrimAtPath(JOINTS).GetChildren():
        body0 = (UsdPhysics.Joint(joint).GetBody0Rel().GetTargets() or [None])[0]
        body1 = (UsdPhysics.Joint(joint).GetBody1Rel().GetTargets() or [None])[0]
        bodies = f"{body0.name if body0 else '-'} → {body1.name if body1 else '-'}"
        axis = joint.GetAttribute("physics:axis").Get() if joint.HasAttribute("physics:axis") else "-"
        drive = UsdPhysics.DriveAPI(joint, "angular")
        if joint.HasAPI(UsdPhysics.DriveAPI, "angular"):
            text = f"{drive.GetStiffnessAttr().Get():9.1f} {drive.GetDampingAttr().Get():9.1f}"
        else:
            text = f"{'-':>9} {'-':>9}"
        print(f"{joint.GetName():<12} {joint.GetTypeName():<22} {axis:<4} {bodies:<36} {text}", flush=True)


if __name__ == "__main__":
    stage = new_scene()
    import_carter(stage, urdf_path, fixed_base=args.fixed_base)
    report_import(stage)
    if args.save:
        save_stage(stage, args.save)
    if args.gui:
        set_view(eye=(2.5, -2.5, 1.8), target=(0.0, 0.0, 0.3))

    body = stage.GetPrimAtPath(BODY)
    sim = Sim(app)
    sim.play()
    print(f"{'time[s]':>8} {'body z[m]':>14}", flush=True)
    print(f"{sim.time:8.1f} {pose_of(body)[2]:14.3f}", flush=True)
    sim.run(args.seconds, every=0.5, report=lambda t: print(f"{t:8.1f} {pose_of(body)[2]:14.3f}", flush=True))
    z = round(pose_of(body)[2], 2) + 0.0          # + 0.0: turns -0.00 into 0.00
    if args.fixed_base:
        print(f"Result: The body is fixed and stays at height {z:.2f} m (Static Base).", flush=True)
    else:
        print(f"Result: It stands on the ground on its wheels. Body height {z:.2f} m = wheel radius.", flush=True)
    if args.gui:
        sim.wait_until_closed()
    sim.stop()
    app.close()
