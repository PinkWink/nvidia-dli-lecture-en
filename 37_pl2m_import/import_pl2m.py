"""Lesson 37: Import PL-2M, PinkLAB's mobile dual-arm robot, from URDF and stand it on the ground.

    ~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --read-only         # only read the URDF and exit (Isaac Sim is not started)
    ~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py                     # import → stand for 5 seconds
    ~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --gui               # watch in a window
    ~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --elbow 90          # bend the left elbow to 90°
    ~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --save work/pl2m/pl2m_scene.usd

The PL-2M URDF is built from the description packages of the repository https://github.com/PinkWink/pinklab_robotworld2026.
How to build it: Section 2 of 37_pl2m_import/README.md (or bash 37_pl2m_import/prepare_pl2m.sh).

GUI actions and code
    File > Import > pl2m.urdf · Moveable Base · wheel Target = Velocity   → URDFParseFile · URDFImportRobot commands (same as Lessons 8 · 11)
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_URDF = os.path.join(HERE, "..", "work", "pl2m", "pl2m.urdf")
ROBOT = "/World/pl2m"
BODY = ROBOT + "/base_link"
JOINTS = ROBOT + "/joints"
WHEEL_JOINTS = ["left_wheel_joint", "right_wheel_joint"]
ELBOW = "openarm_left_joint4"   # left elbow
START_HEIGHT = 0.05             # height to lift the imported robot so it is not sunk into the ground [m]


def find_urdf(path):
    path = os.path.abspath(os.path.expanduser(path))
    if not os.path.exists(path):
        print(f"URDF file not found: {path}")
        print("Build the PL-2M URDF first (needs ROS 2 Jazzy):")
        print("  bash ~/nvidia-dli-lecture/37_pl2m_import/prepare_pl2m.sh")
        sys.exit(1)
    return path


def part_of(name):
    """Decide which part a link or joint belongs to from its name."""
    if "finger" in name or "hand" in name:
        return "hands"
    if name.startswith("openarm"):
        return "arms"
    if "camera" in name:
        return "camera"
    return "base"


def read_urdf(path):
    """Read <link> and <joint>, then print the counts per part and a table of the moving joints."""
    robot = ET.parse(path).getroot()
    links = robot.findall("link")
    joints = robot.findall("joint")
    moving = [j for j in joints if j.get("type") != "fixed"]
    mass = sum(float(link.find("inertial/mass").get("value")) for link in links if link.find("inertial/mass") is not None)
    print(f"URDF: {path}", flush=True)
    print(f"Robot name: {robot.get('name')}, {len(links)} links, {len(joints)} joints ({len(moving)} moving joints), "
          f"total mass {mass:.1f} kg", flush=True)

    print(f"{'Part':<5} {'Links':>5} {'Mass[kg]':>8} {'Moving':>8}", flush=True)
    for part in ("base", "arms", "hands", "camera"):
        mine = [link for link in links if part_of(link.get("name")) == part]
        kg = sum(float(link.find("inertial/mass").get("value")) for link in mine if link.find("inertial/mass") is not None)
        count = sum(1 for joint in moving if part_of(joint.get("name")) == part)
        print(f"{part:<6} {len(mine):>4} {kg:>8.1f} {count:>8}", flush=True)

    print(f"{'Moving joint':<28} {'Type':<11} {'Axis':<8} {'Range':<16} {'Effort':>7}  Note", flush=True)
    for joint in moving:
        axis, limit, mimic = joint.find("axis"), joint.find("limit"), joint.find("mimic")
        if limit is None:
            span = "no limit"
        elif joint.get("type") == "prismatic":
            span = f"{float(limit.get('lower')) * 1000:.0f} ~ {float(limit.get('upper')) * 1000:.0f} mm"
        else:
            span = f"{math.degrees(float(limit.get('lower'))):.0f} ~ {math.degrees(float(limit.get('upper'))):.0f}°"
        note = f"follows {mimic.get('joint')}" if mimic is not None else ""
        print(f"{joint.get('name'):<28} {joint.get('type'):<11} {axis.get('xyz'):<8} {span:<16} "
              f"{(limit.get('effort') if limit is not None else '-'):>7}  {note}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", default=DEFAULT_URDF, help="URDF file to import")
    parser.add_argument("--read-only", action="store_true", help="only read the URDF and exit (Isaac Sim is not started)")
    parser.add_argument("--elbow", type=float, metavar="DEG", help="target angle of the left elbow (openarm_left_joint4) [°]")
    parser.add_argument("--seconds", type=float, default=5.0, help="time to simulate [s]")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open until you close it)")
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
from pxr import Usd, UsdPhysics

sys.path.insert(0, os.path.join(HERE, ".."))
from common.sim import Sim, new_scene, pose_of, save_stage, set_pose, set_view


def import_pl2m(stage, urdf_path, height=START_HEIGHT, path=ROBOT):
    """Do what the URDF Importer window does, as commands (same order as Pinky Pro in Lesson 11). The physics solver stays at the default (TGS)."""
    enable_extension("isaacsim.asset.importer.urdf")
    from isaacsim.asset.importer.urdf import _urdf

    _, config = omni.kit.commands.execute("URDFCreateImportConfig")
    config.fix_base = False                       # Links: Moveable Base
    config.merge_fixed_joints = True              # window default: massless empty links stay as Xforms under the parent link
    config.make_default_prim = False
    config.create_physics_scene = False

    _, robot = omni.kit.commands.execute("URDFParseFile", urdf_path=urdf_path, import_config=config)
    interface = _urdf.acquire_urdf_interface()
    for name in robot.joints:
        joint = robot.joints[name]
        if joint.type == _urdf.UrdfJointType.JOINT_FIXED:
            continue
        drive = joint.drive
        drive.set_drive_type(_urdf.UrdfJointDriveType.JOINT_DRIVE_FORCE)             # Drive Type: Force (window default)
        # Natural Frequency mode of the window: Stiffness = inertia the joint turns × natural frequency², Damping = 2 × inertia × natural frequency × damping ratio
        drive.strength = interface.compute_natural_stiffness(robot, name, drive.natural_frequency)
        if name in WHEEL_JOINTS:
            drive.set_target_type(_urdf.UrdfJointTargetType.JOINT_DRIVE_VELOCITY)    # wheels: Target = Velocity
        else:
            drive.damping = 2 * joint.inertia * drive.natural_frequency * drive.damping_ratio

    here = os.getcwd()
    os.chdir(os.path.dirname(urdf_path))          # the Importer unpacks texture files into "current folder/materials" → make that land in work/pl2m
    try:
        _, imported = omni.kit.commands.execute("URDFImportRobot", urdf_path=urdf_path, urdf_robot=robot, import_config=config)
    finally:
        os.chdir(here)
    if imported != path:
        omni.kit.commands.execute("MovePrim", path_from=imported, path_to=path)
    prim = stage.GetPrimAtPath(path)
    set_pose(prim, translate=(0.0, 0.0, height))
    return prim


def drive_of(joint):
    """Drive settings of a joint prim. Revolute joints use angular, prismatic joints use linear."""
    return UsdPhysics.DriveAPI(joint, "linear" if joint.IsA(UsdPhysics.PrismaticJoint) else "angular")


def report_import(stage):
    """Import result: number of rigid bodies, mass, number of joints, and the drive values of the moving joints."""
    robot = stage.GetPrimAtPath(ROBOT)
    prims = list(Usd.PrimRange(robot))
    bodies = [p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    mass = sum(UsdPhysics.MassAPI(b).GetMassAttr().Get() or 0.0 for b in bodies)
    frames = [c.GetName() for b in bodies for c in b.GetChildren()
              if c.GetTypeName() == "Xform" and c.GetName() not in ("visuals", "collisions")]
    roots = [p.GetName() for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    joints = [p for p in prims if p.IsA(UsdPhysics.Joint)]
    moving = [j for j in joints if not j.IsA(UsdPhysics.FixedJoint)]
    print(f"Imported robot: {ROBOT}", flush=True)
    print(f"{len(bodies)} rigid-body links (total mass {mass:.1f} kg), {len(frames)} empty links that did not become rigid bodies", flush=True)
    print(f"{len(joints)} joints = {len(moving)} moving joints + {len(joints) - len(moving)} fixed joints, "
          f"Articulation Root = {', '.join(roots)}", flush=True)
    print(f"{'Moving joint':<28} {'Axis':<4}{'Stiffness':>10} {'Damping':>9} {'Max Force':>10}  Note", flush=True)
    for joint in moving:
        axis = joint.GetAttribute("physics:axis").Get()
        mimic = [name for name in joint.GetAppliedSchemas() if "Mimic" in name]
        if mimic:                                  # a joint that follows another joint: it has no Drive
            target = joint.GetRelationship(f"physxMimicJoint:rot{axis}:referenceJoint").GetTargets()
            print(f"{joint.GetName():<28} {axis:<3} {'-':>10} {'-':>9} {'-':>10}  "
                  f"follows {target[0].name if target else '?'} ({mimic[0]})", flush=True)
            continue
        drive = drive_of(joint)
        force = drive.GetMaxForceAttr().Get()
        print(f"{joint.GetName():<28} {axis:<3} {drive.GetStiffnessAttr().Get():10.2f} {drive.GetDampingAttr().Get():9.3f} "
              f"{(f'{force:.1f}' if force < 1e30 else 'no limit'):>10}", flush=True)


def joint_prim(stage, name):
    return stage.GetPrimAtPath(f"{JOINTS}/{name}")


def joint_angle(stage, name):
    """Current angle of the joint [°] (read during Play)."""
    return joint_prim(stage, name).GetAttribute("state:angular:physics:position").Get()


if __name__ == "__main__":
    stage = new_scene()
    import_pl2m(stage, urdf_path)
    report_import(stage)
    if args.save:
        save_stage(stage, args.save)
    if args.gui:
        set_view(eye=(1.9, -1.9, 1.3), target=(0.0, 0.0, 0.55))

    body = stage.GetPrimAtPath(BODY)
    sim = Sim(app)
    sim.play()
    sim.run(1.0)                              # until it settles on the ground
    if args.elbow is not None:
        drive_of(joint_prim(stage, ELBOW)).GetTargetPositionAttr().Set(args.elbow)
    start = sim.time
    x0, y0, z0, yaw0 = pose_of(body)
    print(f"{'Time[s]':>8} {'x[m]':>8} {'y[m]':>8} {'z[m]':>8} {'Yaw[°]':>8} {'L. elbow[°]':>12}", flush=True)

    def report(time):
        x, y, z, yaw = pose_of(body)
        print(f"{time - start:8.1f} {round(x, 3) + 0.0:8.3f} {round(y, 3) + 0.0:8.3f} {round(z, 3) + 0.0:8.3f} "
              f"{round(yaw, 1) + 0.0:8.1f} {round(joint_angle(stage, ELBOW), 1) + 0.0:12.1f}", flush=True)

    report(start)
    sim.run(args.seconds, every=1.0, report=report)
    x, y, z, yaw = pose_of(body)
    print(f"Result: over {args.seconds:g} s, moved {math.hypot(x - x0, y - y0) * 1000:.1f} mm, rotated {yaw - yaw0:+.2f}°, "
          f"left elbow {round(joint_angle(stage, ELBOW), 1) + 0.0:.1f}°.", flush=True)
    if args.gui:
        sim.wait_until_closed()
    sim.stop()
    app.close()
