"""Lesson 10: Load the ready-made robot Nova Carter and look at the sensors · joints it contains.

    ~/isaacsim/python.sh 10_carter_sensors/nova_carter.py          # print the list of sensors · joints
    ~/isaacsim/python.sh 10_carter_sensors/nova_carter.py --gui    # watch in a window

Adds the same asset as Create > Robots > Nova Carter with Sensors in the GUI to the scene as a reference.
The first run can take a few minutes because the asset is downloaded from the internet.
"""
import argparse
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--gui", action="store_true", help="open a window (stays open after the run until you close it)")
    args = parser.parse_args()
    app = SimulationApp({"headless": not args.gui})

from isaacsim.storage.native import get_assets_root_path
from pxr import UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from common.sim import Sim, new_scene, set_view

ROBOT = "/World/Nova_Carter"
ASSET = "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd"      # Create > Robots > Nova Carter with Sensors
BODY = ROBOT + "/chassis_link"
SENSORS = BODY + "/sensors"


def add_nova_carter(stage):
    """Add the asset as a reference. The file is not copied; the scene just notes "load this file here"."""
    root = get_assets_root_path()
    if root is None:
        print("Could not connect to the asset server. Check your internet connection.", flush=True)
        sys.exit(1)
    prim = stage.DefinePrim(ROBOT, "Xform")
    prim.GetReferences().AddReference(root + ASSET)
    return prim, root + ASSET


def kind_of(prim):
    """Sensor prim → a kind name people can read."""
    if prim.IsA(UsdGeom.Camera):
        return "Camera"
    name = prim.GetTypeName()
    if name == "OmniLidar":
        return "Lidar (RTX)"
    if name == "IsaacImuSensor":
        return "IMU"
    return None


def report(stage):
    print(f"{'Sensor group':<16} {'Kind':<12} {'Count':>5}  Prim names", flush=True)
    total = {}
    for group in stage.GetPrimAtPath(SENSORS).GetChildren():
        found = {}
        for prim in walk(group):
            kind = kind_of(prim)
            if kind:
                found.setdefault(kind, []).append(prim.GetName())
        for kind, names in found.items():
            total[kind] = total.get(kind, 0) + len(names)
            print(f"{group.GetName():<16} {kind:<12} {len(names):>5}  {', '.join(names)}", flush=True)
    print("Total: " + ", ".join(f"{kind} × {count}" for kind, count in total.items()), flush=True)
    return total


def report_joints(stage):
    """Revolute joints and drive strength. The joints with a large Damping are the wheels turned by motors."""
    print(f"{'Revolute joint':<22} Drive Damping", flush=True)
    for prim in walk(stage.GetPrimAtPath(ROBOT)):
        if prim.IsA(UsdPhysics.RevoluteJoint):
            has_drive = prim.HasAPI(UsdPhysics.DriveAPI, "angular")
            damping = UsdPhysics.DriveAPI(prim, "angular").GetDampingAttr().Get() if has_drive else 0.0
            print(f"{prim.GetName():<22} {damping:g}", flush=True)


def walk(prim):
    """prim and every prim below it (does not go inside instances)."""
    yield prim
    for child in prim.GetChildren():
        yield from walk(child)


if __name__ == "__main__":
    stage = new_scene()
    prim, url = add_nova_carter(stage)
    print("Asset:", url, flush=True)
    for _ in range(60):                      # until the referenced file is fully loaded
        app.update()
    total = report(stage)
    report_joints(stage)
    if args.gui:
        set_view(eye=(2.0, -2.0, 1.5), target=(0.0, 0.0, 0.3))

    sim = Sim(app)
    sim.play()
    sim.run(2.0)
    print("Result: Nova Carter carries " + " · ".join(f"{kind} × {count}" for kind, count in total.items()) + ".",
          flush=True)
    if args.gui:
        sim.wait_until_closed()
    sim.stop()
    app.close()
