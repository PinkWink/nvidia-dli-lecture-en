"""Lesson 46: The simulator side of the mission that picks up and carries a cup in the booth. Combines the scenes of Lessons 43 · 44 · 45 into one.

    source /opt/ros/jazzy/setup.bash                                              # before Isaac Sim
    ~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py                          # begin at the start position
    ~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --gui                    # view in a window
    ~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --start drinks           # start in front of the drink station (the Nav2 goal)
    ~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --start drinks --docked  # start at the docked position at the drink station (to watch the arm motion only)
    ~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --contacts               # reports when the arm touches a booth object or a person model
    ~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --grip-points            # reports where on the cup the fingers press
    ~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --mesh-fingers           # for comparison: no pads on the fingers
    ~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --log run.json           # records ground truth · odometry · cup position and tilt · hand tilt

Combined
    Lesson 38   booth (person models are colliders)
    Lesson 44   lidar · wheel odometry
    Lesson 45   6 markers · front camera
    Lesson 43   stiff finger coupling · each finger its own collision shape · compensation for the weight in the hand (/payload)
Added
    Flat pads are added on the inside of the fingers (add_finger_pads). With only the imported collision shapes, the lifted cup tilted in the hand.
"""
import argparse
import math
import os
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))

if __name__ == "__main__":
    for folder in ("44_pl2m_nav", "45_pl2m_dock"):
        sys.path.insert(0, os.path.join(REPO, folder))
    from booth import STATIONS
    parser = argparse.ArgumentParser()
    parser.add_argument("--start", choices=list(STATIONS), default="home", help="start position")
    parser.add_argument("--docked", action="store_true", help="start at the position where docking at the --start station is complete")
    parser.add_argument("--offset", type=float, nargs=2, metavar=("SIDE", "YAW"), default=(0.0, 0.0), help="shift the start position SIDE [m] to the left and turn it YAW [°] to the left")
    parser.add_argument("--no-payload", action="store_true", help="do not compensate for the weight in the hand (for comparison)")
    parser.add_argument("--contacts", action="store_true", help="reports every 0.5 s when the arm touches a booth object or a person model (for finding causes)")
    parser.add_argument("--grip-points", action="store_true", help="reports every 0.5 s the points where the fingers press the cup (relative to the cup center) and the forces")
    parser.add_argument("--mesh-fingers", action="store_true", help="for comparison: no pads on the fingers")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--seconds", type=float, help="run only this long, then exit")
    parser.add_argument("--log", metavar="JSON", help="records ground truth · odometry · cup positions every 0.1 s and saves them to this file")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade

sys.path.insert(0, HERE)
sys.path.insert(0, REPO)
for folder in ("38_pl2m_booth", "39_pl2m_drive", "40_pl2m_gravity", "41_pl2m_ros2", "43_pl2m_pick", "44_pl2m_nav", "45_pl2m_dock"):
    sys.path.insert(0, os.path.join(REPO, folder))
import make_booth
import pl2m_pick as grasp                     # Lesson 43: what gripping needs
from booth import STATIONS
from common.sim import Sim, new_scene, set_pose, set_view
from markers import docked_pose
from pl2m_dock import VIEWS, build_dock_scene, start_pose
from pl2m_drive import ARM_JOINTS
from pl2m_nav import BasePose
from pl2m_ros2 import JointCommandInterpolator, enable_ros2
from scene import CUP_FRICTION

CUP_NAMES = [name for name, _, _ in make_booth.CUPS]
# Flat pad added on the inside of a finger (finger link frame, left finger. For the right finger the sign of y is opposite)
# x = finger width (along the cup's height when gripping), y = gripping direction, z = finger length
# Placed 0.3 mm in front of the inner face (y = -0.0078) of the imported collision shape. Width and length are 3 mm smaller than that shape
FINGER_PAD = {"center": (0.0, -0.0061, 0.051), "size": (0.055, 0.004, 0.078)}


def add_finger_pads(stage):
    """Adds a flat pad (a thin box) on the inside of each finger. It touches the side of the cup along a long vertical line.

    The imported collision shape (mesh) touched the cup at one point. When the two fingers' points were at the same height, the cup turned about the line joining them (Lesson 46, section 9).
    The imported shapes are left as they are. The pad sticks out only 0.3 mm further, so the pad touches the cup first and collisions with other objects are as before.
    """
    material = UsdShade.Material(stage.GetPrimAtPath("/World/PhysicsMaterials/finger"))
    for link in grasp.FINGERS:
        pad = UsdGeom.Cube.Define(stage, f"{grasp.ROBOT}/{link}/pad")
        pad.CreateSizeAttr(1.0)
        x, y, z = FINGER_PAD["center"]
        set_pose(pad.GetPrim(), translate=(x, y if link.endswith("left_finger") else -y, z), scale=FINGER_PAD["size"])
        UsdPhysics.CollisionAPI.Apply(pad.GetPrim())
        UsdGeom.Imageable(pad.GetPrim()).MakeInvisible()                                  # used for collision only, not drawn
        UsdShade.MaterialBindingAPI.Apply(pad.GetPrim()).Bind(material, UsdShade.Tokens.strongerThanDescendants, "physics")


class GripPoints:
    """Reads the points where the fingers press the cup. Create it after Play."""

    def __init__(self, stage):
        import omni.physics.tensors
        self.stage = stage
        self.physics = omni.physics.tensors.create_simulation_view("numpy")
        self.views = {name: self.physics.create_rigid_contact_view(f"/World/Cups/{name}", filter_patterns=[f"{grasp.ROBOT}/{link}" for link in grasp.FINGERS],
                                                                   max_contact_data_count=64) for name in CUP_NAMES}

    def read(self, name, dt=1.0 / 60.0):
        """[(finger name, up along the cup axis from the cup center [mm], toward the hand's approach direction [mm], pressing force [N])]. Only points above 0.5 N."""
        forces, points, _, _, counts, starts = self.views[name].get_contact_data(dt)
        cup = UsdGeom.Xformable(self.stage.GetPrimAtPath(f"/World/Cups/{name}")).ComputeLocalToWorldTransform(0)
        center, axis = cup.ExtractTranslation(), cup.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
        found = []
        for k, link in enumerate(grasp.FINGERS):
            hand = UsdGeom.Xformable(self.stage.GetPrimAtPath(f"{grasp.ROBOT}/openarm_{link.split('_')[1]}_hand")).ComputeLocalToWorldTransform(0)
            ahead = hand.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()                 # direction the hand approaches in
            for i in range(int(starts[0][k]), int(starts[0][k]) + int(counts[0][k])):
                force = abs(float(forces[i][0]))
                if force > 0.5:
                    offset = Gf.Vec3d(*[float(v) for v in points[i]]) - center
                    found.append((link.replace("openarm_", "").replace("_finger", ""), offset * axis * 1000.0, offset * ahead * 1000.0, force))
        return found


def prepare_grasp(stage, mesh_fingers=False):
    """The four gripping settings found in Lesson 43 + the pads inside the fingers."""
    grasp.set_finger_friction(stage, CUP_FRICTION)          # each finger its own collision shape + friction 1.2
    grasp.stiffen_mimic(stage)                              # couple the second finger stiffly
    grasp.add_payload_subscriber()                          # /payload: weight in the hand
    if not mesh_fingers:
        add_finger_pads(stage)                              # pad with a flat inner face
    material = grasp.friction_material(stage, "cup", CUP_FRICTION)
    for name in CUP_NAMES:
        cup = stage.GetPrimAtPath(f"/World/Cups/{name}")
        UsdShade.MaterialBindingAPI.Apply(cup).Bind(material, UsdShade.Tokens.strongerThanDescendants, "physics")
        PhysxSchema.PhysxContactReportAPI.Apply(cup).CreateThresholdAttr(0.0)             # so that --grip-points can read the contact points


def watch_contacts(stage):
    """Turns on contact reports for the arm links. The returned dict accumulates {(arm link, touched object): impulse so far [N·s]}.

    Contacts with other robot links or with the cups are left out; only contacts with things in the booth (furniture · person models) are recorded.
    """
    import omni.physx
    from pxr import PhysicsSchemaTools, PhysxSchema, Usd, UsdPhysics
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/pl2m")):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI) and "openarm" in prim.GetName():
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
    touched = {}

    def on_contact(headers, data):
        for header in headers:
            bodies = [str(PhysicsSchemaTools.intToSdfPath(actor)) for actor in (header.actor0, header.actor1)]
            arm = [body for body in bodies if body.startswith("/World/pl2m/")]
            other = [body for body in bodies if body.startswith(make_booth.BOOTH)]
            if arm and other:
                impulse = sum(math.sqrt(sum(v * v for v in data[i].impulse)) for i in range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data))
                key = (arm[0].rsplit("/", 1)[-1], other[0].replace(make_booth.BOOTH + "/", ""))
                touched[key] = touched.get(key, 0.0) + impulse

    touched["_subscription"] = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contact)     # must be held on to, or it stops being called
    return touched


def cup_states(stage):
    """For each cup: (x, y, z, tilt angle [°])."""
    states = {}
    for name in CUP_NAMES:
        matrix = UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/Cups/{name}")).ComputeLocalToWorldTransform(0)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, matrix.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()[2]))))
        x, y, z = matrix.ExtractTranslation()
        states[name] = (x, y, z, tilt)
    return states


def hand_tilts(stage):
    """Tilt angles [°] of the two hands from the gripping orientation (facing forward, gripping from the side): (left hand, right hand). 0 when the hand's x axis points down."""
    tilts = []
    for side in ("left", "right"):
        matrix = UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/pl2m/openarm_{side}_hand")).ComputeLocalToWorldTransform(0)
        tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, -matrix.TransformDir(Gf.Vec3d(1, 0, 0)).GetNormalized()[2])))))
    return tilts


if __name__ == "__main__":
    enable_ros2(app)
    stage = new_scene()
    if args.docked:
        x, y, yaw = docked_pose(args.start)
        start = (x - args.offset[0] * math.sin(yaw), y + args.offset[0] * math.cos(yaw), yaw + math.radians(args.offset[1]))
    else:
        start = start_pose(args.start, *args.offset)
    build_dock_scene(app, stage, start)
    prepare_grasp(stage, mesh_fingers=args.mesh_fingers)
    if args.gui:
        set_view(*VIEWS["booth"])                                     # a view that shows the drink station and consultation table 1 together
    touched = watch_contacts(stage) if args.contacts else None
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    compensation = grasp.PayloadCompensation(stage, joints=ARM_JOINTS)
    if args.no_payload:
        compensation.add_extra = lambda efforts: None
    interpolator = JointCommandInterpolator(sim)
    pose = BasePose(sim, start)
    print(f"Ready: start position {args.start}{' (docked position)' if args.docked else ''} ({start[0]:.3f}, {start[1]:.3f}, {math.degrees(start[2]):.1f}°), "
          f"cup {make_booth.CUP_MASS:g} kg. Press Ctrl+C to quit", flush=True)
    stop, clock, told, cups, tilts, hands, logged, reported = [], sim.time, cup_states(stage), [], [], [], -1.0, -1.0
    grip, gripped = GripPoints(stage) if args.grip_points else None, -1.0
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    while app.is_running() and not stop and (not args.seconds or sim.time - clock < args.seconds):
        app.update()
        states = cup_states(stage)
        if sim.time - logged >= 0.1:
            logged = sim.time
            cups.append([round(sim.time, 2)] + [round(v, 4) for name in CUP_NAMES for v in states[name][:3]])
            tilts.append([round(sim.time, 2)] + [round(states[name][3], 2) for name in CUP_NAMES])
            hands.append([round(sim.time, 2)] + [round(value, 2) for value in hand_tilts(stage)])
        if grip and sim.time - gripped >= 0.5:
            gripped = sim.time
            for name in CUP_NAMES:
                found = grip.read(name)
                if found:
                    print(f"{sim.time:8.1f}s  {name} tilt {states[name][3]:4.1f}°  pressing points: "
                          + ",  ".join(f"{finger} up {up:+.0f} mm · ahead {ahead:+.1f} mm · {force:.0f} N" for finger, up, ahead, force in found), flush=True)
        if touched is not None and sim.time - reported >= 0.5:
            reported = sim.time
            hits = {key: value for key, value in touched.items() if key != "_subscription" and value > 0.5}      # leave out mere grazes (below 0.5 N·s)
            if hits:
                print(f"{sim.time:8.1f}s  arm contact: " + ",  ".join(f"{arm} ↔ {other} ({value:.1f} N·s)" for (arm, other), value in sorted(hits.items(), key=lambda item: -item[1])[:3])
                      + f"   robot heading {math.degrees(pose.truth()[2]):.1f}°", flush=True)
            for key in [key for key in touched if key != "_subscription"]:
                del touched[key]
        for name, (x, y, z, tilt) in states.items():                   # report whenever a cup moves more than 2 cm up or down, or 10 cm sideways
            before = told[name]
            if abs(z - before[2]) > 0.02 or math.hypot(x - before[0], y - before[1]) > 0.10:
                told[name] = (x, y, z, tilt)
                print(f"{sim.time:8.1f}s  {name}: ({x:.3f}, {y:.3f}), height {z:.3f} m, tilt {tilt:.0f}°", flush=True)
    truth = pose.truth()
    print(f"Robot ground truth at the end ({truth[0]:.3f}, {truth[1]:.3f}, {math.degrees(truth[2]):.1f}°)", flush=True)
    print("Cups at the end: " + ",  ".join(f"{name} ({x:.3f}, {y:.3f}) height {z:.3f} m · tilt {tilt:.0f}°" for name, (x, y, z, tilt) in cup_states(stage).items()), flush=True)
    if args.log:
        import json
        with open(args.log, "w") as file:
            json.dump({"columns": ["time", "true_x", "true_y", "true_yaw", "odom_x", "odom_y", "odom_yaw"], "start": list(start), "rows": pose.log,
                       "cup_names": CUP_NAMES, "cups": cups, "tilts": tilts, "hands": hands}, file)
        print("Saved:", args.log, flush=True)
    pose.stop()
    interpolator.stop()
    compensation.stop()
    sim.stop()
    app.close()
