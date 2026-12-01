"""Lesson 43: start PL-2M to pick up cups from a table. Uses the ROS 2 connection and interpolator of Lesson 41 and the gravity compensation of Lesson 40 as they are.

    source /opt/ros/jazzy/setup.bash                                   # before Isaac Sim
    ~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py                     # table + two cups (0.2 kg)
    ~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --cup-mass 1.0      # a heavy cup
    ~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --finger-friction 0.2   # when the fingers are slippery
    ~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --soft-mimic        # for comparison: finger coupling as imported
    ~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --shared-shape      # for comparison: finger collision shapes as imported
    ~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --gui               # with a window

It subscribes to one more topic.
    /payload (borrows sensor_msgs/JointState)   name = arm (left · right), position = weight of the object in the hand [kg]
    When a weight arrives, the torque it puts on the arm joints is added to the gravity compensation (the "payload setting" of a real robot arm).
"""
import argparse
import math
import os
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
PAYLOAD_GRAPH = "/Graphs/ros2_payload"
TIP_OFFSET = 0.0835                              # from the hand link to the hand tip (tcp), along hand z [m] (value from the URDF)

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--cup-mass", type=float, default=None, help="cup weight [kg] (default 0.2)")
    parser.add_argument("--finger-friction", type=float, default=None, help="finger friction (default 1.2, same as the cup)")
    parser.add_argument("--soft-mimic", action="store_true", help="leave the second finger coupling as imported (a soft spring) (for comparison)")
    parser.add_argument("--shared-shape", action="store_true", help="leave the finger collision shapes as imported (shared) (for comparison)")
    parser.add_argument("--iterations", type=int, nargs=2, metavar=("POSITION", "VELOCITY"), help="solver iteration counts for the robot and cups (the imported robot has 32 · 1)")
    parser.add_argument("--compensate", choices=["both", "left", "none"], default="both", help="arms that get gravity compensation")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--seconds", type=float, help="run only this long, then quit (otherwise until Ctrl+C or the window is closed)")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

import numpy as np
import omni.graph.core as og
import omni.physics.tensors
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade

sys.path.insert(0, HERE)
sys.path.insert(0, REPO)
for folder in ("37_pl2m_import", "39_pl2m_drive", "40_pl2m_gravity", "41_pl2m_ros2"):
    sys.path.insert(0, os.path.join(REPO, folder))
from common.sim import Sim, new_scene, set_pose, set_view
from import_pl2m import DEFAULT_URDF, find_urdf, import_pl2m
from pl2m_drive import ARM_JOINTS, JOINTS, ROBOT
from pl2m_gravity import GRAVITY, LEFT_ARM, RIGHT_ARM, ROOT, GravityCompensation, prepare_pl2m
from pl2m_ros2 import JointCommandInterpolator, add_ros2, enable_ros2
from scene import CUP_DIAMETER, CUP_FRICTION, CUP_HEIGHT, CUP_MASS, CUPS, TABLE_LEG, TABLE_TOP

FINGERS = [f"openarm_{side}_{finger}_finger" for side in ("left", "right") for finger in ("left", "right")]


def add_box(stage, path, center, size, color):
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    set_pose(box.GetPrim(), translate=center, scale=size)
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())


def friction_material(stage, name, value):
    """Friction material. Uses the smaller friction of the two touching objects (Combine Mode = min)."""
    material = UsdShade.Material.Define(stage, f"/World/PhysicsMaterials/{name}")
    friction = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    friction.CreateStaticFrictionAttr(value)
    friction.CreateDynamicFrictionAttr(value)
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr("min")
    return material


def set_finger_friction(stage, value, own_shape=True):
    """Bind a friction material to the finger collision shapes. own_shape: undo the shared shape (instance) so each finger has its own.

    As imported, the four fingers share one collision shape. In that state one finger of the right hand did not collide with the cup.
    """
    material = friction_material(stage, "finger", value)
    for link in FINGERS:
        collisions = stage.GetPrimAtPath(f"{ROBOT}/{link}/collisions")
        if own_shape:
            collisions.SetInstanceable(False)
        UsdShade.MaterialBindingAPI.Apply(collisions).Bind(material, UsdShade.Tokens.strongerThanDescendants, "physics")


def stiffen_mimic(stage):
    """Couple the second finger rigidly to the first finger.

    As imported, the coupling is a spring (natural frequency 25, damping ratio 0.005), so gripping a cup pushes the second finger open.
    With the natural frequency at 0 it is a rigid constraint, not a spring.
    """
    for side in ("left", "right"):
        joint = stage.GetPrimAtPath(f"{JOINTS}/openarm_{side}_finger_joint2")
        for name in ("naturalFrequency", "dampingRatio"):
            joint.GetAttribute(f"physxMimicJoint:rotY:{name}").Set(0.0)


def add_table_and_cups(stage, cup_mass=CUP_MASS):
    """A small table (fixed) and two cups on it (moving bodies). A friction material is bound to the cups."""
    add_box(stage, "/World/Table/Top", TABLE_TOP["center"], TABLE_TOP["size"], (0.92, 0.92, 0.90))
    add_box(stage, "/World/Table/Leg", TABLE_LEG["center"], TABLE_LEG["size"], (0.45, 0.45, 0.47))
    material = friction_material(stage, "cup", CUP_FRICTION)
    for name, center, color in CUPS.values():
        cup = UsdGeom.Cylinder.Define(stage, f"/World/Cups/{name}")
        cup.CreateRadiusAttr(CUP_DIAMETER / 2)
        cup.CreateHeightAttr(CUP_HEIGHT)
        cup.CreateAxisAttr("Z")
        cup.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        set_pose(cup.GetPrim(), translate=center)
        UsdPhysics.CollisionAPI.Apply(cup.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(cup.GetPrim())
        UsdPhysics.MassAPI.Apply(cup.GetPrim()).CreateMassAttr(cup_mass)
        PhysxSchema.PhysxContactReportAPI.Apply(cup.GetPrim()).CreateThresholdAttr(0.0)     # to measure the force from the fingers
        UsdShade.MaterialBindingAPI.Apply(cup.GetPrim()).Bind(material, UsdShade.Tokens.strongerThanDescendants, "physics")


def add_payload_subscriber():
    """Graph that subscribes to /payload. Borrows JointState: name = arm, position = weight [kg]."""
    keys = og.Controller.Keys
    og.Controller.edit({"graph_path": PAYLOAD_GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("Subscribe", "isaacsim.ros2.bridge.ROS2SubscribeJointState")],
        keys.SET_VALUES: [("Subscribe.inputs:topicName", "payload"), ("Subscribe.inputs:queueSize", 1)],
        keys.CONNECT: [("OnPlaybackTick.outputs:tick", "Subscribe.inputs:execIn"),
                       ("Context.outputs:context", "Subscribe.inputs:context")]})


class PayloadCompensation(GravityCompensation):
    """Gravity compensation of Lesson 40 + the weight of the object in the hand. The object is a point mass at the hand tip; the formula of Lesson 40 is used as is.

        τ_j = m · g · ( a_j · ( (c - p_j) × ẑ ) )      m mass of the object, c hand tip position, a_j · p_j joint axis and a point on the axis
    """

    def __init__(self, stage, joints=ARM_JOINTS):
        super().__init__(joints=joints)
        self.stage, self.payload = stage, {"left": 0.0, "right": 0.0}
        self._names = og.Controller.attribute("outputs:jointNames", PAYLOAD_GRAPH + "/Subscribe")
        self._masses = og.Controller.attribute("outputs:positionCommand", PAYLOAD_GRAPH + "/Subscribe")
        self.chain = {}
        for side, arm in (("left", LEFT_ARM), ("right", RIGHT_ARM)):          # per joint: child link, the axis and a point on it in that link
            self.chain[side] = []
            for name in arm:
                if name not in joints:
                    continue
                joint = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(f"{JOINTS}/{name}"))
                axis = Gf.Rotation(Gf.Quatd(joint.GetLocalRot1Attr().Get())).TransformDir(Gf.Vec3d(*[float(joint.GetAxisAttr().Get() == a) for a in "XYZ"]))
                self.chain[side].append((self.names.index(name), joint.GetBody1Rel().GetTargets()[0].name, Gf.Vec3d(*joint.GetLocalPos1Attr().Get()), axis))

    def world(self, link):
        return UsdGeom.Xformable(self.stage.GetPrimAtPath(f"{ROBOT}/{link}")).ComputeLocalToWorldTransform(0)

    def add_extra(self, efforts):
        names, masses = self._names.get(), self._masses.get()
        if masses is not None and len(masses):                                  # newly received weight
            for name, mass in zip(names, masses):
                if str(name) in self.payload and self.payload[str(name)] != float(mass):
                    self.payload[str(name)] = float(mass)
                    print(f"Payload set: {'left arm' if str(name) == 'left' else 'right arm'} {float(mass):.2f} kg", flush=True)
        up = Gf.Vec3d(0, 0, 1)
        for side, mass in self.payload.items():
            if mass <= 0.0:
                continue
            tip = self.world(f"openarm_{side}_hand").Transform(Gf.Vec3d(0, 0, TIP_OFFSET))
            for dof, link, point, axis in self.chain[side]:
                frame = self.world(link)
                arm = Gf.Dot(frame.TransformDir(axis).GetNormalized(), Gf.Cross(tip - frame.Transform(point), up))
                efforts[0, dof] += mass * GRAVITY * arm


class GripScale:
    """Reads the force the cup receives from the two fingers. Create it after Play."""

    def __init__(self):
        self.physics = omni.physics.tensors.create_simulation_view("numpy")
        self.views = {}
        for side, (name, _, _) in CUPS.items():
            fingers = [f"{ROBOT}/openarm_{side}_{finger}_finger" for finger in ("right", "left")]
            self.views[name] = self.physics.create_rigid_contact_view(f"/World/Cups/{name}", filter_patterns=fingers, max_contact_data_count=64)

    def read(self, name, dt=1.0 / 60.0):
        """(per finger: force pressing the cup [N], per finger: friction force holding the cup up [N])."""
        forces = self.views[name].get_contact_force_matrix(dt)[0]              # 2 fingers × (x, y, z): force normal to the surface
        friction, _, counts, starts = self.views[name].get_friction_data(dt)   # friction comes separately: (x, y, z) per contact point
        lift = [float(friction[int(starts[0][k]):int(starts[0][k]) + int(counts[0][k]), 2].sum()) for k in range(len(forces))]
        return [abs(float(force[1])) for force in forces], lift


def cup_states(stage):
    """Per cup: (center height [m], tilt angle [°], sideways distance from the starting place [m])."""
    states = {}
    for side, (name, center, _) in CUPS.items():
        matrix = UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/Cups/{name}")).ComputeLocalToWorldTransform(0)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, matrix.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()[2]))))
        now = matrix.ExtractTranslation()
        states[name] = (now[2], tilt, math.hypot(now[0] - center[0], now[1] - center[1]))
    return states


def hand_heights(stage):
    """Heights of the two hand tips [m]."""
    return {side: UsdGeom.Xformable(stage.GetPrimAtPath(f"{ROBOT}/openarm_{side}_hand")).ComputeLocalToWorldTransform(0)
            .Transform(Gf.Vec3d(0, 0, TIP_OFFSET))[2] for side in ("left", "right")}


if __name__ == "__main__":
    enable_ros2(app)
    stage = new_scene()
    robot = import_pl2m(stage, find_urdf(DEFAULT_URDF))
    set_pose(robot, translate=(0.0, 0.0, 0.002))
    prepare_pl2m(stage)
    set_finger_friction(stage, args.finger_friction if args.finger_friction is not None else CUP_FRICTION, own_shape=not args.shared_shape)
    if not args.soft_mimic:
        stiffen_mimic(stage)
    add_ros2()
    add_payload_subscriber()
    add_table_and_cups(stage, args.cup_mass if args.cup_mass is not None else CUP_MASS)
    if args.iterations:                                   # applied to both the robot (articulation) and the cups
        robot_solver = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(ROOT))
        robot_solver.CreateSolverPositionIterationCountAttr(args.iterations[0])
        robot_solver.CreateSolverVelocityIterationCountAttr(args.iterations[1])
        for name, _, _ in CUPS.values():
            cup_solver = PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(f"/World/Cups/{name}"))
            cup_solver.CreateSolverPositionIterationCountAttr(args.iterations[0])
            cup_solver.CreateSolverVelocityIterationCountAttr(args.iterations[1])
    if args.gui:
        set_view(eye=(1.75, 1.55, 1.35), target=(0.35, 0.05, 0.75))
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    compensation = PayloadCompensation(stage, joints={"both": ARM_JOINTS, "left": LEFT_ARM, "none": []}[args.compensate])
    interpolator = JointCommandInterpolator(sim)
    grip = GripScale()
    print(f"Ready: gravity compensation = {args.compensate}, cup {args.cup_mass if args.cup_mass is not None else CUP_MASS:g} kg. Press Ctrl+C to quit", flush=True)
    stop, clock, told = [], sim.time, {name: (state[0], state[2]) for name, state in cup_states(stage).items()}
    fallen, pressed = set(), {}
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    while app.is_running() and not stop and (not args.seconds or sim.time - clock < args.seconds):
        app.update()
        for name, (height, tilt, moved) in cup_states(stage).items():         # report when a cup moves more than 2 cm up/down or 5 cm sideways
            if name in fallen:
                continue
            if height < 0.70:                                                 # below the table: it fell. No more reports
                fallen.add(name)
                print(f"{sim.time - clock:6.1f} s  {name}: fell", flush=True)
            elif abs(height - told[name][0]) > 0.02 or abs(moved - told[name][1]) > 0.05:
                told[name] = (height, moved)
                press, lift = grip.read(name)
                pressed[name] = (press, lift)
                print(f"{sim.time - clock:6.1f} s  {name}: height {height:.3f} m, tilt {tilt:.0f}°, sideways {moved * 100:.1f} cm"
                      f"   finger press force {press[0]:.1f} · {press[1]:.1f} N, friction holding force {lift[0]:.1f} · {lift[1]:.1f} N", flush=True)
    print("At exit: " + ",  ".join(f"{name} height {height:.3f} m · tilt {tilt:.0f}° · sideways {moved * 100:.1f} cm"
                                 for name, (height, tilt, moved) in cup_states(stage).items()), flush=True)
    print("         hand tip height " + ",  ".join(f"{'left hand' if side == 'left' else 'right hand'} {height:.4f} m" for side, height in hand_heights(stage).items()), flush=True)
    interpolator.stop()
    compensation.stop()
    sim.stop()
    app.close()
