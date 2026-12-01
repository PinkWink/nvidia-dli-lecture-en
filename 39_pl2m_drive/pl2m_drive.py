"""Lesson 39: Make PL-2M move. Set the drive values and contact settings of the wheels, arms and grippers, and measure them one by one.

    ~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test wheels      # wheels: add the settings one by one and measure driving straight and turning
    ~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test arms        # arms: change the pose with three sets of drive values
    ~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test gripper     # gripper: open and close
    ~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test hold        # does the robot hold its place when the arms move (at once / over 1 s, motor gain 10 / 100)
    ~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test slab        # reference: drive straight when the ground is a thin box
    ~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py                    # the fully tuned robot: straight -> turn -> arm pose
    ~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --booth --gui --keyboard     # drive with W A S D inside the booth

Source of the values: the MuJoCo settings in the repository pinklab_robotworld2026 (src/mobile_openarm_mujoco/config/mujoco.yaml · model.py)
    Wheel motor  velocity_gain 10 N·m·s/rad, max_torque 18 N·m       Arms     kp 500 N·m/rad, kv 35 N·m·s/rad, gravity compensation by joint torque
      (only the velocity gain is raised to 100: with 10, turning in place was 5 % slow)
      (gravity compensation is not ported: gravity on the arm links is turned off, which only removes the sag. Unlike the original, the 12 kg of the arms does not load the base)
    Friction     caster 0.002, wheel 1.2                             Gripper  kp 1800 N/m, kv 15 N·s/m, max 30 N
Revolute joint drive values in USD are per degree, so the per-radian values are multiplied by π/180.
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
ROBOT = "/World/pl2m"
BODY = ROBOT + "/base_link"
JOINTS = ROBOT + "/joints"
GRAPH = "/Graphs/pl2m_drive"
WHEEL_JOINTS = ["left_wheel_joint", "right_wheel_joint"]
WHEEL_LINKS = ["left_wheel", "right_wheel"]
CASTER_LINKS = ["front_left_caster", "front_right_caster", "rear_left_caster", "rear_right_caster"]
ARM_JOINTS = [f"openarm_{side}_joint{i}" for side in ("left", "right") for i in range(1, 8)]
FINGER_JOINTS = ["openarm_left_finger_joint1", "openarm_right_finger_joint1"]        # the second finger follows this one
WHEEL_RADIUS, WHEEL_DISTANCE = 0.0825, 0.4288       # wheel radius, distance between the left and right wheels [m] (values from vicpinky_description)
MAX_LINEAR, MAX_ANGULAR = 0.35, 0.7                 # speed limits of the original settings [m/s], [rad/s]
MOTOR_GAIN, MOTOR_TORQUE = 100.0, 18.0              # wheel motor: velocity gain [N·m·s/rad] (original is 10, see --test wheels / hold), max torque [N·m]
WHEEL_ARMATURE, WHEEL_WIDTH = 0.05, 0.01            # rotational inertia added to the wheel joints [kg·m²], width of the wheel collision shape [m]
CASTER_FRICTION, WHEEL_FRICTION = 0.002, 1.2
ARM_KP, ARM_KV = 500.0, 35.0                        # arms: [N·m/rad], [N·m·s/rad]
GRIP_KP, GRIP_KV, GRIP_FORCE = 1800.0, 15.0, 30.0   # gripper: [N/m], [N·s/m], [N]
GRIP_OPEN = 0.044                                   # distance one finger opens [m]
SLAB_TOP = 0.02                                     # box of --test slab: height of the top face [m]. A thicker box grows downward
PER_DEGREE = math.pi / 180.0                        # per-radian value -> per-degree value
POSES = {  # arm poses [rad] (original config/drive_poses.yaml). 7 for the left arm; the right arm keeps joint 4 (elbow), the other signs flip
    "down": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "transport": [0.0, 0.0, 0.0, 1.2, 0.0, 0.0, 0.0],
    "ready": [0.0, 0.0, 0.0, 1.65, 0.0, 0.0, 0.0],
    "carry": [0.93, -2.3726, -0.4355, 2.3729, 0.387, -0.7903, 1.3904],
}
MIRROR = [-1, -1, -1, 1, -1, -1, -1]                # right arm = left arm × these signs (checked against the original carry pose)


def pose_degrees(name):
    """Pose name -> target angles [°] of the 14 arm joints (in ARM_JOINTS order)."""
    left = POSES[name]
    return [math.degrees(v) for v in left] + [math.degrees(v * s) for v, s in zip(left, MIRROR)]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--test", choices=["wheels", "arms", "gripper", "hold", "slab"], help="measure one part, setting by setting")
    parser.add_argument("--booth", action="store_true", help="move inside the booth of Lesson 38")
    parser.add_argument("--keyboard", action="store_true", help="open a window and drive with W A S D")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--out", metavar="JSON", help="save the error over time of --test arms to this file")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not (args.gui or args.keyboard)})

import omni.graph.core as og
import omni.usd
from isaacsim.core.utils.extensions import enable_extension
from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade

sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "37_pl2m_import"))
from common.sim import Sim, new_scene, pose_of, set_pose, set_view
from import_pl2m import DEFAULT_URDF, find_urdf, import_pl2m


def joint(stage, name):
    return stage.GetPrimAtPath(f"{JOINTS}/{name}")


def drive(stage, name):
    """Drive of a joint. The fingers are linear, the rest are angular."""
    return UsdPhysics.DriveAPI(joint(stage, name), "linear" if "finger" in name else "angular")


def joint_position(stage, name):
    """Current position of a joint: revolute joints in [°], fingers in [m] (read during Play)."""
    kind = "linear" if "finger" in name else "angular"
    return joint(stage, name).GetAttribute(f"state:{kind}:physics:position").Get()


def set_friction(stage, links, value):
    """Bind a friction material to the collision shapes of the links (Physics > Physics materials on selected models in Property)."""
    material = UsdShade.Material.Define(stage, f"/World/PhysicsMaterials/friction_{str(value).replace('.', '_')}")
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(value)
    api.CreateDynamicFrictionAttr(value)
    # Which friction wins when two bodies touch: the small value for the slippery casters, the large value for the wheels
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr("min" if value < 0.1 else "max")
    for link in links:
        collisions = stage.GetPrimAtPath(f"{ROBOT}/{link}/collisions")
        UsdShade.MaterialBindingAPI.Apply(collisions).Bind(material, UsdShade.Tokens.strongerThanDescendants, "physics")


def tune_wheels(stage, friction=True, armature=True, thin=True, motor=True, gain=MOTOR_GAIN):
    """The four things that let it drive on its wheels. The tests turn them on one at a time."""
    if friction:
        set_friction(stage, CASTER_LINKS, CASTER_FRICTION)         # 1. the fixed ball-shaped casters slide on the ground
    if armature:
        for name in WHEEL_JOINTS:                                   # 2. add the motor rotor inertia to the 0.05 kg wheels
            PhysxSchema.PhysxJointAPI.Apply(joint(stage, name)).CreateArmatureAttr(WHEEL_ARMATURE)
    if thin:
        for link in WHEEL_LINKS:                                    # 3. 5 cm wide cylinder -> 1 cm: scrubs the ground less when turning in place
            collisions = stage.GetPrimAtPath(f"{ROBOT}/{link}/collisions")
            collisions.SetInstanceable(False)                       # a shared shape (instance) must be released before editing
            cylinder = [prim for prim in Usd.PrimRange(collisions) if prim.GetTypeName() == "Cylinder"][0]
            UsdGeom.Cylinder(cylinder).GetHeightAttr().Set(WHEEL_WIDTH)
    if motor:
        set_friction(stage, WHEEL_LINKS, WHEEL_FRICTION)
        for name in WHEEL_JOINTS:                                   # 4. velocity gain and max torque of the motor
            drive(stage, name).GetDampingAttr().Set(gain * PER_DEGREE)
            drive(stage, name).GetMaxForceAttr().Set(MOTOR_TORQUE)


def tune_arms(stage, gains=True, gravity_off=True):
    """Change the arm joint drive values to the original values and turn off gravity on the arm links.

    This is not gravity compensation (the joints give extra torque equal to the arm weight); it removes gravity. The arms do not sag either way,
    but here the arm weight does not load the base.
    """
    if gains:
        for name in ARM_JOINTS:
            drive(stage, name).GetStiffnessAttr().Set(ARM_KP * PER_DEGREE)
            drive(stage, name).GetDampingAttr().Set(ARM_KV * PER_DEGREE)
    if gravity_off:
        for link in stage.GetPrimAtPath(ROBOT).GetChildren():
            if link.GetName().startswith(("openarm_left", "openarm_right")) and link.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxRigidBodyAPI.Apply(link).CreateDisableGravityAttr(True)


def tune_gripper(stage):
    for name in FINGER_JOINTS:
        drive(stage, name).GetStiffnessAttr().Set(GRIP_KP)          # linear joints are per meter, so the value goes in as is
        drive(stage, name).GetDampingAttr().Set(GRIP_KV)
        drive(stage, name).GetMaxForceAttr().Set(GRIP_FORCE)


def tune_pl2m(stage):
    """Conclusion of this lesson: later lessons import the robot and then call this one function."""
    tune_wheels(stage)
    tune_arms(stage)
    tune_gripper(stage)


def set_wheel_velocity(stage, linear, angular):
    """Forward speed v [m/s] and turning speed ω [rad/s] to the Target Velocity [°/s] of the two wheels."""
    left = (linear - angular * WHEEL_DISTANCE / 2) / WHEEL_RADIUS
    right = (linear + angular * WHEEL_DISTANCE / 2) / WHEEL_RADIUS
    for name, value in zip(WHEEL_JOINTS, (left, right)):
        drive(stage, name).GetTargetVelocityAttr().Set(math.degrees(value))


def set_arm_targets(stage, targets):
    for joint_name, target in zip(ARM_JOINTS, targets):
        drive(stage, joint_name).GetTargetPositionAttr().Set(target)


def set_arm_pose(stage, name):
    """Change the arm targets at once (step input). The arms move at the joint velocity limit and kick the base. Used only in tests."""
    set_arm_targets(stage, pose_degrees(name))


def blend(begin, end, ratio):
    """Targets between two poses. ratio 0 -> 1 is reshaped into a curve that is slow at both ends, then used to mix."""
    s = min(max(ratio, 0.0), 1.0)
    s = s * s * (3.0 - 2.0 * s)
    return [a + (b - a) * s for a, b in zip(begin, end)]


def move_arms(stage, sim, name, seconds):
    """Move the arm targets little by little over seconds (call during Play). In later lessons a MoveIt trajectory does this."""
    begin = [drive(stage, joint_name).GetTargetPositionAttr().Get() or 0.0 for joint_name in ARM_JOINTS]
    end, start = pose_degrees(name), sim.time
    while sim.time - start < seconds:
        sim.app.update()
        set_arm_targets(stage, blend(begin, end, (sim.time - start) / seconds))


def set_gripper(stage, opening):
    """Open the fingers of both grippers by opening [m] (0 = closed, GRIP_OPEN = fully open)."""
    for name in FINGER_JOINTS:
        drive(stage, name).GetTargetPositionAttr().Set(opening)


def add_keyboard_drive(max_linear=MAX_LINEAR, max_angular=MAX_ANGULAR):
    """Same graph as Lesson 11: W - S -> forward, A - D -> turn -> Differential Controller -> wheel joints."""
    enable_extension("isaacsim.robot.wheeled_robots")
    keys = og.Controller.Keys
    nodes = [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
             ("DifferentialController", "isaacsim.robot.wheeled_robots.DifferentialController"),
             ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController")]
    values = [("DifferentialController.inputs:wheelRadius", WHEEL_RADIUS), ("DifferentialController.inputs:wheelDistance", WHEEL_DISTANCE),
              ("DifferentialController.inputs:maxLinearSpeed", max_linear), ("DifferentialController.inputs:maxAngularSpeed", max_angular),
              ("ArticulationController.inputs:targetPrim", ROBOT), ("ArticulationController.inputs:jointNames", WHEEL_JOINTS)]
    connects = [("OnPlaybackTick.outputs:tick", "DifferentialController.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                ("DifferentialController.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand")]
    for key in "WASD":
        nodes += [(key, "omni.graph.nodes.ReadKeyboardState"), (f"ToDouble{key}", "omni.graph.nodes.ToDouble")]
        values += [(f"{key}.inputs:key", key)]
        connects += [(f"{key}.outputs:isPressed", f"ToDouble{key}.inputs:value")]
    for name, plus, minus, scale, target in (("Linear", "W", "S", max_linear, "linearVelocity"), ("Angular", "A", "D", max_angular, "angularVelocity")):
        nodes += [(f"Sub{name}", "omni.graph.nodes.Subtract"), (f"Scale{name}", "omni.graph.nodes.ConstantDouble"),
                  (f"Speed{name}", "omni.graph.nodes.Multiply")]
        values += [(f"Scale{name}.inputs:value", scale)]
        connects += [(f"ToDouble{plus}.outputs:converted", f"Sub{name}.inputs:a"), (f"ToDouble{minus}.outputs:converted", f"Sub{name}.inputs:b"),
                     (f"Sub{name}.outputs:difference", f"Speed{name}.inputs:a"), (f"Scale{name}.inputs:value", f"Speed{name}.inputs:b"),
                     (f"Speed{name}.outputs:product", f"DifferentialController.inputs:{target}")]
    og.Controller.edit({"graph_path": GRAPH, "evaluator_name": "execution"},
                       {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connects})


def add_slab(stage, center, size, thickness):
    """Lay a box whose top face is 2 cm high as the ground (--test slab). It extends downward by its thickness."""
    slab = UsdGeom.Cube.Define(stage, "/World/Slab")
    slab.CreateSizeAttr(1.0)
    set_pose(slab.GetPrim(), translate=(center[0], center[1], SLAB_TOP - thickness / 2.0), scale=(size[0], size[1], thickness))
    UsdPhysics.CollisionAPI.Apply(slab.GetPrim())
    return slab.GetPrim()


def fresh_robot(height=0.05):
    """Import PL-2M into a new scene."""
    stage = new_scene()
    import_pl2m(stage, find_urdf(DEFAULT_URDF), height=height)
    return stage


def measure_motion(stage, sim, linear, angular, seconds):
    """Drive for seconds and measure (distance forward [m], angle turned [°], speed after 1 s [m/s] or [°/s])."""
    body = stage.GetPrimAtPath(BODY)
    set_wheel_velocity(stage, linear, angular)
    x0, y0, _, yaw_before = pose_of(body)
    start, turned, early = sim.time, 0.0, None
    while sim.time - start < seconds:
        sim.app.update()
        x, y, _, yaw = pose_of(body)
        turned += (yaw - yaw_before + 180.0) % 360.0 - 180.0
        yaw_before = yaw
        if early is None and sim.time - start >= 1.0:
            early = (math.hypot(x - x0, y - y0), turned, sim.time)
    distance, span = math.hypot(x - x0, y - y0), sim.time - early[2]
    set_wheel_velocity(stage, 0.0, 0.0)
    return distance, turned, ((distance - early[0]) / span, (turned - early[1]) / span)


def test_wheels():
    """Add the settings one by one and measure straight driving (0.3 m/s) and turning in place (0.7 rad/s) for 3 s each."""
    cases = [("As imported", dict(friction=False, armature=False, thin=False, motor=False)),
             ("1. caster friction 0.002", dict(armature=False, thin=False, motor=False)),
             ("2. + wheel inertia 0.05", dict(thin=False, motor=False)),
             ("3. + collision width 1 cm", dict(motor=False)),
             ("4. + motor, friction 1.2", dict()),             # motor values: velocity gain 100, max torque 18
             ("(4 with original gain 10)", dict(gain=10.0))]
    print(f"{'Setting':<26} {'fwd 3s[m]':>10} {'speed@1s':>10} {'turn 3s[°]':>10} {'speed@1s':>10}", flush=True)
    print(f"{'(expected)':<26} {0.3 * 3:>10.2f} {0.30:>10.2f} {math.degrees(0.7) * 3:>10.1f} {math.degrees(0.7):>10.1f}", flush=True)
    for name, options in cases:
        row = []
        for linear, angular in ((0.3, 0.0), (0.0, 0.7)):
            stage = fresh_robot()
            tune_wheels(stage, **options)
            sim = Sim(app)
            sim.play()
            sim.run(1.0)
            distance, turned, speed = measure_motion(stage, sim, linear, angular, 3.0)
            row += [distance, speed[0]] if linear else [turned, speed[1]]
            sim.stop()
        print(f"{name:<26} {row[0]:>10.2f} {row[1]:>10.2f} {row[2]:>10.1f} {row[3]:>10.1f}", flush=True)


def test_arms(out=None):
    """Switch from the arms-down pose to the carry pose at once and watch for 2 s (step input)."""
    cases = [("Importer defaults", dict(gains=False, gravity_off=False)),
             ("Orig. (kp 500 · kv 35)", dict(gravity_off=False)),
             ("Orig. + no arm gravity", dict())]
    targets, series = pose_degrees("carry"), {}
    print(f"{'Setting':<22} {'0.25 s':>7} {'0.5 s':>7} {'1 s':>7} {'2 s':>7}   {'base pushed':>30}   (columns 2-5: largest error among the 14 arm joints [°])", flush=True)
    for name, options in cases:
        stage = fresh_robot()
        tune_wheels(stage)
        tune_arms(stage, **options)
        body = stage.GetPrimAtPath(BODY)
        sim = Sim(app)
        sim.play()
        sim.run(1.0)
        x0, y0, _, _ = pose_of(body)
        set_arm_pose(stage, "carry")
        start, rows = sim.time, []
        while sim.time - start < 2.0:
            sim.app.update()
            errors = [abs(joint_position(stage, joint_name) - target) for joint_name, target in zip(ARM_JOINTS, targets)]
            rows.append((round(sim.time - start, 3), round(max(errors), 2)))
        x, y, _, _ = pose_of(body)
        at = lambda t: min(rows, key=lambda row: abs(row[0] - t))[1]
        print(f"{name:<22} {at(0.25):>7.1f} {at(0.5):>7.1f} {at(1.0):>7.1f} {at(2.0):>7.1f}   {math.hypot(x - x0, y - y0) * 1000:27.1f} mm", flush=True)
        series[name] = rows
        sim.stop()
    if out:
        with open(out, "w") as file:
            json.dump(series, file, ensure_ascii=False)
        print("Saved:", out, flush=True)


def test_gripper():
    """Open (44 mm), close (0) and half-open (20 mm) the left gripper, and watch both finger positions every 0.25 s."""
    names = ("openarm_left_finger_joint1", "openarm_left_finger_joint2")
    for case, tuned in (("Importer defaults", False), ("Original values (kp 1800 · kv 15 · 30 N)", True)):
        stage = fresh_robot()
        if tuned:
            tune_gripper(stage)
        sim = Sim(app)
        sim.play()
        sim.run(1.0)
        print(f"{case}", flush=True)
        print(f"  {'goal[mm]':>8}   position of finger 1 / finger 2 every 0.25 s [mm]", flush=True)
        for target in (GRIP_OPEN, 0.0, 0.02):
            drive(stage, names[0]).GetTargetPositionAttr().Set(target)
            cells = []
            for _ in range(4):
                sim.run(0.25)
                cells.append(" / ".join(f"{joint_position(stage, name) * 1000:5.1f}" for name in names))
            print(f"  {target * 1000:>8.0f}   " + "   ".join(cells), flush=True)
        sim.stop()


def test_hold():
    """Drive 1 m straight -> turn 90° -> stop and move the arms to the carry pose.

    Measures how far the robot is pushed when the arms move at once and over 1 s, with motor gain 10 (original) and 100.
    """
    print(f"{'Motor gain':<10} {'Arm move':<10} {'fwd[m]':>7} {'turn[°]':>7} {'max shoulder[°/s]':>17} {'push 0-1.5s[mm]':>16} {'next 4s[mm]':>12}", flush=True)
    for gain, seconds in ((10.0, 0.0), (MOTOR_GAIN, 0.0), (10.0, 1.0), (MOTOR_GAIN, 1.0)):
        stage = fresh_robot()
        tune_pl2m(stage)
        for name in WHEEL_JOINTS:
            drive(stage, name).GetDampingAttr().Set(gain * PER_DEGREE)
        body = stage.GetPrimAtPath(BODY)
        sim = Sim(app)
        sim.play()
        sim.run(1.0)
        move_arms(stage, sim, "transport", 1.5)
        sim.run(0.5)
        x0, y0, _, yaw0 = pose_of(body)
        set_wheel_velocity(stage, 0.25, 0.0)
        sim.run(4.0)
        x1, y1, _, _ = pose_of(body)
        set_wheel_velocity(stage, 0.0, 0.5)
        sim.run(math.pi)
        yaw1 = pose_of(body)[3]
        set_wheel_velocity(stage, 0.0, 0.0)
        begin, end = pose_degrees("transport"), pose_degrees("carry")
        shoulder, fastest, during = "openarm_left_joint2", 0.0, None      # the joint that turns the most (136°)
        xa, ya, _, _ = pose_of(body)
        start, angle, clock = sim.time, joint_position(stage, shoulder), sim.time
        while sim.time - start < 5.5:
            set_arm_targets(stage, blend(begin, end, (sim.time - start) / seconds if seconds else 1.0))
            sim.app.update()
            now = joint_position(stage, shoulder)
            if sim.time > clock:
                fastest = max(fastest, abs(now - angle) / (sim.time - clock))
            angle, clock = now, sim.time
            if during is None and sim.time - start >= 1.5:
                during = pose_of(body)
        xb, yb, _, _ = pose_of(body)
        print(f"{gain:<10g} {'at once' if not seconds else f'over {seconds:g} s':<10} {math.hypot(x1 - x0, y1 - y0):>7.3f} {yaw1 - yaw0:>7.1f} {fastest:>17.0f} "
              f"{math.hypot(during[0] - xa, during[1] - ya) * 1000:>16.1f} {math.hypot(xb - during[0], yb - during[1]) * 1000:>12.1f}", flush=True)
        sim.stop()


def test_slab():
    """Reference: drive straight at 0.1 m/s for 6 s on a plane ground and on a thin box (expected 0.6 m).

    The box is 9 × 6 m and its top face is 2 cm high. Only the thickness changes. The two spots are near the center and toward the edge of the box.
    """
    spots = {"near center": (5.3, -3.2, 0.0), "near edge": (7.65, -2.82, 90.0)}
    print(f"{'Ground':<14} {'Spot':<12} {'dist[m]':>9}", flush=True)
    for thickness in (None, 0.02, 0.05, 0.10, 1.0):
        for spot, (x, y, yaw) in spots.items():
            top = SLAB_TOP if thickness else 0.0
            stage = fresh_robot(height=top + 0.05)
            if thickness:
                add_slab(stage, (4.5, -3.0), (9.0, 6.0), thickness)
            set_pose(stage.GetPrimAtPath(ROBOT), translate=(x, y, top + 0.05), rotate_xyz=(0.0, 0.0, yaw))
            tune_pl2m(stage)
            body = stage.GetPrimAtPath(BODY)
            sim = Sim(app)
            sim.play()
            sim.run(1.0)
            move_arms(stage, sim, "transport", 1.5)
            sim.run(0.5)
            x0, y0, _, _ = pose_of(body)
            set_wheel_velocity(stage, 0.1, 0.0)
            sim.run(6.0)
            x1, y1, _, _ = pose_of(body)
            print(f"{'plane' if not thickness else f'box {thickness * 100:g} cm':<14} {spot:<12} {math.hypot(x1 - x0, y1 - y0):>9.3f}", flush=True)
            sim.stop()


def demo(stage, sim):
    """The fully tuned robot: arms to the driving pose -> 1 m straight -> 90° to the left -> arms to the carry pose -> open and close the grippers."""
    body = stage.GetPrimAtPath(BODY)
    steps = [("Arms: driving pose", lambda: move_arms(stage, sim, "transport", 1.5), 0.5),
             ("Forward 0.25 m/s", lambda: set_wheel_velocity(stage, 0.25, 0.0), 4.0),
             ("Turn left 0.5 rad/s", lambda: set_wheel_velocity(stage, 0.0, 0.5), math.pi),
             ("Stop, arms: carry pose", lambda: (set_wheel_velocity(stage, 0.0, 0.0), move_arms(stage, sim, "carry", 2.0)), 0.5),
             ("Open gripper", lambda: set_gripper(stage, GRIP_OPEN), 1.0),
             ("Close gripper", lambda: set_gripper(stage, 0.0), 1.0)]
    x0, y0, _, yaw0 = pose_of(body)
    print(f"{'Step':<22} {'x[m]':>7} {'y[m]':>7} {'yaw[°]':>7} {'L elbow[°]':>12} {'L finger[mm]':>12}", flush=True)
    for name, action, seconds in steps:
        action()
        sim.run(seconds)
        x, y, _, yaw = pose_of(body)
        print(f"{name:<22} {x - x0:>7.3f} {y - y0:>7.3f} {round(yaw - yaw0, 1) + 0.0:>7.1f} {joint_position(stage, 'openarm_left_joint4'):>12.1f} "
              f"{joint_position(stage, 'openarm_left_finger_joint1') * 1000:>12.1f}", flush=True)


if __name__ == "__main__":
    if args.test:
        {"wheels": test_wheels, "gripper": test_gripper, "hold": test_hold, "slab": test_slab}.get(args.test, lambda: test_arms(args.out))()
        app.close()
        sys.exit(0)

    stage = new_scene()
    start = (0.0, 0.0, 0.05)
    if args.booth:                                # inside the booth of Lesson 38, start between the consultation tables
        sys.path.insert(0, os.path.join(REPO, "38_pl2m_booth"))
        import make_booth
        mjcf = make_booth.read_mjcf(make_booth.build_mjcf())
        make_booth.add_booth(stage, mjcf)
        make_booth.add_lights(stage, mjcf)
        make_booth.add_cups(stage)
        start = (make_booth.SPAWN[0], make_booth.SPAWN[1], 0.05)
    robot = import_pl2m(stage, find_urdf(DEFAULT_URDF))
    set_pose(robot, translate=start)
    tune_pl2m(stage)
    if args.keyboard:
        add_keyboard_drive()
    if args.gui or args.keyboard:
        set_view(eye=(start[0] - 2.4, start[1] - 2.6, 2.2), target=(start[0] + 0.4, start[1], 0.6))
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    if args.keyboard:
        move_arms(stage, sim, "transport", 1.5)
        print("Click the viewport once, then drive with W (forward) S (back) A (left) D (right). Close the window to finish.", flush=True)
        sim.wait_until_closed()
    else:
        demo(stage, sim)
        if args.gui:
            sim.wait_until_closed()
    sim.stop()
    app.close()
