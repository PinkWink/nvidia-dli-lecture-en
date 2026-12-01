"""Lesson 40: Gravity on the arms. Measures how gravity affects the arms and the base, and compensates for gravity with joint torques.

    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test read       # read "the force needed to hold against gravity" for each pose
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test formula    # compute the same values with the formula and compare
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test compare    # compensate only the left arm and compare with the right arm (position, torque)
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test sag        # sag per pose with four ways of handling gravity
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test load       # forces on the wheels and casters from the ground
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test wrong      # two common mistakes: 6-entry offset, compensating with gravity off
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test solver     # sag with the drive only, and the solver iteration count
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test motion     # error while the arms are moving
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py                   # demo with weak arms (kp 50), compensating only the left arm
    ~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --gui             # the same demo in a window

Lesson 39 turned off gravity on the arm links so that only the arm motion was visible. Here gravity is turned back on, and
the joints output extra torque equal to the arm weight, as in the original (bias_compensation in the MuJoCo settings).
Later lessons call prepare_pl2m(stage) after importing, and create GravityCompensation() after Play.
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
ROOT = "/World/pl2m/base_footprint"                  # root of the articulation
HANDS = {"left": "/World/pl2m/openarm_left_hand", "right": "/World/pl2m/openarm_right_hand"}
GRAVITY = 9.81                                       # gravitational acceleration [m/s²] (value of the scene)
GROUND_LINKS = ["left_wheel", "right_wheel", "front_left_caster", "front_right_caster", "rear_left_caster", "rear_right_caster"]
REACH = {  # poses where gravity matters most [rad] (left arm; the right arm is flipped with MIRROR of Lesson 39)
    "forward": [-1.5708, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],        # both arms straight forward
    "backward": [1.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],           # backward
    "side": [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0, 0.0],           # to the side
}
POSE_LABELS = {"down": "down", "transport": "driving", "carry": "carry", "forward": "forward", "backward": "backward", "side": "side"}
STIFF_KP, STIFF_KV = 2000.0, 70.0                    # values for "raising the gains only": kp x4, kv x2
SOFT_KP, SOFT_KV = 50.0, 11.0                        # weak arms used in the demo: kp 1/10


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--test", choices=["read", "formula", "compare", "sag", "load", "wrong", "solver", "motion"], help="measure one thing")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--out", metavar="JSON", help="save the result of --test compare / sag / load to this file")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui})

import numpy as np
import omni.physics.tensors
import omni.physx
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "39_pl2m_drive"))
from common.sim import Sim, set_view
from pl2m_drive import (ARM_JOINTS, ARM_KP, BODY, JOINTS, MIRROR, PER_DEGREE, POSES, ROBOT, blend, drive, fresh_robot, joint_position, move_arms,
                        pose_degrees, set_arm_targets, tune_arms, tune_gripper, tune_wheels)

POSES.update(REACH)
LEFT_ARM, RIGHT_ARM = ARM_JOINTS[:7], ARM_JOINTS[7:]


def prepare_pl2m(stage, arm_gravity=True):
    """Same as tune_pl2m of Lesson 39, but gravity on the arm links stays on. Later lessons call this function after importing."""
    tune_wheels(stage)
    tune_arms(stage, gravity_off=not arm_gravity)
    tune_gripper(stage)


def set_arm_gains(stage, kp, kv):
    for name in ARM_JOINTS:
        drive(stage, name).GetStiffnessAttr().Set(kp * PER_DEGREE)
        drive(stage, name).GetDampingAttr().Set(kv * PER_DEGREE)


class GravityCompensation:
    """Every physics step, adds to the arm joints the force needed to hold against gravity in the current pose. Create it after Play.

    The position drive (kp, kv) keeps working as it is, and this force is added to it. With enabled set to False it applies 0.
    """

    def __init__(self, joints=ARM_JOINTS, coriolis=False, shift=None):
        self.physics = omni.physics.tensors.create_simulation_view("numpy")
        self.robot = self.physics.create_articulation_view(ROOT)
        self.names = list(self.robot.shared_metatype.dof_names)
        self.dofs = np.array([self.names.index(name) for name in joints], dtype=int)
        # A robot not fixed to the ground has the root in the first 6 entries (3 forces + 3 moments); the joints come after
        self.shift = (0 if self.robot.shared_metatype.fixed_base else 6) if shift is None else shift
        self.enabled, self.coriolis = True, coriolis
        self._every = np.arange(self.robot.count)
        self._sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_step)

    def raw(self):
        """The values exactly as PhysX computes them: 6 root entries + joints (joints only for a robot fixed to the ground)."""
        return self.robot.get_gravity_compensation_forces()[0].copy()

    def forces(self):
        """Force needed to hold against gravity for each arm joint [N·m] (in the order of joints)."""
        return self.raw()[self.shift + self.dofs]

    def state(self, names):
        """For the joints: (target [°], angle [°], total torque the joint is holding [N·m], the part of it added as compensation [N·m])."""
        index = [self.names.index(name) for name in names]
        return (np.degrees(self.robot.get_dof_position_targets()[0][index]), np.degrees(self.robot.get_dof_positions()[0][index]),
                self.robot.get_dof_projected_joint_forces()[0][index].copy(), self.robot.get_dof_actuation_forces()[0][index].copy())

    def _on_step(self, dt):
        efforts = np.zeros((self.robot.count, self.robot.max_dofs), dtype=np.float32)
        if self.enabled:
            needed = self.robot.get_gravity_compensation_forces()
            if self.coriolis:                                     # also the forces that appear when moving (Coriolis, centrifugal)
                needed = needed + self.robot.get_coriolis_and_centrifugal_compensation_forces()
            efforts[:, self.dofs] = needed[:, self.shift + self.dofs]
            self.add_extra(efforts)
        self.robot.set_dof_actuation_forces(efforts, self._every)

    def add_extra(self, efforts):
        """If there is more force to add to the compensation, add it to efforts (Lesson 43: weight of the object in the hand)."""

    def stop(self):
        self._sub = None
        self.robot.set_dof_actuation_forces(np.zeros((self.robot.count, self.robot.max_dofs), dtype=np.float32), self._every)


class GroundScale:
    """A scale that reads the forces on the 2 wheels and 4 casters from the ground. Call prepare before Play, create it after Play."""

    @staticmethod
    def prepare(stage):
        for link in GROUND_LINKS:                                 # make them report contacts
            PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(f"{ROBOT}/{link}")).CreateThresholdAttr(0.0)
        # A robot standing still soon goes to sleep, and while asleep the contact force reads 0. Keep it awake
        PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(ROOT)).CreateSleepThresholdAttr(0.0)

    def __init__(self):
        self.physics = omni.physics.tensors.create_simulation_view("numpy")
        self.contacts = self.physics.create_rigid_contact_view([f"{ROBOT}/{link}" for link in GROUND_LINKS], filter_patterns=[[] for _ in GROUND_LINKS])

    def read(self, sim, seconds=0.5):
        """Average over seconds: upward force on each link [N] (in the order of GROUND_LINKS)."""
        samples = []
        sub = omni.physx.get_physx_interface().subscribe_physics_step_events(
            lambda dt: samples.append(self.contacts.get_net_contact_forces(dt)[:, 2].copy()))
        sim.run(seconds)
        sub = None
        return np.mean(samples, axis=0)


def arm_errors(stage, pose):
    """(current angle - target) of the 14 arm joints [°]."""
    return np.array([joint_position(stage, name) - target for name, target in zip(ARM_JOINTS, pose_degrees(pose))])


def hand_position(stage, side="left"):
    """Position of the hand relative to the base [m] (x forward, y left, z up)."""
    base = UsdGeom.Xformable(stage.GetPrimAtPath(BODY)).ComputeLocalToWorldTransform(0)
    hand = UsdGeom.Xformable(stage.GetPrimAtPath(HANDS[side])).ComputeLocalToWorldTransform(0)
    return np.array(base.GetInverse().Transform(hand.ExtractTranslation()))


def world(stage, link):
    return UsdGeom.Xformable(stage.GetPrimAtPath(f"{ROBOT}/{link}")).ComputeLocalToWorldTransform(0)


def gravity_torque(stage, compensation, joint_name):
    """Computed with the formula: the force needed to hold the torque that the weight of the links after the joint makes about the joint axis [N·m].

    τ = Σ mᵢ · g · ( a · ( (cᵢ - p) × ẑ ) )     a joint axis, p a point on the axis, cᵢ center of mass of the link, ẑ up
    Returns: (sum, [(link, mass, horizontal distance seen from the axis, torque), ...])
    """
    names = list(compensation.robot.shared_metatype.link_names)
    parents = list(compensation.robot.shared_metatype.link_parents)
    masses, centers = compensation.robot.get_masses()[0], compensation.robot.get_coms()[0]
    joint = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(f"{JOINTS}/{joint_name}"))
    child = joint.GetBody1Rel().GetTargets()[0].name
    frame = world(stage, child)                                   # the joint axis is written in the frame of the child link (body1)
    point = frame.Transform(Gf.Vec3d(*joint.GetLocalPos1Attr().Get()))
    local = Gf.Rotation(Gf.Quatd(joint.GetLocalRot1Attr().Get())).TransformDir(Gf.Vec3d(*[float(joint.GetAxisAttr().Get() == a) for a in "XYZ"]))
    axis = frame.TransformDir(local).GetNormalized()
    after = [child]                                               # every link attached after this joint
    for name, parent in zip(names, parents):                      # link names come in order from the root outward
        if parent in after and name not in after:
            after.append(name)
    rows, up = [], Gf.Vec3d(0, 0, 1)
    for name in after:
        index = names.index(name)
        center = world(stage, name).Transform(Gf.Vec3d(*[float(v) for v in centers[index][:3]]))
        arm = Gf.Dot(axis, Gf.Cross(center - point, up))          # horizontal distance seen from the axis (signed)
        rows.append((name, float(masses[index]), arm, float(masses[index]) * GRAVITY * arm))
    return sum(row[3] for row in rows), rows


def base_pitch(stage):
    """Angle the base is tilted forward or backward [°] (+ when the front lifts)."""
    matrix = UsdGeom.Xformable(stage.GetPrimAtPath(BODY)).ComputeLocalToWorldTransform(0)
    return math.degrees(math.asin(max(-1.0, min(1.0, matrix[0][2]))))


def start(arm_gravity=True, gains=None, compensate=False, scale=False, iterations=None, **options):
    """Imports the robot into a new scene and presses Play. Returns (stage, sim, compensation, scale)."""
    stage = fresh_robot()
    prepare_pl2m(stage, arm_gravity=arm_gravity)
    if gains:
        set_arm_gains(stage, *gains)
    if iterations:                                                # solver iteration count of the articulation (the imported robot has 32)
        PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(ROOT)).CreateSolverPositionIterationCountAttr(iterations)
    if scale:
        GroundScale.prepare(stage)
    if args.gui:
        set_view(eye=(2.3, -1.7, 1.25), target=(0.15, 0.0, 0.72))     # from the front side: so the heights of the two arms can be compared
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    compensation = GravityCompensation(**options) if compensate else None
    return stage, sim, compensation, GroundScale() if scale else None


def finish(sim, compensation):
    if compensation:
        compensation.stop()
    sim.stop()


def test_formula():
    """Compares the values PhysX computes with values computed directly from the link masses, centers of mass and joint axes."""
    stage, sim, compensation, _ = start(arm_gravity=False, compensate=True)
    compensation.enabled = False
    move_arms(stage, sim, "forward", 1.5)
    sim.run(1.0)
    total, rows = gravity_torque(stage, compensation, LEFT_ARM[0])
    print("Arms reached forward, left arm joint 1", flush=True)
    print(f"{'link':<26} {'mass[kg]':>8} {'horiz. dist.[m]':>16} {'m·g·dist [N·m]':>14}", flush=True)
    for name, mass, arm, torque in rows:
        print(f"{name:<26} {mass:>8.3f} {arm:>16.3f} {torque:>14.2f}", flush=True)
    print(f"{'total':<26} {sum(row[1] for row in rows):>8.3f} {'':>16} {total:>14.2f}     PhysX value {compensation.forces()[0]:.2f}", flush=True)
    for pose in ("forward", "side", "carry"):
        move_arms(stage, sim, pose, 1.5)
        sim.run(1.0)
        physx = compensation.forces()[:7]
        mine = [gravity_torque(stage, compensation, name)[0] for name in LEFT_ARM]
        print(f"\n{POSE_LABELS[pose]}: left arm joints 1 ~ 7 [N·m]", flush=True)
        print("  formula " + " ".join(f"{value:7.2f}" for value in mine), flush=True)
        print("  PhysX   " + " ".join(f"{value:7.2f}" for value in physx), flush=True)
    finish(sim, compensation)


def test_compare(out=None):
    """Compensates gravity only on the left arm and moves both arms to the same poses. The right arm holds with the drive only. Logs position and torque every step."""
    stage, sim, compensation, _ = start(compensate=True, joints=LEFT_ARM)
    mirror, log, clock = np.array(MIRROR, dtype=float), [], sim.time

    def record(dt):                                               # the signs of the right arm values are matched to the left arm
        left, right = compensation.state(LEFT_ARM), [value * mirror for value in compensation.state(RIGHT_ARM)]
        log.append((sim.time - clock, left, right))
    sub = omni.physx.get_physx_interface().subscribe_physics_step_events(record)
    print(f"{'':<8} {'':<4} {'left arm (drive + comp.)':<28} {'right arm (drive)':<20} {'right hand':>12}", flush=True)
    print(f"{'pose':<7} {'joint':>5} {'error[°]':>8} {'drive[Nm]':>9} {'comp.[Nm]':>9} {'error[°]':>10} {'drive[Nm]':>9} {'lower by[mm]':>12}", flush=True)
    marks = []
    for pose, hold in (("forward", 2.5), ("side", 2.5), ("carry", 2.5), ("down", 1.5)):
        marks.append((sim.time - clock, POSE_LABELS[pose]))
        move_arms(stage, sim, pose, 1.5)
        sim.run(hold)
        _, left, right = log[-1]
        k = int(np.argmax(np.abs(right[2])))                      # the joint that needs the most force in this pose
        lower = (hand_position(stage, "left")[2] - hand_position(stage, "right")[2]) * 1000
        print(f"{POSE_LABELS[pose]:<8} {k + 1:>4} {left[1][k] - left[0][k]:>8.2f} {left[2][k] - left[3][k]:>9.2f} {left[3][k]:>9.2f} "
              f"{right[1][k] - right[0][k]:>10.2f} {right[2][k] - right[3][k]:>9.2f} {lower:>12.1f}", flush=True)
    sub = None
    finish(sim, compensation)
    if out:
        pack = lambda side: {key: [[round(float(v), 4) for v in row[side][i]] for row in log] for i, key in enumerate(("target", "angle", "total", "added"))}
        with open(out, "w") as file:
            json.dump({"time": [round(row[0], 4) for row in log], "marks": marks, "left": pack(1), "right": pack(2)}, file, ensure_ascii=False)
        print("Saved:", out, flush=True)


def test_read():
    """Reads 'the force needed to hold against gravity' that PhysX computes for each pose. Arm gravity stays off (the values depend only on the pose)."""
    stage, sim, compensation, _ = start(arm_gravity=False, compensate=True)
    compensation.enabled = False
    raw = compensation.raw()
    print(f"Number of values {len(raw)} = root 6 + joints {len(compensation.names)}", flush=True)
    print(f"{'pose':<8} {'root up[N]':>12} {'root pitch[N·m]':>18}   left arm joints 1 ~ 7 [N·m]", flush=True)
    for pose in POSE_LABELS:
        move_arms(stage, sim, pose, 1.5)
        sim.run(1.0)
        raw, left = compensation.raw(), compensation.forces()[:7]
        print(f"{POSE_LABELS[pose]:<8} {raw[2]:>12.1f} {raw[4]:>18.2f}   " + " ".join(f"{value:7.2f}" for value in left), flush=True)
    finish(sim, compensation)


MODES = [("grav. off (L39)", dict(arm_gravity=False)),
         ("grav. on, drive", dict()),
         ("grav. on, kp x4", dict(gains=(STIFF_KP, STIFF_KV))),
         ("grav. on + comp.", dict(compensate=True))]


def test_sag(out=None):
    """Holds six poses with four ways of handling gravity, and measures the joint error and how far the hand dropped."""
    table, reference = {}, {}
    for mode, options in MODES:
        stage, sim, compensation, _ = start(**options)
        for pose in POSE_LABELS:
            move_arms(stage, sim, pose, 1.5)
            sim.run(2.0)
            error, hand = float(np.max(np.abs(arm_errors(stage, pose)))), hand_position(stage)
            reference.setdefault(pose, hand)                      # the hand position of the first row (gravity off) is the reference
            table[(mode, pose)] = (error, float(reference[pose][2] - hand[2]) * 1000)
        finish(sim, compensation)
    for title, column, form in (("Largest joint error [°]", 0, "{:10.2f}"), ("Distance the hand dropped [mm] (difference from the gravity-off case)", 1, "{:10.1f}")):
        print(f"\n{title}", flush=True)
        print(f"{'':<16}" + "".join(f"{POSE_LABELS[pose]:>10}" for pose in POSE_LABELS), flush=True)
        for mode, _ in MODES:
            print(f"{mode:<16}" + "".join(form.format(table[(mode, pose)][column]) for pose in POSE_LABELS), flush=True)
    if out:
        with open(out, "w") as file:
            json.dump({mode: {pose: table[(mode, pose)] for pose in POSE_LABELS} for mode, _ in MODES}, file, ensure_ascii=False)
        print("Saved:", out, flush=True)


def test_load(out=None):
    """Measures the force the ground holds up in each pose, with arm gravity off and with it on and compensated."""
    result = {}
    for mode, options in (MODES[0], MODES[3]):
        stage, sim, compensation, scale = start(scale=True, **options)
        print(f"\n{mode}", flush=True)
        print(f"{'pose':<8} {'total[N]':>8} {'→ [kg]':>9} {'wheels':>8} {'front cas.':>10} {'rear cas.':>10} {'tilt[°]':>10}", flush=True)
        for pose in POSE_LABELS:
            move_arms(stage, sim, pose, 1.5)
            sim.run(2.0)
            force = scale.read(sim)
            row = (force.sum(), force[:2].sum(), force[2:4].sum(), force[4:].sum(), base_pitch(stage))
            result.setdefault(mode, {})[pose] = [float(value) for value in row]
            print(f"{POSE_LABELS[pose]:<8} {row[0]:>8.1f} {row[0] / 9.81:>9.2f} {row[1]:>8.1f} {row[2]:>10.1f} {row[3]:>10.1f} {row[4]:>10.3f}", flush=True)
        finish(sim, compensation)
    if out:
        with open(out, "w") as file:
            json.dump(result, file, ensure_ascii=False)
        print("Saved:", out, flush=True)


def test_wrong():
    """Two easy mistakes when adding compensation. Looks at the joint error with the arms reached forward."""
    cases = [("correct: gravity on", dict(compensate=True)),
             ("mistake 1: no root skip", dict(compensate=True, shift=0)),
             ("mistake 2: gravity off", dict(arm_gravity=False, compensate=True))]
    print(f"{'case':<24} {'max error[°]':>16} {'L joint 1 err[°]':>18} {'hand z[m]':>10}", flush=True)
    for name, options in cases:
        stage, sim, compensation, _ = start(**options)
        move_arms(stage, sim, "forward", 1.5)
        sim.run(2.0)
        errors = arm_errors(stage, "forward")
        print(f"{name:<24} {np.max(np.abs(errors)):>16.2f} {errors[0]:>18.2f} {hand_position(stage)[2]:>10.3f}", flush=True)
        finish(sim, compensation)


def test_solver():
    """Reaches the arms forward and measures the sag of left arm joint 1 while changing the solver iteration count. The estimate is (force holding against gravity) / kp."""
    print(f"{'case':<14} {'iter.':>6} {'L joint 1 err[°]':>18} {'force / kp [°]':>16}", flush=True)
    for name, options in (("drive only", dict()), ("drive + comp.", dict(compensate=True))):
        for iterations in (4, 32, 64, 255):
            stage, sim, compensation, _ = start(iterations=iterations, **options)
            reader = compensation or GravityCompensation()
            if not compensation:
                reader.stop()                                     # used only to read the values
            move_arms(stage, sim, "forward", 1.5)
            sim.run(3.0)
            guess = math.degrees(abs(reader.forces()[0]) / ARM_KP) if not compensation else 0.0
            print(f"{name:<14} {iterations:>6} {arm_errors(stage, 'forward')[0]:>18.2f} {guess:>16.2f}", flush=True)
            finish(sim, compensation)


def test_motion():
    """While moving from the down pose to the forward reach in 1.5 s, measures the largest gap between the angle and the target."""
    cases = [("grav. off (L39)", dict(arm_gravity=False)),
             ("grav. on, drive", dict()),
             ("grav. on + comp.", dict(compensate=True)),
             ("comp. incl. motion", dict(compensate=True, coriolis=True))]
    print(f"{'case':<20} {'max in motion[°]':>16} {'stop + 2 s[°]':>14}", flush=True)
    for name, options in cases:
        stage, sim, compensation, _ = start(**options)
        begin, end, worst, clock = pose_degrees("down"), pose_degrees("forward"), 0.0, sim.time
        while sim.time - clock < 1.5:
            sim.app.update()
            targets = blend(begin, end, (sim.time - clock) / 1.5)
            set_arm_targets(stage, targets)
            now = [joint_position(stage, joint_name) for joint_name in ARM_JOINTS]
            worst = max(worst, max(abs(a - b) for a, b in zip(now, targets)))
        sim.run(2.0)
        print(f"{name:<20} {worst:>16.2f} {np.max(np.abs(arm_errors(stage, 'forward'))):>14.2f}", flush=True)
        finish(sim, compensation)


def demo():
    """With weak arms (kp 50), compensates gravity only on the left arm and moves both arms to the same poses. The weaker the gains, the clearer the difference."""
    stage, sim, compensation, _ = start(gains=(SOFT_KP, SOFT_KV), compensate=True, joints=LEFT_ARM)
    print(f"{'pose':<8} {'L (comp.) err[°]':>16} {'R (drive) err[°]':>18} {'L hand z[m]':>11} {'R hand z[m]':>12}", flush=True)
    for pose in ("forward", "side", "forward", "down"):
        move_arms(stage, sim, pose, 2.0)
        sim.run(2.5)
        errors = np.abs(arm_errors(stage, pose))
        print(f"{POSE_LABELS[pose]:<8} {errors[:7].max():>16.2f} {errors[7:].max():>18.2f} {hand_position(stage, 'left')[2]:>11.3f} {hand_position(stage, 'right')[2]:>12.3f}", flush=True)
    if args.gui:
        sim.wait_until_closed()
    finish(sim, compensation)


if __name__ == "__main__":
    tests = {"read": test_read, "formula": test_formula, "compare": lambda: test_compare(args.out), "sag": lambda: test_sag(args.out), "load": lambda: test_load(args.out), "wrong": test_wrong, "solver": test_solver, "motion": test_motion}
    tests.get(args.test, demo)()
    app.close()
