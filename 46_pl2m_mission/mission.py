"""Lesson 46: Pick up a cup at the drink station and bring it to a consultation table. A mission that links Nav2 · docking · arm work with modes.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    python3 46_pl2m_mission/mission.py                                  # pink cup, drink station → consultation table 1
    python3 46_pl2m_mission/mission.py --cup cup_yellow --to consult_2  # yellow cup to consultation table 2 (right arm)
    python3 46_pl2m_mission/mission.py --cup cup_blue                   # center cup: dock 12 cm off to the side, then use the right arm
    python3 46_pl2m_mission/mission.py --only pick                      # pick only, from the docked position at the drink station (simulator with --start drinks --docked)
    python3 46_pl2m_mission/mission.py --only place                     # place motion only, from the docked position at the consultation table (nothing in the hand)
    python3 46_pl2m_mission/mission.py --no-dock                        # for comparison: no docking, pick right where Nav2 arrived
    python3 46_pl2m_mission/mission.py --cup cup_yellow --ignore-people # for comparison: do not tell MoveIt about the person standing next to the drink station
    python3 46_pl2m_mission/mission.py --save run.json                  # save the mode log

Order of the modes (in parentheses: the condition that ends the mode)
    ARM      both arms to the travel pose            (joints are at the travel pose)
    NAV2     to the front of the drink station       (Nav2 reports arrival)
    SETTLE → SEARCH → (ALIGN) → SERVO → BLIND → DOCKED      docking of Lesson 45. The arm works here, so the robot stands within 2 cm sideways
    ARM      pick the cup, go to the carry pose      (fingers stopped by the cup, arm at the carry pose, base stayed in place meanwhile)
    UNDOCK   back away                               (0.75 m by odometry)
    NAV2     to the front of the consultation table
    SETTLE → … → DOCKED
    ARM      put the cup down, go to the travel pose
    UNDOCK → NAV2 to the start position → IDLE

What is handed over between modes
    NAV2 → docking   nothing. Docking does not use the map; it looks only at the markers
    arm → docking    the side offset to stand at (aim). If the cup is outside the arm's reach, the arm asks the base to stand that far to the side (center cup)
    docking → ARM    distance to the marker face (0.43 m), how far the axis is off to the side (side), angle off the axis (turn). From these three the arm computes where the cup and the place position are
    ARM → UNDOCK     whether the arm is in the carry pose. If not, the base does not move

What the arm avoids
    furniture, and person models standing within 1 m of the docked position (layout.people_near). In the simulator people are colliders too, so the robot gets pushed if the arm touches one
"""
import argparse
import math
import os
import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath, GetStateValidity
from shape_msgs.msg import SolidPrimitive

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
for folder in ("42_pl2m_moveit", "43_pl2m_pick", "44_pl2m_nav", "45_pl2m_dock"):
    sys.path.insert(0, os.path.join(HERE, "..", folder))
import dock
from booth import STATIONS
from dock import DockError, Docker
from layout import CARRY_TIP, CUP_DIAMETER, CUP_HEIGHT, CUP_MASS, CUPS, FURNITURE, GRASP, PLACE, arm_and_aim, people_near, slot, to_base
from markers import DOCK, docked_pose
from move_arm import BASE, ERRORS, named_state, tip
from pick_cup import Picker, pose_at

dock.LABELS["ARM"] = "arm work"
ARM_TOLERANCE = 0.02                           # at a spot where the arm works, stand within 2 cm sideways. Beyond that, make a sideways move (Lesson 45 default is 5 cm)
FURNITURE_MARGIN = 0.01                        # while the arm goes to the pre-grasp position, furniture is reported grown by 1 cm on every side (add_guard)
                                               # the place position (15 cm to the side) is reachable only down to 10 cm, and the cup from 8 cm to the side. Leaving 5 cm hits those limits
BASE_STILL = (0.005, math.radians(0.5))        # if the base moves more than this while the arm works (5 mm · 0.5° by odometry), the values handed over by docking cannot be used


def joint_limits(urdf=os.path.join(HERE, "..", "work", "pl2m", "pl2m.urdf")):
    """Reads the arm joint limits from the URDF (made in Lesson 37): {joint name: (lower, upper)} [rad]."""
    import xml.etree.ElementTree as ET
    limits = {}
    for joint in ET.parse(urdf).getroot().findall("joint"):
        if joint.find("limit") is not None and "openarm" in joint.get("name"):
            limits[joint.get("name")] = (float(joint.find("limit").get("lower")), float(joint.find("limit").get("upper")))
    return limits


LIMITS = joint_limits()


class ArmError(Exception):
    """The reason the arm work cannot continue."""


def grown(kind, size, margin):
    """Size of the shape grown by margin [m] on every side. A box is (x, y, z), a cylinder is (radius, height)."""
    return tuple(v + 2.0 * margin for v in size) if kind == "box" else (size[0] + margin, size[1] + 2.0 * margin)


def shape(name, kind, center, size, yaw=0.0):
    """One obstacle to tell MoveIt about. Its position is given relative to the robot (base_footprint)."""
    item = CollisionObject(id=name, operation=CollisionObject.ADD)
    item.header.frame_id = BASE
    if kind == "box":
        item.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])]
    elif kind == "sphere":
        item.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[float(size[0])])]
    else:
        item.primitives = [SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[float(size[1]), float(size[0])])]     # (height, radius)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in center)
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    item.primitive_poses = [pose]
    return item


class Mission:
    """Drives the base (Docker) and the arm (Picker) in turn according to the mode. Only one of them moves at a time."""

    def __init__(self):
        self.base, self.arm = Docker("mission_base"), Picker()
        self.holding = None                     # cup in the hand: (arm, name)
        self.validity = self.arm.create_client(GetStateValidity, "/check_state_validity")
        self.stood = None                       # odometry when docking finished (x, y, heading)
        self.ignore_people = False              # for comparison: do not tell MoveIt about the person standing nearby

    # --- Is the base in place? ------------------------------------------
    def mark_base(self):
        """Records the base position (odometry) when the arm work starts."""
        self.base.spin(0.2)
        self.stood = self.base.odom()

    def check_base(self, when):
        """Checks that the base was not pushed while the arm moved. If it was, the values handed over by docking (the cup position) no longer hold."""
        if self.stood is None:
            return
        self.base.spin(0.2)
        x, y, yaw = self.base.odom()
        moved, turned = math.hypot(x - self.stood[0], y - self.stood[1]), abs(dock.angle_difference(yaw, self.stood[2]))
        if moved > BASE_STILL[0] or turned > BASE_STILL[1]:
            raise ArmError(f"{when}: the base moved {moved * 1000:.1f} mm · {math.degrees(turned):.1f}° while the arm was moving. The values handed over by docking cannot be used")

    def mode(self, name, why=""):
        self.base.set_mode(name, why)

    # --- Arm ------------------------------------------------------------
    def joints(self, side, pose):
        """Joint values of a named pose {joint name: angle}."""
        return {c.joint_name: c.position for c in named_state(side, pose)}

    def arm_at(self, side, pose, tolerance=0.06):
        """Is the arm at the named pose (checked with the measured joint angles)."""
        self.arm.settle(0.3)
        return all(abs(self.arm.measured.get(name, 9.0) - value) <= tolerance for name, value in self.joints(side, pose).items())

    def arm_to(self, side, pose, tries=3):
        """Sends the arm to a named pose."""
        if self.arm_at(side, pose):
            return
        constraints = Constraints(joint_constraints=named_state(side, pose))
        for _ in range(tries):
            code = self.arm.move(f"{side}_arm", constraints).error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                self.arm.settle(0.5)
                return
        raise ArmError(f"Could not send the {side} arm to the {pose} pose ({ERRORS.get(code, code)})")

    def straight(self, side, x, y, z, what):
        fraction = self.arm.straight(side, x, y, z)
        if fraction < 0.9:
            raise ArmError(f"{what}: only {fraction * 100:.0f} % of the straight line is reachable ({self.why_cut(side, (x, y, z))})")

    def plan_line(self, side, points, start=None, avoid=True):
        """Only plans the straight lines that take the hand tip through points in order. Returns (reachable fraction, joint names, trajectory points).

        With start = {joint name: angle} it computes for the arm in that configuration. Without it, it starts from the current configuration.
        """
        request = GetCartesianPath.Request()
        request.header.frame_id = BASE
        request.start_state.is_diff = True
        if start:
            request.start_state.joint_state.name, request.start_state.joint_state.position = list(start), [float(v) for v in start.values()]
        request.group_name, request.link_name = f"{side}_arm", tip(side)
        request.waypoints, request.max_step, request.avoid_collisions = [pose_at(*point) for point in points], 0.01, avoid
        answer = self.arm.call(self.arm.cartesian, request)
        path = answer.solution.joint_trajectory
        keep = [i for i, name in enumerate(path.joint_names) if name.startswith(f"openarm_{side}_joint")]
        return answer.fraction, [path.joint_names[i] for i in keep], [[point.positions[i] for i in keep] for point in path.points]

    def why_cut(self, side, points, start=None):
        """Asks MoveIt why a straight line is cut off partway: what it collides with, or which joint is at its limit.

        Plans again with collision checking off. If it is still cut off, a joint cannot go further; if it reaches the end, the collision is at the point after the cut.
        """
        points = [points] if isinstance(points[0], (int, float)) else points
        cut, _, _ = self.plan_line(side, points, start)
        free, names, path = self.plan_line(side, points, start, avoid=False)
        if not path:
            return "reason unknown"
        if free < 0.9:                                                          # not a collision: find the joints that hit their limit at the last point
            at_limit = [name[-6:] for name, value in zip(names, path[-1]) if min(value - LIMITS[name][0], LIMITS[name][1] - value) < 0.03]
            return "joint limit: " + ", ".join(at_limit) if at_limit else "out of the arm's reach"
        request = GetStateValidity.Request(group_name=f"{side}_arm")
        request.robot_state.is_diff = True
        request.robot_state.joint_state.name = names
        request.robot_state.joint_state.position = path[min(len(path) - 1, int(cut * len(path)) + 1)]
        contacts = self.arm.call(self.validity, request).contacts
        pairs = sorted({" × ".join(sorted((c.contact_body_1, c.contact_body_2))) for c in contacts})
        return "collision: " + ", ".join(pairs) if pairs else "reason unknown"

    def arm_to_joints(self, side, joints, tries=3):
        """Sends the arm to the given joint angles {name: angle} (MoveIt plans the path). This fixes the arm configuration, not just the hand tip pose."""
        goal = [JointConstraint(joint_name=name, position=float(value), tolerance_above=0.001, tolerance_below=0.001, weight=1.0) for name, value in joints.items()]
        for _ in range(tries):
            code = self.arm.move(f"{side}_arm", Constraints(joint_constraints=goal)).error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                self.arm.settle(0.5)
                return
        raise ArmError(f"Could not send the {side} arm to the given configuration ({ERRORS.get(code, code)})")

    def lower(self, side, x, y, z):
        """The last leg, lowering the cup to the tabletop. The cup is on its way to touch the tabletop, so MoveIt's collision checking is off and it goes straight.

        With collision checking on, the path to 4 mm above the tabletop was sometimes cut off in the last 1 cm (two times out of nine).
        """
        request = GetCartesianPath.Request()
        request.header.frame_id = BASE
        request.start_state.is_diff = True
        request.group_name, request.link_name = f"{side}_arm", tip(side)
        request.waypoints = [pose_at(x, y, z)]
        request.max_step = 0.01
        request.avoid_collisions = False
        request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = 0.2
        answer = self.arm.call(self.arm.cartesian, request)
        if answer.error_code.val != MoveItErrorCodes.SUCCESS or answer.fraction < 0.9:
            raise ArmError(f"Lowering: only {answer.fraction * 100:.0f} % of the straight line is reachable")
        sent = self.arm.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=answer.solution))
        rclpy.spin_until_future_complete(self.arm, sent)
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self.arm, done)
        if done.result().result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise ArmError("Lowering: could not follow the trajectory to the end")

    def add_furniture(self, station, where, more=()):
        """Puts the station's furniture and the people standing nearby into MoveIt at robot-relative positions. where = (side, turn) reported by docking."""
        items = []
        for name, kind, center, size in FURNITURE[station] + ([] if self.ignore_people else people_near(station)):
            turned = kind == "box" and abs(math.sin(STATIONS[station]["goal"][2])) > 0.7       # when the robot faces ±y, the box's width and depth swap
            items.append(shape(name, kind, to_base(station, center, *where), (size[1], size[0], size[2]) if turned else size, yaw=where[1]))
        self.arm.apply(world=items + list(more))
        return [item.id for item in items]

    def add_guard(self, station, where):
        """Adds furniture grown by FURNITURE_MARGIN on every side on top of the rest. Kept only while the arm goes to the pre-grasp position.

        If furniture is reported exactly to size, MoveIt also makes paths that almost touch the tabletop. The simulator's arm strays a few mm from such a path, so it grazed the tabletop.
        Removed while gripping and lifting the cup: the cup sits on the tabletop, so it overlaps the grown tabletop from the start.
        """
        items = []
        for name, kind, center, size in FURNITURE[station]:
            turned = kind == "box" and abs(math.sin(STATIONS[station]["goal"][2])) > 0.7
            size = grown(kind, size, FURNITURE_MARGIN)
            items.append(shape(name + "_guard", kind, to_base(station, center, *where), (size[1], size[0], size[2]) if turned else size, yaw=where[1]))
        self.arm.apply(world=items)
        return [item.id for item in items]

    def remove(self, names):
        self.arm.apply(world=[CollisionObject(id=name, operation=CollisionObject.REMOVE) for name in names])

    # --- Where is the cup? ----------------------------------------------
    def choose_arm(self, station, cup):
        """The arm that picks that cup, and the side offset to stand at when docking. This lesson decides from the coordinate table (layout.py). Lesson 48 decides from the position seen by the camera."""
        return arm_and_aim(station, cup)

    def cup_position(self, station, cup, where):
        """Cup position (ahead, left, height relative to the robot). This lesson computes it from the coordinate table and the values reported by docking (where). Lesson 48 gets it from the camera."""
        return to_base(station, CUPS[cup], *where)

    # --- Pick · place ---------------------------------------------------
    def pick(self, station, cup, where):
        """From the docked position, picks the cup and goes to the carry pose. The cup position is computed with where = (side, turn) reported by docking.

        Before moving the arm, checks backward from the end (the carry pose): carry position → up and back → above the cup → cup → pre-grasp position.
        If all these lines connect, the arm configuration at their end is used as the pre-grasp pose. Starting there, the arm can return to the carry pose by the same path after picking.
        """
        x, y, z = self.cup_position(station, cup, where)
        side, _ = self.choose_arm(station, cup)
        tip_z, lift = z + GRASP["z_offset"], z + GRASP["z_offset"] + GRASP["lift_z"]
        back = max(x + GRASP["retreat_x"], CARRY_TIP[0] + 0.03)                       # do not go closer to the body than the carry position
        carry = (CARRY_TIP[0], CARRY_TIP[1] if side == "left" else -CARRY_TIP[1], CARRY_TIP[2])
        print(f"            {cup}: robot frame ahead {x:.3f} · left {y:+.3f} · height {z:.3f} m  →  {'left arm' if side == 'left' else 'right arm'}", flush=True)
        names = self.add_furniture(station, where, [shape(cup, "cylinder", (x, y, z), (CUP_DIAMETER / 2, CUP_HEIGHT))])
        self.arm.grip(side, GRASP["open"])
        # 1. Backward check: starting from the arm configuration of the carry pose, can it go straight to the pre-grasp position (plan only)
        way_back = [(back, y, lift), (x, y, lift), (x, y, tip_z), (x + GRASP["pre_offset_x"], y, tip_z)]
        fraction, joint_names, path = self.plan_line(side, way_back, start=self.joints(side, "carry"))
        if fraction < 0.999:
            raise ArmError(f"Pre-pick check: no straight line from the carry pose to the cup ({fraction * 100:.0f} %, {self.why_cut(side, way_back, self.joints(side, 'carry'))})")
        print(f"            Pre-pick check: carry pose ↔ cup ↔ pre-grasp position connect in straight lines. Going to the arm configuration at that end", flush=True)
        # 2. Go to that arm configuration, then pick and return along the path it came by
        guard = self.add_guard(station, where)                                         # during this motion furniture is reported grown by 1 cm
        self.arm_to_joints(side, dict(zip(joint_names, path[-1])))
        self.remove(guard)
        self.check_base("At the pre-grasp position")
        self.straight(side, x, y, tip_z, "Approach")
        position, _, _ = self.arm.grip(side, GRASP["close"])
        if not GRASP["close_min"] <= position <= GRASP["close_max"]:
            self.arm.grip(side, GRASP["open"])
            raise ArmError(f"Could not grip the cup: fingers stopped at {position * 1000:.1f} mm")
        print(f"            Gripped: fingers stopped at {position * 1000:.1f} mm. Told the robot about {CUP_MASS:g} kg", flush=True)
        self.arm.tell_payload(side, CUP_MASS)
        self.arm.attach(side, cup)
        self.holding = (side, cup)
        self.straight(side, x, y, lift, "Lift")
        self.straight(side, back, y, lift, "Pull back")
        self.straight(side, *carry, "Pull to the carry position")                               # a straight line keeps the hand orientation, so the cup stays upright
        self.arm.settle(0.5)
        off = max(abs(self.arm.measured.get(name, 9.0) - value) for name, value in self.joints(side, "carry").items())
        print(f"            At the carry position: arm configuration differs from the carry pose by {math.degrees(off):.1f}° at the largest joint", flush=True)
        self.arm_to(side, "carry")
        self.check_base("After picking")
        self.remove(names)
        return side

    def place(self, station, where, side=None):
        """From the docked position, puts the cup down straight in front of the holding arm and goes to the travel pose. where = (side, turn) reported by docking."""
        side = side or (self.holding[0] if self.holding else "left")
        x, y, z = to_base(station, slot(station, side), *where)
        tip_z = z + PLACE["drop_z"] + GRASP["z_offset"]
        print(f"            Place position: robot frame ahead {x:.3f} · left {y:+.3f} · height of the cup center {z:.3f} m", flush=True)
        names = self.add_furniture(station, where)
        # Goes back along the picking path: carry position → up and back → above the place position → down. All straight lines, so the hand orientation is kept and the cup stays upright
        self.arm_to(side, "carry")
        back = max(x + GRASP["retreat_x"], CARRY_TIP[0] + 0.03)
        self.straight(side, back, y, tip_z + GRASP["lift_z"], "To behind the place position")
        self.straight(side, x, y, tip_z + GRASP["lift_z"], "To above the place position")
        self.check_base("Before putting down")
        self.lower(side, x, y, tip_z)
        self.arm.grip(side, GRASP["open"])
        if self.holding:
            self.arm.attach(side, self.holding[1], attach=False)
            self.remove([self.holding[1]])
        self.arm.tell_payload(side, 0.0)
        print("            Placed: opened the gripper and set the weight told to the robot back to 0 kg", flush=True)
        self.holding = None
        carry_y = CARRY_TIP[1] if side == "left" else -CARRY_TIP[1]
        try:                                                                          # pull the hand back and go to the carry position
            self.straight(side, back, y, tip_z, "Pull the hand out")
            self.straight(side, CARRY_TIP[0], carry_y, CARRY_TIP[2], "To the carry position")
        except ArmError as error:                                                     # the cup is already placed. If the straight line fails, go back by planning
            print(f"            {error}: going straight to the travel pose", flush=True)
        self.arm_to(side, "transport")
        self.remove(names)
        return side

    # --- Linking the modes ----------------------------------------------
    def leave(self, side, pose):
        """Leaves the docked position. If the arm is not in the given pose, the base does not move."""
        if not self.arm_at(side, pose):
            raise ArmError(f"The {side} arm is not in the {pose} pose: not moving the base")
        self.base.undock()

    def run(self, cup, source, target, use_dock=True):
        base = self.base
        self.mode("ARM", "Both arms to the travel pose (transport)")
        for side in ("left", "right"):
            self.arm_to(side, "transport")
        # 1. Go to the drink station, dock, pick
        arm, aim = self.choose_arm(source, cup)
        if aim:
            print(f"            {cup} is where the {'left arm' if arm == 'left' else 'right arm'} cannot reach straight when standing on the axis: docking off to the side, where the axis is {aim * 100:+.0f} cm to the left", flush=True)
        if use_dock:
            _, (_, *where) = base.go_and_dock(source, aim=aim, tolerance=ARM_TOLERANCE)       # values handed over by docking: (side, turn)
        else:
            base.navigate(source)
            base.set_mode("SETTLE", "No docking: only checking that it has stopped")
            base.wait_still()
            # Docking gives no values, so just assume the arrival spot is 0.585 m behind the docked position and drive that far by odometry
            base.set_mode("BLIND", f"Driving straight by odometry toward the {STATIONS[source]['label']} without looking at the markers")
            ideal, goal = docked_pose(source), STATIONS[source]["goal"]
            base.drive(math.hypot(ideal[0] - goal[0], ideal[1] - goal[1]), DOCK["blind_speed"])
            base.wait_still()
            where = (0.0, 0.0)
        forward, left, yaw = base.score(source)
        print(f"            Score (ground truth): standing position is off by {forward * 1000:+.1f} mm front-back · {left * 1000:+.1f} mm left-right · {math.degrees(yaw):+.2f}° in heading", flush=True)
        self.mode("ARM", f"Base is standing still. Picking {cup}")
        self.mark_base()
        side = self.pick(source, cup, where)
        self.leave(side, "carry")
        # 2. Go to the consultation table, dock, place
        _, (_, *where) = base.go_and_dock(target, tolerance=ARM_TOLERANCE)
        forward, left, yaw = base.score(target)
        print(f"            Score (ground truth): standing position is off by {forward * 1000:+.1f} mm front-back · {left * 1000:+.1f} mm left-right · {math.degrees(yaw):+.2f}° in heading", flush=True)
        self.mode("ARM", f"Base is standing still. Placing {cup} straight in front of the {'left arm' if side == 'left' else 'right arm'}")
        self.mark_base()
        self.place(target, where)
        self.stood = None
        self.leave(side, "transport")
        # 3. Back to the start position
        base.navigate("home")
        self.mode("IDLE", "Mission done")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cup", choices=list(CUPS), default="cup_pink")
    parser.add_argument("--from", dest="source", default="drinks", choices=["drinks"])
    parser.add_argument("--to", dest="target", default="consult_1", choices=["consult_1", "consult_2"])
    parser.add_argument("--arm", choices=["left", "right"], default="left", help="with --only place: the arm that does the place motion")
    parser.add_argument("--only", choices=["pick", "place"], help="arm motion only, from the docked position")
    parser.add_argument("--side-offset", type=float, default=0.0, help="with --only: side distance assumed to be reported by docking [m]")
    parser.add_argument("--no-dock", action="store_true", help="for comparison: pick at the drink station without docking")
    parser.add_argument("--ignore-people", action="store_true", help="for comparison: do not tell MoveIt about the person models next to the drink station")
    parser.add_argument("--save", metavar="JSON", help="save the mode log")
    args = parser.parse_args()

    rclpy.init()
    mission = Mission()
    mission.ignore_people = args.ignore_people
    base = mission.base
    base.wait_for(lambda: base.odom_msg is not None and base.truth_msg is not None, 60.0, "/odom · /ground_truth (simulator)")
    try:
        if args.only == "pick":
            mission.mode("ARM", f"Picking {args.cup}")
            mission.mark_base()
            mission.pick(args.source, args.cup, (args.side_offset, 0.0))
            mission.mode("IDLE", "Picked, in the carry pose")
        elif args.only == "place":
            mission.mode("ARM", "Place motion")
            mission.mark_base()
            mission.place(args.target, (args.side_offset, 0.0), args.arm)
            mission.mode("IDLE", "Placed, in the travel pose")
        else:
            base.ready()
            mission.run(args.cup, args.source, args.target, use_dock=not args.no_dock)
    except (DockError, ArmError) as error:
        if base.mode != "FAILED":
            mission.mode("FAILED", str(error))
        base.halt()
    if args.save:
        base.save(args.save)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
