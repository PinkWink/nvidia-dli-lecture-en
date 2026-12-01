"""Lesson 48: Finds the cup with the head camera instead of reading its position from the coordinate table, then picks and carries it. This is the Lesson 46 mission with "looking (LOOK)" added.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    python3 48_pl2m_find_pick/find_pick.py                                  # find the pink cup, drink station → consultation table 1
    python3 48_pl2m_find_pick/find_pick.py --cup cup_yellow --to consult_2  # the yellow cup to consultation table 2
    python3 48_pl2m_find_pick/find_pick.py --only look                      # only print the cups visible from where the robot stands
    python3 48_pl2m_find_pick/find_pick.py --only pick                      # only find and pick from the docked position at the drink station (simulator with --start drinks --docked)
    python3 48_pl2m_find_pick/find_pick.py --save run.json                  # save the mode log

The cup detector node (cup_detector.py from Lesson 47) must be running. This program reads only the /vision/detections that node publishes.

Order of the mode changes (★ where it differs from Lesson 46)
    ARM      both arms to the travel pose
    NAV2     to the front of the drink station
  ★ LOOK     stand and look at the markers and the cup   (finds the cup in 5 images taken after stopping)  → decides the picking arm and the side offset. Gives up here if the cup is out of reach
    SETTLE → SEARCH → (ALIGN) → SERVO → BLIND → DOCKED      the docking of Lesson 45
  ★ LOOK     look again from the docked position         (5 images)  → the cup position (robot frame). Other cups are reported to MoveIt as objects to avoid
    ARM      pick the cup and go to the carry pose
    UNDOCK → NAV2 to the front of the consultation table → SETTLE → … → DOCKED
  ★ LOOK     check that the place position is empty
    ARM      put the cup down and go to the travel pose
    UNDOCK → NAV2 to the start position → IDLE

What is handed over between modes (what differs from Lesson 46)
    LOOK → docking   the side offset (aim). Computed from the cup position just seen, not from the coordinate table
    LOOK → ARM       the cup position (ahead, left, height in the robot frame). The values docking reports (side, turn) are used only to compute the furniture positions
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
from warehouse_interfaces.msg import Detection3DArray

HERE = os.path.dirname(os.path.abspath(__file__))
for folder in ("42_pl2m_moveit", "43_pl2m_pick", "44_pl2m_nav", "45_pl2m_dock", "46_pl2m_mission"):
    sys.path.insert(0, os.path.join(HERE, "..", folder))
import dock
from booth import STATIONS
from dock import DockError, station_geometry
from layout import CUP_DIAMETER, CUP_HEIGHT, CUPS, people_near, slot, to_base
from markers import DOCK, station_markers
from mission import ARM_TOLERANCE, ArmError, Mission, shape

dock.LABELS["LOOK"] = "find cups"
LOOK_FRAMES = 5                    # uses the average of this many images taken after stopping
MIN_SCORE = 0.7                    # a cup with a lower score is not picked. It may be occluded by another cup (Lesson 47)
HEIGHT_TOLERANCE = 0.015           # not picked if the cup height differs from "a cup standing on the tabletop" by more than this [m]. An occluded cup came out 3.4 cm high
# The reach of the arms. Measured: positions where picking from the docked position connects to the carry pose in straight lines (Lesson 48, section 3)
REACH_DEPTH = (0.05, 0.12)         # the cup center is this far in from the table front (the marker face) [m]
REACH_SIDE = (0.08, 0.24)          # the cup is this far from the robot center toward the picking arm [m]. Measured 0.06 ~ 0.26, minus the 2 cm docking error
MAX_STEP = 0.12                    # limit of the side offset [m]. Lesson 45 tried up to 12 cm. Beyond that the markers leave the image during the approach
BODY_HALF, PERSON_GAP = 0.25, 0.06  # half the base width, the gap to leave to a person beside the robot when standing off to the side [m]
HEAD_CAMERA = (0.06, 0.0)          # position of the head camera (ahead, left in the robot frame) [m]. head_camera_link in the URDF
FAR_SLACK = 0.02                   # depth measured from over 1 m away is off by about 1 cm (the distance to the marker face is wrong by that much). From afar, allow this much slack


def step_range(station):
    """The range of side offsets possible when docking (min, max of aim). With aim > 0 the robot stands to the right of the axis.

    The sideways move uses odometry only, so it cannot avoid a person standing beside the robot. Toward a person, it moves only as far as the gap allows.
    """
    room = {"left": MAX_STEP, "right": MAX_STEP}
    for _, kind, center, size in people_near(station):
        ahead, left, _ = to_base(station, center)
        if kind == "cylinder" and -0.4 < ahead < 0.45:                                # only those beside the docked base
            side = "left" if left > 0 else "right"
            room[side] = min(room[side], max(0.0, abs(left) - size[0] - BODY_HALF - PERSON_GAP))
    return -room["left"], room["right"]


def arm_and_aim(station, left, depth):
    """For a cup left to the left of the station axis and depth in from the table front: (picking arm, side offset aim).

    After docking the cup is left + aim to the left of the robot center. Among the aims that bring this into that arm's range (REACH_SIDE), picks the smallest move.
    """
    if not REACH_DEPTH[0] - FAR_SLACK <= depth <= REACH_DEPTH[1] + FAR_SLACK:        # only clear misses are rejected here. Borderline ones are sorted out by the pre-pick check after docking
        raise ArmError(f"The cup is {depth * 100:.1f} cm in from the table front: the arms reach {REACH_DEPTH[0] * 100:.0f} ~ {REACH_DEPTH[1] * 100:.0f} cm")
    low, high = step_range(station)
    choices = []
    for arm, sign in (("left", 1.0), ("right", -1.0)):
        toward = sign * left                                                          # distance of the cup toward that arm when standing on the axis
        aim = sign * min(max(toward, REACH_SIDE[0]), REACH_SIDE[1]) - left
        if low - 1e-6 <= aim <= high + 1e-6:
            choices.append((abs(aim), arm, aim))
    if not choices:
        raise ArmError(f"The cup is {left * 100:+.1f} cm to the left of the axis: within the possible side offsets ({low * 100:+.0f} ~ {high * 100:+.0f} cm) neither arm reaches it")
    _, arm, aim = min(choices)
    return arm, (0.0 if abs(aim) < 0.005 else aim)


class FindPick(Mission):
    """Of the Lesson 46 mission (Mission), only the two places that decide the cup position are switched to the camera: choose_arm · cup_position."""

    def __init__(self):
        super().__init__()
        self.frames = []                     # the /vision/detections received
        self.plan = None                     # (arm, aim) decided by LOOK
        self.target = None                   # the cup position seen after docking (robot frame)
        self.others = []                     # other cups on the same table: shapes to report to MoveIt
        self.base.create_subscription(Detection3DArray, "/vision/detections", self.frames.append, 10)

    # --- Looking --------------------------------------------------------
    def look(self, timeout=8.0):
        """Standing still, collects the cups from LOOK_FRAMES images taken from now on: {name: (mean position [ahead, left, height], mean score)}.

        Call it after the robot has stopped. Positions from images taken while moving are not in the current robot frame.
        """
        base = self.base
        since, end = base.now(), base.now() + timeout
        self.frames.clear()
        fresh = []
        while len(fresh) < LOOK_FRAMES and base.now() < end:
            base.spin(0.05)
            fresh = [m for m in self.frames if m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 >= since]
        if not fresh:
            raise ArmError("/vision/detections is not arriving: check that the cup detector node (cup_detector.py) is running")
        seen = {}
        for message in fresh:
            for item in message.detections:
                if item.has_position:
                    seen.setdefault(item.label, []).append((item.position.point.x, item.position.point.y, item.position.point.z, item.score))
        return {label: (np.mean(rows, axis=0)[:3], float(np.mean(rows, axis=0)[3])) for label, rows in seen.items() if len(rows) > len(fresh) / 2}

    def checked(self, seen, cup, top):
        """The position of cup among what was seen. Gives up if it is not visible, the score is low, or the height differs from a cup standing on the tabletop."""
        if cup not in seen:
            raise ArmError(f"{cup} is not visible (visible: {', '.join(sorted(seen)) or 'none'})")
        position, score = seen[cup]
        off = position[2] - (top + CUP_HEIGHT / 2.0)
        if score < MIN_SCORE or abs(off) > HEIGHT_TOLERANCE:
            raise ArmError(f"The position of {cup} cannot be trusted: score {score:.2f} (limit {MIN_SCORE}), height {off * 1000:+.0f} mm from a cup standing on the tabletop (limit ±{HEIGHT_TOLERANCE * 1000:.0f} mm). It may be occluded")
        return position, score

    def look_from_afar(self, station, cup):
        """From where Nav2 arrived: the markers give where I stand, the head camera gives the cup → where the cup is on the station (left of the axis, in from the front)."""
        base, offsets = self.base, station_markers(station)
        base.wait_still()
        along, side, turn = station_geometry(base.find_markers(offsets), offsets)       # to the marker face, axis to the left, angle to turn (Lesson 45)
        (x, y, _), score = self.checked(self.look(), cup, STATIONS[station]["top"])
        ahead, left = x * math.cos(turn) + y * math.sin(turn), -x * math.sin(turn) + y * math.cos(turn)     # rotated to be parallel to the axis
        left, depth = left - side, ahead - along
        print(f"            {cup}: score {score:.2f}, robot frame ahead {x:.3f} · left {y:+.3f} m.  Where I stand: {along:.3f} m to the face · axis {side:+.3f} m to the left · skewed {math.degrees(turn):+.1f}°", flush=True)
        print(f"            → The cup is {left * 100:+.1f} cm to the left of the axis, {depth * 100:.1f} cm in from the table front", flush=True)
        return left, depth

    def untangle(self, seen, cup, top):
        """Fixes the position of another cup that overlaps the cup to pick. Cups cannot overlap, so if they appear to, one of them is wrong.

        The cup to pick has passed checked. The overlapping one is treated as occluded behind it and pushed back along the camera ray until they no longer overlap. Its height is set on the tabletop.
        """
        (tx, ty, _), _ = seen[cup]
        fixed = {}
        for name, (position, score) in seen.items():
            x, y, z = (float(v) for v in position)
            gap = math.hypot(x - tx, y - ty)
            if name != cup and gap < CUP_DIAMETER + 0.005:
                ux, uy = x - HEAD_CAMERA[0], y - HEAD_CAMERA[1]
                far = math.hypot(ux, uy)
                ux, uy = ux / far, uy / far                                           # direction from the camera to that cup
                bx, by = HEAD_CAMERA[0] - tx, HEAD_CAMERA[1] - ty
                along = bx * ux + by * uy                                             # the far point on that line that is CUP_DIAMETER + 5 mm from the cup to pick
                reach = -along + math.sqrt(max(0.0, along * along - (bx * bx + by * by) + (CUP_DIAMETER + 0.005) ** 2))
                x, y, z = HEAD_CAMERA[0] + reach * ux, HEAD_CAMERA[1] + reach * uy, top + CUP_HEIGHT / 2.0
                print(f"            The position of {name} appears to overlap {cup} (centers {gap * 100:.1f} cm apart, score {score:.2f}): treated as occluded behind it and reported {(reach - far) * 100:.1f} cm farther back", flush=True)
            fixed[name] = (x, y, z)
        return fixed

    # --- The two places of Lesson 46 that change -------------------------
    def choose_arm(self, station, cup):
        return self.plan

    def cup_position(self, station, cup, where):
        return tuple(float(v) for v in self.target)

    def add_furniture(self, station, where, more=()):
        """Besides the furniture · people, also adds the other cups seen on the same table as objects to avoid."""
        names = super().add_furniture(station, where, list(more) + self.others)
        return names + [item.id for item in self.others]

    def look_docked(self, station, cup):
        """Looks again from the docked position: the position of the cup to pick (self.target) and the other cups (self.others)."""
        seen = self.look()
        self.target, score = self.checked(seen, cup, STATIONS[station]["top"])
        x, y, z = self.target
        places = self.untangle(seen, cup, STATIONS[station]["top"])
        self.others = [shape(name, "cylinder", place, (CUP_DIAMETER / 2, CUP_HEIGHT)) for name, place in places.items() if name != cup and name in CUPS]
        print(f"            {cup}: score {score:.2f}, robot frame ahead {x:.3f} · left {y:+.3f} · height {z:.3f} m.  Reported {len(self.others)} other cup(s) as objects to avoid", flush=True)
        if self.plan is None:                                                          # when started from the docked position (--only pick): the arm on the cup's side
            self.plan = ("left" if y > 0 else "right", 0.0)
        toward = y if self.plan[0] == "left" else -y
        if not REACH_SIDE[0] - 0.02 <= toward <= REACH_SIDE[1] + 0.02 or not REACH_DEPTH[0] - 0.005 <= x - DOCK["target_dx"] <= REACH_DEPTH[1] + 0.005:
            print(f"            (May be outside the reach of the arm: {toward * 100:.1f} cm toward the arm, {(x - DOCK['target_dx']) * 100:.1f} cm from the front. The pre-pick check sorts it out)", flush=True)

    def slot_is_free(self, station, where, side):
        """Checks whether a cup is already at the place position. The cup in the hand is also seen, but it is far from the place position."""
        x, y, _ = to_base(station, slot(station, side), *where)
        for name, (position, _) in self.look().items():
            if math.hypot(position[0] - x, position[1] - y) < CUP_DIAMETER + 0.03:
                raise ArmError(f"{name} is at the place position ({math.hypot(position[0] - x, position[1] - y) * 100:.1f} cm from it): not putting the cup down")
        print("            The place position is empty", flush=True)

    # --- Linking the modes ----------------------------------------------
    def run(self, cup, source, target, tries=2):
        base = self.base
        self.mode("ARM", "Both arms to the travel pose (transport)")
        for side in ("left", "right"):
            self.arm_to(side, "transport")
        # 1. Go to the front of the drink station, look, decide where to stand and dock
        for attempt in range(1, tries + 1):
            base.navigate(source)
            self.mode("LOOK", f"Standing, looking at the markers and {cup}")
            left, depth = self.look_from_afar(source, cup)
            self.plan = arm_and_aim(source, left, depth)
            arm, aim = self.plan
            print(f"            → Picking with the {'left arm' if arm == 'left' else 'right arm'}. " + (f"Docking off to the side, where the axis is {aim * 100:+.0f} cm to the left" if aim else "Docking on the axis"), flush=True)
            try:
                _, *where = base.dock(source, aim=aim, tolerance=ARM_TOLERANCE)       # what docking hands over: (side, turn)
                break
            except DockError as error:                                                # same as go_and_dock of Lesson 45: back away and try once more
                base.halt()
                self.mode("FAILED", f"{error} (try {attempt}/{tries})")
                if attempt == tries:
                    raise
                base.drive(-0.3)
        forward, side_error, yaw = base.score(source)
        print(f"            Score (ground truth): standing position is off by {forward * 1000:+.1f} mm front-back · {side_error * 1000:+.1f} mm left-right · {math.degrees(yaw):+.2f}° in heading", flush=True)
        # 2. Look again from the docked position and pick
        self.mode("LOOK", "Looking again from the docked position")
        self.look_docked(source, cup)
        self.mode("ARM", f"Base is standing still. Picking {cup}")
        self.mark_base()
        side = self.pick(source, cup, where)
        self.others = []
        self.leave(side, "carry")
        # 3. Go to the consultation table and dock, look at the place position and place
        _, (_, *where) = base.go_and_dock(target, tolerance=ARM_TOLERANCE)
        forward, side_error, yaw = base.score(target)
        print(f"            Score (ground truth): standing position is off by {forward * 1000:+.1f} mm front-back · {side_error * 1000:+.1f} mm left-right · {math.degrees(yaw):+.2f}° in heading", flush=True)
        self.mode("LOOK", "Checking that the place position is empty")
        self.slot_is_free(target, where, side)
        self.mode("ARM", f"Base is standing still. Placing {cup} straight in front of the {'left arm' if side == 'left' else 'right arm'}")
        self.mark_base()
        self.place(target, where)
        self.stood = None
        self.leave(side, "transport")
        # 4. Back to the start position
        base.navigate("home")
        self.mode("IDLE", "Mission done")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cup", choices=list(CUPS), default="cup_pink")
    parser.add_argument("--from", dest="source", default="drinks", choices=["drinks"])
    parser.add_argument("--to", dest="target", default="consult_1", choices=["consult_1", "consult_2"])
    parser.add_argument("--only", choices=["look", "pick"], help="look: only print the visible cups, pick: only find and pick from the docked position")
    parser.add_argument("--save", metavar="JSON", help="save the mode log")
    args = parser.parse_args()

    rclpy.init()
    mission = FindPick()
    base = mission.base
    base.wait_for(lambda: base.odom_msg is not None and base.truth_msg is not None, 60.0, "/odom · /ground_truth (simulator)")
    try:
        if args.only == "look":
            for name, (position, score) in sorted(mission.look().items()):
                print(f"{name:<11} score {score:.2f}  robot frame ahead {position[0]:.3f} · left {position[1]:+.3f} · height {position[2]:.3f} m", flush=True)
        elif args.only == "pick":
            mission.mode("LOOK", "Looking from the docked position")
            mission.look_docked(args.source, args.cup)
            mission.mode("ARM", f"Picking {args.cup}")
            mission.mark_base()
            mission.pick(args.source, args.cup, (0.0, 0.0))
            mission.mode("IDLE", "Picked, in the carry pose")
        else:
            base.ready()
            mission.run(args.cup, args.source, args.target)
    except (DockError, ArmError) as error:
        if base.mode != "FAILED":
            mission.mode("FAILED", str(error))
        base.halt()
    if args.save:
        base.save(args.save)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
