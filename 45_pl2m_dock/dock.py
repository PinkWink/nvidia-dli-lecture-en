"""Lesson 45: Stops precisely at a station by switching between Nav2 mode and docking mode.

    python3 45_pl2m_dock/dock.py drinks                  # dock at the drink station from the current position (when the simulator was started with --start drinks)
    python3 45_pl2m_dock/dock.py drinks --nav            # go to the front of the drink station with Nav2, then dock
    python3 45_pl2m_dock/dock.py drinks --nav --undock   # after docking, back away and return to Nav2 mode
    python3 45_pl2m_dock/dock.py --tour 2                # two laps of the three stations: Nav2 → docking → backing away, errors as a table
    python3 45_pl2m_dock/dock.py --tour 2 --strict-nav   # for comparison: wait until Nav2 says it has arrived
    python3 45_pl2m_dock/dock.py drinks --aim 0.05       # stand where the axis is 5 cm to the robot's left (standing aside 5 cm to the right)
    python3 45_pl2m_dock/dock.py drinks --no-align       # for comparison: no sideways move even when off to the side
    python3 45_pl2m_dock/dock.py drinks --single         # for comparison: dock by one marker only
    python3 45_pl2m_dock/dock.py drinks --visual-end 0.45  # for comparison: try to go to 0.45 m by the markers (where are the markers lost?)
    python3 45_pl2m_dock/dock.py drinks --save run.json  # save the record of modes and measured values
    python3 45_pl2m_dock/dock.py drinks --measure 100    # measure 100 images without moving, to compare two markers with one

Mode (only one is on at a time)                          What it moves by                Who publishes /cmd_vel
    NAV2     to the front of the station with Nav2       map + lidar (AMCL)              Nav2
    SETTLE   check that it has stopped                   odometry speed                  this program (0 only)
    SEARCH   find the two markers                        camera                          this program
    ALIGN    sideways move if far off to the side        odometry                        this program
    SERVO    approach by the markers                     camera (two markers)            this program
    BLIND    straight after the markers leave the image  odometry                        this program
    DOCKED   docking done. The base stands and the arm works                             nobody (0 is published)
    UNDOCK   back away                                   odometry                        this program

The docking procedure and values follow the original warehouse_skills/nav_client.py · pick_place_server.py.
"""
import argparse
import collections
import json
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from warehouse_interfaces.msg import ArucoMarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "44_pl2m_nav"))
from booth import STATIONS, angle_difference
from go_to import Base, yaw_of
from markers import DOCK, docked_pose, station_markers

LABELS = {"NAV2": "Nav2 driving", "SETTLE": "stop check", "SEARCH": "marker search", "ALIGN": "sideways move", "SERVO": "approach by markers",
          "BLIND": "straight by odometry", "DOCKED": "docked", "UNDOCK": "backing away", "IDLE": "waiting", "FAILED": "failed"}
STILL_LINEAR, STILL_ANGULAR, STILL_TIME = 0.005, 0.01, 0.5      # speeds [m/s] · [rad/s] counted as stopped, and how long that state must last [s]
AIM_TOLERANCE = 0.02                                           # when standing aside (aim), move sideways if off by more than 2 cm: the side error hardly shrinks while approaching by the markers
NEAR = (0.25, 5.0)                                             # if Nav2 makes no progress for 5 s within 25 cm of the goal, count it as arrived: the range docking can accept


class DockError(Exception):
    """Why docking cannot continue."""


def station_geometry(fixes, offsets):
    """Where the markers were seen (robot frame) → relation of the station and the robot (along, side, turn).

    fixes    {id: (forward [m], left [m], normal direction [rad])}: the marker center and the side the marker faces
    offsets  {id: distance off to the side from the station axis [m]}
    along    distance from the robot to the marker face (perpendicular to the face)
    side     how far the station axis is to the robot's left (+ means the robot is to the right of the axis)
    turn     angle the robot must turn to be parallel to the axis (+ means to the left)
    With two markers the direction comes from the line joining the two centers. With one, that marker's normal is used (it shakes a lot in a small image).
    """
    seen = sorted((marker for marker in offsets if marker in fixes), key=lambda marker: offsets[marker])
    if not seen:
        raise DockError("No marker is visible")
    if len(seen) >= 2:
        a, b = seen[0], seen[-1]
        ux, uy = fixes[b][0] - fixes[a][0], fixes[b][1] - fixes[a][1]              # right marker → left marker
        length = math.hypot(ux, uy)
        ux, uy = ux / length, uy / length
        scale = length / (offsets[b] - offsets[a])                                 # measured spacing ÷ real spacing (should be close to 1)
        ox, oy = fixes[a][0] - ux * offsets[a] * scale, fixes[a][1] - uy * offsets[a] * scale   # the point where the axis meets the marker face
    else:
        a = seen[0]
        normal = fixes[a][2]
        ux, uy = math.sin(normal), -math.cos(normal)
        ox, oy = fixes[a][0] - ux * offsets[a], fixes[a][1] - uy * offsets[a]
    nx, ny = -uy, ux                                                               # normal of the marker face (pointing toward the robot)
    return -(ox * nx + oy * ny), ox * ux + oy * uy, -math.atan2(ny, -nx)


class Docker(Base):
    """Stands the base at a station, switching modes one at a time."""

    def __init__(self, name="dock"):
        super().__init__(name)
        self.mode, self.history, self.samples = "IDLE", [], []
        self.mode_pub = self.create_publisher(String, "/mode", 10)
        self.markers = None
        self.poses = collections.deque(maxlen=400)        # (time, x, y, heading) : used to find the odometry at the moment an image was captured
        self.pending, self.foreign = collections.deque(maxlen=200), 0     # the /cmd_vel I published that have not come back yet, and the count published by others
        self.create_subscription(ArucoMarkerArray, "/vision/markers", self._on_markers, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 50)
        self.nav_goals = []                               # status of the goals Nav2 received (the action server reports them)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_sub = self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                                   lambda msg: setattr(self, "nav_goals", [goal.status for goal in msg.status_list]), latched)
        self.options = {"align": True, "settle": True, "single": False}

    # --- Listening ------------------------------------------------------
    def _on_odom(self, msg):
        super()._on_odom(msg)
        self.poses.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_of(msg.pose.pose.orientation)))

    def _on_markers(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        near = min(self.poses, key=lambda pose: abs(pose[0] - stamp)) if self.poses else None     # odometry at the moment of capture
        self.markers = (stamp, {m.id: (m.pose.position.x, m.pose.position.y, m.normal_yaw) for m in msg.markers}, near)

    def _on_cmd(self, msg):
        """Listens to /cmd_vel. A non-zero command that I did not publish means another node is moving the robot."""
        value = (msg.linear.x, msg.angular.z)
        if value == (0.0, 0.0):
            return
        if value in self.pending:
            self.pending.remove(value)
        else:
            self.foreign += 1

    # --- Modes ----------------------------------------------------------
    def set_mode(self, mode, why=""):
        """Changes the mode. Records when and why it changed and announces it on /mode."""
        self.spin()
        now = self.now()
        print(f"[{now:8.1f}s] {self.mode:<6} → {mode:<6} ({LABELS[mode]})  {why}", flush=True)
        self.history.append({"time": round(now, 2), "from": self.mode, "mode": mode, "why": why, "truth": [round(v, 4) for v in self.truth()]})
        self.mode = mode
        self.mode_pub.publish(String(data=mode))

    def note(self, **values):
        """One record line for the graphs: current mode · time · ground truth and measured values."""
        truth = self.truth()
        self.samples.append({"time": round(self.now(), 3), "mode": self.mode, "truth": [round(v, 4) for v in truth],
                             **{key: round(value, 4) for key, value in values.items()}})

    # --- /cmd_vel -------------------------------------------------------
    def command(self, linear, angular):
        """This program publishes /cmd_vel. Not called in Nav2 mode."""
        if self.mode == "NAV2":
            raise DockError("This program does not publish /cmd_vel in Nav2 mode")
        self.publish(linear, angular)
        if (float(linear), float(angular)) != (0.0, 0.0):
            self.pending.append((float(linear), float(angular)))

    def halt(self):
        for _ in range(3):
            self.command(0.0, 0.0)
            self.spin(0.05)

    def nav_busy(self, wait=2.0):
        """Does Nav2 still have an unfinished goal? The status of a goal that just finished may come late, so wait up to wait seconds."""
        if not self.nav.wait_for_server(timeout_sec=wait):                     # Nav2 is not running (when only trying docking)
            return False
        end = time.monotonic() + wait
        while self.status_sub.get_publisher_count() == 0 and time.monotonic() < end:
            self.spin(0.05)                                                    # a node that just started may not be connected to the status topic yet
        busy = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
        end = time.monotonic() + wait
        while True:
            self.spin(0.05)
            if not any(status in busy for status in self.nav_goals):
                return False
            if time.monotonic() > end:
                return True

    def others_moving(self):
        """How many non-zero /cmd_vel other than mine were heard (= is another node moving the robot?)."""
        self.spin()
        return self.foreign

    def wait_still(self, timeout=10.0):
        """Waits until the odometry speed stays close to 0 for 0.5 s. Returns the time taken [s]."""
        start = since = self.now()
        while self.now() - start < timeout:
            self.command(0.0, 0.0)
            self.spin(0.05)
            linear, angular = self.speed()
            if abs(linear) > STILL_LINEAR or abs(angular) > STILL_ANGULAR:
                since = self.now()
            elif self.now() - since >= STILL_TIME:
                return self.now() - start
        raise DockError("The robot does not stop")

    # --- Moving by odometry ---------------------------------------------
    def turn(self, angle, speed=0.25):
        """Turns in place by angle [rad] (+ left). The angle turned is measured by odometry."""
        begin, sign = self.odom()[2], 1.0 if angle >= 0 else -1.0
        deadline, done = self.now() + abs(angle) / speed + 3.0, 0.0
        while self.now() < deadline:
            done = angle_difference(self.odom()[2], begin)
            if sign * done >= abs(angle) - 0.01:
                break
            self.command(0.0, sign * speed)
            self.note()
            self.spin(0.05)
        self.halt()
        return done

    def drive(self, distance, speed=0.08):
        """Drives straight by distance [m] (- means backward). The distance driven is measured by odometry."""
        if abs(distance) < 0.005:
            return 0.0
        x0, y0, _ = self.odom()
        sign, deadline, travelled = 1.0 if distance >= 0 else -1.0, self.now() + abs(distance) / speed + 5.0, 0.0
        while self.now() < deadline:
            x, y, _ = self.odom()
            travelled = math.hypot(x - x0, y - y0)
            if travelled >= abs(distance) - 0.004:
                break
            slow = abs(distance) - travelled <= 0.05                       # the last 5 cm slowly
            self.command(sign * (max(0.03, speed * 0.4) if slow else speed), 0.0)
            self.note()
            self.spin(0.05)
        self.halt()
        return sign * travelled

    def sidestep(self, lateral):
        """Moves sideways by lateral [m] (+ left): turns 90°, drives straight, and turns back 90°."""
        sign = 1.0 if lateral >= 0 else -1.0
        self.turn(sign * math.pi / 2)
        self.drive(abs(lateral))
        self.turn(-sign * math.pi / 2)

    # --- Markers --------------------------------------------------------
    def fixes(self, offsets, max_age=0.8, since=None):
        """Markers usable now {id: (forward, left, normal)}. Images older than max_age seconds or captured before since are dropped."""
        self.spin()
        if self.markers is None:
            return {}
        stamp, found, _ = self.markers
        if self.now() - stamp > max_age or (since is not None and stamp < since):
            return {}
        wanted = list(offsets)[:1] if self.options["single"] else list(offsets)
        return {marker: found[marker] for marker in wanted if marker in found}

    def find_markers(self, offsets, timeout=6.0):
        """Waits for the markers while standing. If not visible, turns left and right in place to find them. Only images captured after stopping are accepted."""
        need = 1 if self.options["single"] else 2
        since, end = self.now(), self.now() + timeout
        while self.now() < end:
            found = self.fixes(offsets, since=since)
            if len(found) >= need:
                return found
            self.spin(0.05)
        print(f"            Markers {list(offsets)} not visible: turning in place to find them", flush=True)
        for speed, seconds in ((0.25, 2.5), (-0.25, 5.0), (0.25, 2.5)):         # 36° left → 72° right → back to the center
            end = self.now() + seconds
            while self.now() < end:
                if len(self.fixes(offsets)) >= need:
                    self.wait_still()                                          # if found while turning, stop and measure again
                    return self.find_markers(offsets, timeout)
                self.command(0.0, speed)
                self.spin(0.05)
        self.halt()
        raise DockError(f"Markers {list(offsets)} not found")

    # --- Docking --------------------------------------------------------
    def dock(self, station, aim=0.0, tolerance=None):
        """Docks from the current position (in front of the station). Returns where it stands as (distance to the marker face, distance the axis is off to the left, angle to turn to be parallel to the axis).

        These three values are what docking mode hands to the next mode (arm work). The arm uses them to work out the position of an object on the table.
        aim: stand so that the axis is this far [m] to the robot's left (0 means on the axis). Used to stand aside so that an object comes within the arm's reach.
        tolerance: move sideways if off to the side by more than this. If not given, max_lateral_error of DOCK.
        """
        tolerance = DOCK["max_lateral_error"] if tolerance is None else tolerance
        offsets = station_markers(station)
        # 1. Stop check: the position must not be measured from an image captured while moving
        self.set_mode("SETTLE", "Check that Nav2 has finished and the base has stopped")
        if self.nav_busy():                                                    # nothing is published yet
            raise DockError("Nav2 has an unfinished goal: dock after Nav2 has finished")
        self.foreign = 0
        self.spin(0.5)                                                         # only listen to /cmd_vel for 0.5 s
        if self.foreign > 0:
            raise DockError(f"Another node is publishing /cmd_vel ({self.foreign} in 0.5 s)")
        if self.options["settle"]:
            waited = self.wait_still()
            print(f"            Stopped: took {waited:.1f} s", flush=True)
        self.spin()
        self.foreign = 0                                                       # from here on, docking stops if another node publishes /cmd_vel
        # 2. Find the markers → move sideways by the amount off to the side
        self.set_mode("SEARCH", f"Markers {list(offsets)}: searching")
        for attempt in range(3):
            found = self.find_markers(offsets)
            along, side, turn = station_geometry(found, offsets)
            print(f"            Markers {sorted(found)}: face at {along:.3f} m, axis to the left by {side:+.3f} m, angle to turn {math.degrees(turn):+.1f}°", flush=True)
            self.note(along=along, side=side, turn=turn)
            if abs(side - aim) <= tolerance or not self.options["align"] or attempt == 2:
                break
            where = f"Off the standing position (axis {aim * 100:+.0f} cm to the left) by" if aim else "Off the axis by"
            self.set_mode("ALIGN", f"{where} {abs(side - aim) * 100:.1f} cm (limit {tolerance * 100:.0f} cm): sideways move")
            if abs(turn) > 0.03:
                self.turn(turn)
            self.sidestep(side - aim)
            self.wait_still()
            self.set_mode("SEARCH", "Measure again after the sideways move")
        if abs(side - aim) > 2 * tolerance and self.options["align"]:
            raise DockError(f"Still off the {'standing position' if aim else 'axis'} by {abs(side - aim) * 100:.1f} cm after the sideways move")
        # 3. Approach by the markers
        self.set_mode("SERVO", f"By the markers until the face is at {DOCK['visual_end_dx']:.2f} m")
        last, last_pose, end, shown, missed, lost = None, None, self.now() + DOCK["timeout"], -1.0, 0, None
        while True:
            if self.now() > end:
                self.halt()
                raise DockError("Could not approach within the time limit")
            if self.others_moving() > 0:
                self.halt()
                raise DockError("Another node published /cmd_vel during docking")
            found = self.fixes(offsets)
            if len(found) < (1 if self.options["single"] else 2):
                if last is not None and last[0] <= DOCK["visual_end_dx"] + 0.15:   # almost there and one marker left the image: go by the last measured values
                    why = "One marker left the image"
                    break
                if lost is None:
                    lost = self.now()
                    if last is not None:
                        print(f"            Markers no longer all visible: last measured distance to the face {last[0]:.3f} m", flush=True)
                if self.now() - lost > 5.0:
                    self.halt()
                    raise DockError("Markers not all visible for 5 s" + (f" (last measured distance to the face {last[0]:.3f} m)" if last else ""))
                missed += 1                                                    # if the markers are not all visible, stand and wait for the next image
                self.command(0.0, 0.0)
                self.spin(0.1)
                continue
            lost = None
            along, side, turn = station_geometry(found, offsets)
            if last is not None and abs(side - last[1]) > 0.08:
                side = last[1]                                                 # a value that jumped once is dropped
            last, last_pose = (along, side, turn), self.markers[2]
            if along <= DOCK["visual_end_dx"]:
                why = f"Face at {along:.3f} m"
                break
            linear = min(DOCK["max_speed"], max(0.03, DOCK["gain"] * (along - DOCK["target_dx"])))
            angular = DOCK["lateral_gain"] * (side - aim) / max(along, 0.3) + DOCK["heading_gain"] * turn
            angular = max(-0.3, min(0.3, angular))
            self.command(linear, angular)
            self.note(along=along, side=side, turn=turn, linear=linear, angular=angular)
            if self.now() - shown >= 0.5:
                shown = self.now()
                print(f"            face {along:.3f} m · axis {side:+.3f} m · angle {math.degrees(turn):+5.1f}°  →  forward {linear:.2f} m/s · turn {angular:+.2f} rad/s"
                      + (f"   (times waited for markers {missed})" if missed else ""), flush=True)
            self.spin(0.1)
        self.halt()
        # 4. The last leg by odometry, without trusting the markers
        along, side, turn = last
        x, y, _ = self.odom()
        travelled = math.hypot(x - last_pose[1], y - last_pose[2]) if last_pose else 0.0     # distance already driven since that image was captured
        remaining = along - travelled - DOCK["target_dx"]
        self.set_mode("BLIND", f"{why}. Last measured: face {along:.3f} m · axis {side:+.3f} m · angle {math.degrees(turn):+.1f}°. "
                      f"Since then {travelled * 100:.1f} cm already driven, so {remaining * 100:.1f} cm goes by odometry")
        if abs(turn) > 0.02:                                   # if off by more than 1.1°, turn in place to stand parallel to the axis
            self.turn(turn)
        self.drive(remaining, DOCK["blind_speed"])
        self.wait_still()
        # 5. Values to hand over: what the robot moved since the last image (odometry) is added to the values measured then
        if last_pose:
            x, y, yaw = self.odom()
            dx, dy = x - last_pose[1], y - last_pose[2]
            ahead = dx * math.cos(last_pose[3]) + dy * math.sin(last_pose[3])        # distance moved forward · left in the robot frame at capture time
            left = -dx * math.sin(last_pose[3]) + dy * math.cos(last_pose[3])
            side = side - (-ahead * math.sin(turn) + left * math.cos(turn))        # driving while skewed from the axis (-turn) shifted it sideways by this much
            turn = turn - angle_difference(yaw, last_pose[3])                         # subtract what it turned meanwhile
        self.set_mode("DOCKED", f"Face taken as {DOCK['target_dx']:.2f} m away, axis to the left by {side:+.3f} m, angle to be parallel to the axis {math.degrees(turn):+.1f}°")
        return DOCK["target_dx"], side, turn

    def undock(self):
        """Backs away. Right in front of the table is around a blocked area in Nav2's map, so Nav2 is not called from here."""
        self.set_mode("UNDOCK", f"Back {DOCK['undock_distance']:.2f} m by odometry")
        moved = self.drive(-DOCK["undock_distance"])
        self.wait_still()
        return moved

    def navigate(self, station):
        """Nav2 mode: to the front of the station. During this, this program does not publish /cmd_vel."""
        goal = STATIONS[station]["goal"]
        label = STATIONS[station]["label"] + ("" if station == "home" else " front")
        self.set_mode("NAV2", f"{label} ({goal[0]:.2f}, {goal[1]:.2f}, {math.degrees(goal[2]):.0f}°) is the goal")
        result, seconds = self.go_to(*goal, near=NEAR if self.options.get("near", True) else None)
        truth, _, arrival, _ = self.arrival(goal)
        print(f"            Nav2: {result} ({seconds:.1f} s). Arrival error {arrival[0] * 100:.1f} cm · {math.degrees(arrival[1]):+.1f}° (scored with ground truth)", flush=True)
        if result not in ("arrived", "stopped near"):
            raise DockError(f"Nav2 did not arrive: {result}")
        if result == "stopped near":                                           # Nav2's goal was withdrawn. If the heading is far off, turn by odometry to face the station
            error = angle_difference(goal[2], self.estimate()[2])
            if abs(error) > math.radians(10.0):
                self.set_mode("ALIGN", f"Nav2 made no progress near the goal, so the goal was withdrawn. Turning {math.degrees(error):+.0f}° to fix the heading")
                self.turn(error)
                self.halt()
        return arrival

    def go_and_dock(self, station, tries=2, aim=0.0, tolerance=None):
        """Nav2 → docking. If docking fails, backs away, stands in front again with Nav2 and tries once more. aim · tolerance are passed to dock as they are."""
        for attempt in range(1, tries + 1):
            arrival = self.navigate(station)
            try:
                return arrival, self.dock(station, aim, tolerance)
            except DockError as error:
                self.halt()
                self.set_mode("FAILED", f"{error} (try {attempt}/{tries})")
                if attempt == tries:
                    raise
                self.drive(-0.3)

    def measure(self, station, count=100):
        """Measures count images while standing, to compare the values with two markers and with only one."""
        offsets = station_markers(station)
        first, seen, rows = list(offsets)[0], None, {"two-marker": [], "one-marker": []}
        while len(rows["two-marker"]) < count:
            self.spin(0.05)
            if self.markers is None or self.markers[0] == seen:
                continue
            seen, found = self.markers[0], self.markers[1]
            if all(marker in found for marker in offsets):
                rows["two-marker"].append(station_geometry(found, offsets))
                rows["one-marker"].append(station_geometry({first: found[first]}, offsets))
        forward, left, yaw = self.score(station)
        truth = (DOCK["target_dx"] - forward, -left, -yaw)
        scale = (1000.0, 1000.0, math.degrees(1.0))
        print(f"Over {count} images (standing still).  {'':<1}{'to face [mm]':>12}{'axis [mm]':>18}{'angle [°]':>18}", flush=True)
        print(f"  {'ground truth':<28}" + "".join(f"{value * k:>18.1f}" for value, k in zip(truth, scale)), flush=True)
        for label, values in rows.items():
            columns = list(zip(*values))
            mean = [sum(column) / len(column) for column in columns]
            spread = [math.sqrt(sum((v - m) ** 2 for v in column) / len(column)) for column, m in zip(columns, mean)]
            print(f"  {label}: mean ± spread   " + "".join(f"{m * k:>10.1f} ± {d * k:<5.1f}" for m, d, k in zip(mean, spread, scale)), flush=True)
        return rows

    def score(self, station):
        """Score of the docked position (ground truth): (front-back error [m], left-right error [m], heading error [rad]). + means further in · left · turned left."""
        self.spin(0.3)
        truth, ideal = self.truth(), docked_pose(station)
        dx, dy = truth[0] - ideal[0], truth[1] - ideal[1]
        cos, sin = math.cos(ideal[2]), math.sin(ideal[2])
        return dx * cos + dy * sin, -dx * sin + dy * cos, angle_difference(truth[2], ideal[2])

    def save(self, path, **more):
        with open(path, "w") as file:
            json.dump({"history": self.history, "samples": self.samples, **more}, file, ensure_ascii=False)
        print("Saved:", path, flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("station", nargs="?", choices=[name for name in STATIONS if name != "home"])
    parser.add_argument("--nav", action="store_true", help="first go to the front of the station with Nav2")
    parser.add_argument("--undock", action="store_true", help="back away after docking")
    parser.add_argument("--tour", type=int, metavar="N", help="N laps of the three stations: Nav2 → docking → backing away")
    parser.add_argument("--aim", type=float, default=0.0, metavar="M", help="stand so that the axis is M [m] to the robot's left (default 0 = on the axis). In this case it moves sideways if off by more than 2 cm")
    parser.add_argument("--no-align", action="store_true", help="for comparison: no sideways move")
    parser.add_argument("--no-settle", action="store_true", help="for comparison: do not check that it has stopped")
    parser.add_argument("--strict-nav", action="store_true", help="for comparison: wait until Nav2 says it has arrived (do not move on even if it stands near the goal)")
    parser.add_argument("--single", action="store_true", help="for comparison: use one marker only")
    parser.add_argument("--visual-end", type=float, metavar="M", help="for comparison: distance [m] at which approaching by the markers ends (default 0.80)")
    parser.add_argument("--save", metavar="JSON", help="save the record of modes and measured values")
    parser.add_argument("--measure", type=int, metavar="N", help="measure N images without moving, to compare two markers with one")
    args = parser.parse_args()
    if (args.station is None) == (args.tour is None):
        parser.error("give either a station name or --tour")

    rclpy.init()
    robot = Docker()
    robot.options = {"align": not args.no_align, "settle": not args.no_settle, "single": args.single, "near": not args.strict_nav}
    if args.visual_end is not None:
        DOCK["visual_end_dx"] = args.visual_end
    robot.wait_for(lambda: robot.odom_msg is not None and robot.truth_msg is not None, 60.0, "/odom · /ground_truth (simulator)")
    rows = []
    try:
        if args.measure:
            measured = robot.measure(args.station, args.measure)
            rows.append({"station": args.station, "measure": {key: values for key, values in measured.items()}})
        elif args.tour is None:
            before = robot.score(args.station)
            if args.nav:
                robot.ready()
                _, (_, side, turn) = robot.go_and_dock(args.station, aim=args.aim, tolerance=AIM_TOLERANCE if args.aim else None)   # on failure, stand in front again with Nav2 and try once more
            else:
                _, side, turn = robot.dock(args.station, args.aim, AIM_TOLERANCE if args.aim else None)
            forward, left, yaw = robot.score(args.station)
            print(f"Score (ground truth - docking position): front-back {forward * 1000:+.1f} mm, left-right {left * 1000:+.1f} mm, heading {math.degrees(yaw):+.2f}°", flush=True)
            print(f"     What the robot knows:               left-right {-side * 1000:+.1f} mm, heading {math.degrees(-turn):+.2f}°   "
                  f"(difference from ground truth {(-side - left) * 1000:+.1f} mm, {math.degrees(-turn - yaw):+.2f}°)"
                  + (f"   standing position is left-right {-args.aim * 1000:+.0f} mm" if args.aim else ""), flush=True)
            rows.append({"station": args.station, "before": before, "after": (forward, left, yaw), "side": side, "turn": turn})
            if args.undock:
                robot.undock()
                robot.set_mode("IDLE", "Backed away. Nav2 can now be given the next destination")
        else:
            robot.ready()
            print("Errors on arrival with Nav2 and after docking (ground truth - docking position. For Nav2 the goal is 0.585 m short front-back)", flush=True)
            for lap in range(1, args.tour + 1):
                for station in ("drinks", "consult_1", "consult_2"):
                    arrival, (_, side, turn) = robot.go_and_dock(station)
                    forward, left, yaw = robot.score(station)
                    rows.append({"lap": lap, "station": station, "nav": [arrival[0], arrival[1]], "after": [forward, left, yaw], "side": side, "turn": turn})
                    print(f"  lap {lap} {station:<10} Nav2 arrival error {arrival[0] * 100:5.1f} cm · {math.degrees(arrival[1]):+5.1f}°   →   "
                          f"after docking front-back {forward * 1000:+6.1f} mm · left-right {left * 1000:+6.1f} mm (robot knows {-side * 1000:+6.1f}) · "
                          f"heading {math.degrees(yaw):+5.2f}° (knows {math.degrees(-turn):+5.2f})", flush=True)
                    robot.undock()
            robot.set_mode("IDLE", "Done")
    except DockError as error:
        if robot.mode != "FAILED":                       # go_and_dock already recorded the failure
            robot.set_mode("FAILED", str(error))
        robot.halt()
    if args.save:
        robot.save(args.save, rows=rows)
    robot.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
