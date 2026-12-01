"""What is where at each station: cups · place positions · furniture and people the arm must avoid. Used by the ROS 2 side (mission.py).

The values come from worlds/booth.yaml (objects · scene) and warehouse_skills/config/skills.yaml (grasp · place · carry) of the original repository.
Coordinates are in the booth frame (same as the map). After docking, the robot converts them to its own frame (to_base). The floor is at height 0, so heights stay as they are.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for folder in ("44_pl2m_nav", "45_pl2m_dock"):
    sys.path.insert(0, os.path.join(HERE, "..", folder))
from booth import STATIONS
from markers import docked_pose

CUP_DIAMETER, CUP_HEIGHT, CUP_MASS = 0.05, 0.09, 0.2
CUPS = {                                      # cups on the drink station: center (x, y, z)
    "cup_pink":   (7.50, -1.72, 0.795),
    "cup_blue":   (7.65, -1.72, 0.795),
    "cup_yellow": (7.80, -1.72, 0.795),
}
# Place position: straight in front of the holding arm. 15 cm to the side of the axis (left for the left arm), 9 cm in from the edge. Released 4 mm above the tabletop.
# The original fills from the center (0 · ±10 cm to the side) and places 5.5 cm in from the edge. The first position (0 to the side) was out of the arm's reach in this lesson's setup (Lesson 46, section 5).
PLACE = {"from_edge": 0.09, "lateral": 0.15, "drop_z": 0.004}
GRASP = {"pre_offset_x": -0.10, "z_offset": 0.02, "lift_z": 0.04, "retreat_x": -0.14,
         "open": 0.044, "close": 0.012, "close_min": 0.016, "close_max": 0.028}                       # same values as Lesson 43
CARRY_TIP = (0.34, 0.153, 0.86)               # position of the left hand tip in the carry pose (robot frame). For the right hand the sign of y is opposite

REACH = 0.12                                  # when picking a cup near the center, stand aside so that the cup is this far from the robot's center toward the picking arm [m]
                                              # measured: from 3 cm on, the lines connect straight to the carry pose. Inside that, 1 cm decides whether it works (Lesson 46, section 6)

# Furniture the arm must avoid: station → [(name, shape, center, size)]. Size of a box is (x, y, z), of a cylinder (radius, height), of a sphere (radius,)
FURNITURE = {
    "drinks":    [("drink_stand", "box", (7.65, -1.60, 0.375), (0.62, 0.42, 0.75))],
    "consult_1": [("consult_1_top", "cylinder", (6.28, -1.90, 0.705), (0.30, 0.03)),
                  ("consult_1_post", "cylinder", (6.28, -1.90, 0.35), (0.05, 0.70)),
                  ("consult_1_board", "box", (6.00, -1.90, 0.30), (0.02, 0.50, 0.44))],
    "consult_2": [("consult_2_top", "cylinder", (6.38, -4.43, 0.705), (0.30, 0.03)),
                  ("consult_2_post", "cylinder", (6.38, -4.43, 0.35), (0.05, 0.70)),
                  ("consult_2_board", "box", (6.10, -4.43, 0.30), (0.02, 0.50, 0.44))],
}


BOOTH_XML = os.path.join(HERE, "..", "work", "booth", "booth.xml")     # MuJoCo scene file of the booth made in Lesson 38. The simulator's booth is built from it too


def people_near(station, within=1.0, margin=0.02, path=BOOTH_XML):
    """Shapes of the person models standing within `within` [m] of the docked position: [(name, shape, center, size)], booth frame.

    In the simulator people are colliders too (Lesson 38), so the robot gets pushed if the arm touches one. MoveIt avoids only what it is told about, so it must be told about people the arm could touch.
    Capsules (legs · torso · arms) become upright cylinders and spheres (heads) become spheres, each grown by margin.
    """
    import xml.etree.ElementTree as ET
    x0, y0, _ = docked_pose(station)
    shapes = []
    for body in ET.parse(path).getroot().find("worldbody").findall("body"):
        bx, by, bz = (float(v) for v in body.get("pos").split())
        yaw = float(body.get("euler", "0 0 0").split()[2])
        if body.get("name").startswith("pl2m") or math.hypot(bx - x0, by - y0) > within:
            continue
        for geom in body.findall("geom"):
            radius = float(geom.get("size").split()[0])
            ends = [float(v) for v in (geom.get("fromto") or geom.get("pos") + " " + geom.get("pos")).split()]
            (ax, ay, az), (cx, cy, cz) = ends[:3], ends[3:]
            mx, my, mz = (ax + cx) / 2.0, (ay + cy) / 2.0, (az + cz) / 2.0                  # center in the body frame → booth frame
            center = (bx + mx * math.cos(yaw) - my * math.sin(yaw), by + mx * math.sin(yaw) + my * math.cos(yaw), bz + mz)
            name = f"{body.get('name')}_{geom.get('name')}"
            if geom.get("type") == "sphere":
                shapes.append((name, "sphere", center, (radius + margin,)))
            else:                                                                           # a tilted capsule is wrapped in a cylinder that much thicker
                shapes.append((name, "cylinder", center, (radius + math.hypot(cx - ax, cy - ay) / 2.0 + margin, abs(cz - az) + 2.0 * radius)))
    return shapes


def to_base(station, point, side=0.0, turn=0.0):
    """Point in the booth frame → (ahead, left, height) relative to the docked robot.

    The robot is assumed to stand 0.43 m from the marker face. side · turn are the values reported by docking:
    how far the axis is off to the robot's left [m], and the angle the robot must turn to be parallel to the axis [rad].
    """
    x0, y0, yaw = docked_pose(station)
    dx, dy = point[0] - x0, point[1] - y0
    ahead = dx * math.cos(yaw) + dy * math.sin(yaw)                  # ahead along the axis
    left = -dx * math.sin(yaw) + dy * math.cos(yaw) + side           # left of the axis + how far the robot is off the axis
    return ahead * math.cos(turn) - left * math.sin(turn), ahead * math.sin(turn) + left * math.cos(turn), point[2]


def arm_and_aim(station, cup):
    """The arm that picks that cup, and the offset aim [m] to stand at when docking (stand so that the axis is aim to the robot's left. If negative, the robot stands off to the left).

    If the cup is more than REACH away from the axis, pick it with the arm on that side, standing on the axis.
    A cup near the center is reachable or not depending on 1 cm. Stand off toward the side with no person nearby, and pick with the opposite arm.
    """
    left = to_base(station, CUPS[cup])[1]                             # how far the cup is to the robot's left when standing on the axis
    if abs(left) >= REACH:
        return ("left" if left > 0 else "right"), 0.0
    people = [to_base(station, center)[1] for _, _, center, _ in people_near(station)]
    step_left = not people or min(people, key=abs) < 0               # if the nearest person is on the right, stand off to the left
    return ("right", -REACH - left) if step_left else ("left", REACH - left)


def slot(station, side):
    """Booth-frame position where the side ("left" · "right") arm places: cup center (x, y, z)."""
    (ex, ey), yaw, top = STATIONS[station]["edge"], STATIONS[station]["goal"][2], STATIONS[station]["top"]
    inside, left = PLACE["from_edge"], PLACE["lateral"] if side == "left" else -PLACE["lateral"]
    return (ex + inside * math.cos(yaw) - left * math.sin(yaw), ey + inside * math.sin(yaw) + left * math.cos(yaw), top + CUP_HEIGHT / 2)
