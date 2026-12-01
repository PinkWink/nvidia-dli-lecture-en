"""Positions in the booth: where the robot stands and where it goes. Shared by the Isaac Sim side (pl2m_nav.py) and the ROS 2 side (go_to.py).

The values come from src/mobile_openarm_mujoco/worlds/booth.yaml in the original repository.
Coordinates are in the booth frame = the map frame (map): the booth is x 0 ~ 9 m, y -6 ~ 0 m.
"""
import math
import os

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
SOURCE_MAP = os.path.expanduser("~/pinklab_robotworld2026/src/mobile_openarm_navigation/maps/booth.yaml")   # the map the original made from its own MuJoCo scene
MAP = os.path.join(REPO, "work", "booth", "booth_map.yaml")                                                  # the map make_map.py makes
AREA = (0.0, -6.0, 9.0, 0.0)                 # booth area: x min, y min, x max, y max [m]. The robot does not go outside it (the aisle)
SPAWN = (5.3, -3.2, 0.0)                     # where the robot first stands (x, y, heading[rad]): between the two consultation tables

# Stations: goal = the position Nav2 goes to (x, y, heading). About 1 m from the table edge, facing the table
#           edge = the middle of the table edge the robot faces,  top = tabletop height [m]
STATIONS = {
    "drinks":    {"goal": (7.65, -2.82, math.pi / 2), "edge": (7.65, -1.80), "top": 0.75, "label": "drink station"},
    "consult_1": {"goal": (4.96, -1.90, 0.0),         "edge": (5.98, -1.90), "top": 0.72, "label": "consultation table 1"},
    "consult_2": {"goal": (5.06, -4.43, 0.0),         "edge": (6.08, -4.43), "top": 0.72, "label": "consultation table 2"},
    "home":      {"goal": SPAWN,                      "edge": None,          "top": None, "label": "start position"},
}


def angle_difference(a, b):
    """Difference of two headings a - b, in -π ~ π."""
    return math.atan2(math.sin(a - b), math.cos(a - b))
