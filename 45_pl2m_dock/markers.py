"""ArUco markers used for docking: where they are attached and how the picture is made. Used by both the Isaac Sim side and the ROS 2 side.

The values come from src/mobile_openarm_mujoco/worlds/booth.yaml (markers) and warehouse_skills/config/skills.yaml (dock) of the original repository.
Each station has two markers. They are on the front face of the table, 0.3 m above the floor, spread to the left and right.
"""
import math

DICTIONARY = "DICT_4X4_50"            # 50 kinds of markers with 4 × 4 cells
MARKER_SIZE, PLATE_SIZE = 0.15, 0.19  # side of the black square · side of the white plate [m]
MARKER_HEIGHT = 0.3                   # height of the marker center [m]

# id → (station, center (x, y), direction the marker faces [rad], distance off to the side from the station axis [m]: left is + as seen by the docked robot)
MARKERS = {
    0: ("drinks",    (7.82, -1.805),  -math.pi / 2, -0.17),
    1: ("drinks",    (7.48, -1.805),  -math.pi / 2, +0.17),
    2: ("consult_1", (5.985, -2.05),  math.pi,      -0.15),
    3: ("consult_1", (5.985, -1.75),  math.pi,      +0.15),
    4: ("consult_2", (6.085, -4.58),  math.pi,      -0.15),
    5: ("consult_2", (6.085, -4.28),  math.pi,      +0.15),
}

DOCK = {                              # dock of the original skills.yaml
    "target_dx": 0.43,                # distance from the robot center to the marker face when docking is done [m]. The robot front is at 0.30 m, so 13 cm is left
    "visual_end_dx": 0.80,            # from this distance the markers leave the image, so go straight by odometry without trusting the camera
    "max_speed": 0.10, "blind_speed": 0.06,
    "gain": 0.6, "lateral_gain": 1.2, "heading_gain": 0.4,
    "max_lateral_error": 0.05,        # if off the axis by more than this, first fix it with a sideways move [m]
    "undock_distance": 0.75,          # distance to back away after the work is done [m]
    "timeout": 180.0,
}


def station_markers(station):
    """Markers of a station: {id: distance off to the side}."""
    return {marker: spec[3] for marker, spec in MARKERS.items() if spec[0] == station}


def docked_pose(station):
    """Where the robot should be when docking is done (x, y, heading): target_dx back from the middle of the two markers. Used for scoring."""
    spots = [spec for spec in MARKERS.values() if spec[0] == station]
    x = sum(spec[1][0] for spec in spots) / len(spots)
    y = sum(spec[1][1] for spec in spots) / len(spots)
    facing = spots[0][2] + math.pi                                    # the robot faces opposite to the side the markers face
    yaw = math.atan2(math.sin(facing), math.cos(facing))
    return x - DOCK["target_dx"] * math.cos(yaw), y - DOCK["target_dx"] * math.sin(yaw), yaw


def aruco_dictionary():
    import cv2
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, DICTIONARY))


def marker_image(marker, pixels=400):
    """Picture with the marker drawn in the middle of a white plate (grayscale)."""
    import cv2
    import numpy as np
    inner = int(round(pixels * MARKER_SIZE / PLATE_SIZE))
    border = (pixels - inner) // 2
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker      # the name changed from OpenCV 4.7
    canvas = np.full((pixels, pixels), 255, np.uint8)
    canvas[border:border + inner, border:border + inner] = draw(aruco_dictionary(), int(marker), inner)
    return canvas
