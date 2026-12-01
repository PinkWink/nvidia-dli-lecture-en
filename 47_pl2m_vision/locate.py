"""Gets the cup center from a box (pixels) and a depth image. Only calculations, with no ROS 2 and no YOLO (used by cup_detector.py).

Coordinate frames
    Camera (optical)  +X right in the image, +Y down in the image, +Z the way the camera looks
    Robot (base)      +X forward, +Y left, +Z up. base_footprint (the center of the robot, on the ground)
"""
import numpy as np

CUP_RADIUS, CUP_HEIGHT = 0.025, 0.09          # cup radius · height [m]


def back_project(us, vs, depths, matrix):
    """Pixel (u, v) and depth z → point (x, y, z) in the camera frame. Depth is the distance measured forward from the camera (+Z).

        x = (u - cx) z / fx        y = (v - cy) z / fy
    """
    fx, fy, cx, cy = matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2]
    return np.stack([(us - cx) * depths / fx, (vs - cy) * depths / fy, depths], axis=-1)


def to_base(points, base_from_camera):
    """Points in the camera frame → robot frame. base_from_camera is a 4 × 4 matrix (where the camera is mounted, read from /tf)."""
    return points @ base_from_camera[:3, :3].T + base_from_camera[:3, 3]


def cup_center(box, depth, matrix, base_from_camera, push=CUP_RADIUS):
    """Box (x1, y1, x2, y2) and depth image → cup center in the robot frame (forward, left, height). None if no depth can be read.

    1. Depth: the median of the middle part of the box (the middle half in width · height). The edges mix in the background behind the cup
    2. The center pixel of the box and that depth → a point in the camera frame. It lies on the visible surface of the cup
    3. Send that point farther along the same line by push. Depth is the distance to the visible surface, and the cup center is one radius farther in
       (the method of the original repository. With push=0 it stays on the visible surface)
    4. Move it to the robot frame
    """
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    patch = depth[int(y1 + h / 4):int(y2 - h / 4) + 1, int(x1 + w / 4):int(x2 - w / 4) + 1]
    patch = patch[np.isfinite(patch) & (patch > 0.05)]
    if patch.size == 0:
        return None
    point = back_project(np.array((x1 + x2) / 2.0), np.array((y1 + y2) / 2.0), np.array(float(np.median(patch))), matrix)
    point = point * (1.0 + push / np.linalg.norm(point))
    return to_base(point, base_from_camera)
