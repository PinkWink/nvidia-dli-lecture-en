"""Lesson 55: Registers Pinky Pro with MobilityGen. It uses the same framework as the Jetbot · Carter included in Isaac Sim, filled in with the values of Pinky Pro.

Importing this file adds "PinkyRobot" to the robot list. The Isaac Sim installation folder is not modified.
Import it inside Isaac Sim (after SimulationApp has been created).
"""
import math
import os
from typing import List, Tuple

from isaacsim.replicator.mobility_gen.examples.robots import ROBOTS, WheeledMobilityGenRobot
from isaacsim.replicator.mobility_gen.impl.camera import MobilityGenCamera
from isaacsim.replicator.mobility_gen.impl.common import Module
from isaacsim.replicator.mobility_gen.impl.utils.global_utils import join_sdf_paths

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.path.join(HERE, "..", "work", "mobilitygen"))
CAMERA = "front_camera_mount/front_camera_link/Camera"          # where the camera is inside the robot (the camera attached in Lesson 12)


class PinkyCamera(Module):
    """The single front camera of Pinky Pro. (Carter uses the Hawk camera with two eyes, left and right.)"""
    resolution: Tuple[int, int] = (640, 360)

    def __init__(self, camera: MobilityGenCamera):
        self.camera = camera

    @classmethod
    def attach(cls, prim_path: str) -> "PinkyCamera":
        return cls(MobilityGenCamera(prim_path, cls.resolution))

    build = attach                                                # the camera Prim is already in the robot file. It is not created, only attached to


@ROBOTS.register()
class PinkyRobot(WheeledMobilityGenRobot):
    physics_dt: float = 1.0 / 240.0                              # physics at 240 steps per second. The included Jetbot · Carter use 200 steps
    z_offset: float = 0.02                                       # height above the ground when the robot is placed again [m]

    chase_camera_base_path = "base_link"                         # the camera that follows the robot in the window
    chase_camera_x_offset: float = -0.5
    chase_camera_z_offset: float = 0.45
    chase_camera_tilt_angle: float = 55.0

    occupancy_map_radius: float = 0.14                           # obstacles are inflated by this much when finding a path [m]. With 0.09 the robot got stuck at corners (section 4 of Lesson 55)
    occupancy_map_z_min: float = 0.02
    occupancy_map_z_max: float = 0.15
    occupancy_map_cell_size: float = 0.02
    occupancy_map_collision_radius: float = 4                    # when the center comes this close to an obstacle it counts as a collision. The unit is map cells: 4 cells = 8 cm
    #   (scenarios.py of Isaac Sim 5.1 reads this value as a number of cells, not meters. Carter's 0.5 becomes 0 cells)

    front_camera_base_path = CAMERA
    front_camera_rotation = (0.0, 0.0, 0.0)
    front_camera_translation = (0.0, 0.0, 0.0)
    front_camera_type = PinkyCamera

    keyboard_linear_velocity_gain: float = 0.15                  # speed when driving with the keyboard [m/s] · [rad/s]
    keyboard_angular_velocity_gain: float = 1.0
    gamepad_linear_velocity_gain: float = 0.15
    gamepad_angular_velocity_gain: float = 1.0

    random_action_linear_velocity_range: Tuple[float, float] = (-0.05, 0.15)       # speed range when driving randomly
    random_action_angular_velocity_range: Tuple[float, float] = (-1.0, 1.0)
    random_action_linear_acceleration_std: float = 0.5
    random_action_angular_acceleration_std: float = 4.0
    random_action_grid_pose_sampler_grid_size: float = 1.6       # the map is divided into cells of this size and the robot is placed in one of them [m]. With 0.5 a cell with no free space was drawn and it stopped

    path_following_speed: float = 0.12                           # speed when following a path [m/s]
    path_following_angular_gain: float = 2.0
    path_following_stop_distance_threshold: float = 0.08         # arrived when within this distance of the end [m]
    path_following_forward_angle_threshold = math.pi / 4
    path_following_target_point_offset_meters: float = 0.15      # drives toward the point this far ahead on the path [m]

    wheel_dof_names: List[str] = ["l_wheel_joint", "r_wheel_joint"]
    usd_url: str = os.path.join(WORK, "pinky.usda")              # the robot file made by prepare.py
    chassis_subpath: str = "base_footprint"                      # the articulation root (prepare.py prints it)
    wheel_base: float = 0.0961                                   # distance between the left and right wheels [m] (Lesson 11)
    wheel_radius: float = 0.028                                  # wheel radius [m]

    @classmethod
    def build_front_camera(cls, prim_path):
        """Unlike Carter, no new camera rig is attached. It attaches to the camera already in the robot file."""
        return cls.front_camera_type.attach(join_sdf_paths(prim_path, cls.front_camera_base_path))
