"""Lesson 52: A Reach task with the left arm of PL-2M. It is the OpenArm Reach task from Isaac Lab with only the robot and the goal range changed.

    Changed                 OpenArm Reach (Isaac Lab)             This file
    Robot                   one arm (USD from Isaac Lab)          PL-2M (URDF of Lesson 37). The base is fixed to the ground
    Moving joints           openarm_joint1 ~ 7                    openarm_left_joint1 ~ 7 (right arm · wheels · fingers are left as they are)
    Hand                    openarm_hand                          openarm_left_link7 (the last link, into which the hand is merged)
    Start pose              arm raised to the front               hand in front, joints far from their limits (START)
    Goal range              on the table in front of the arm      in front · left of the robot, at the cup-picking height
"""
import math
import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

import isaaclab_tasks.manager_based.manipulation.reach.mdp as mdp
from isaaclab_tasks.manager_based.manipulation.reach.config.openarm.unimanual.reach_openarm_uni_env_cfg import ReachEnvCfg

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(REPO, "work", "pl2m", "pl2m.urdf")              # the file made by prepare_pl2m.sh of Lesson 37
ARM = "openarm_left_joint.*"                                         # joints that are trained: the seven of the left arm
HAND = "openarm_left_link7"                                          # the last link, which carries the hand. When Isaac Lab converts the URDF, the hand (openarm_left_hand) is merged into this link
CARRY = [0.93, -2.3726, -0.4355, 2.3729, 0.387, -0.78, 1.3904]       # left-arm joints of the carry pose [rad] (Lesson 39). Joint 6 is at its limit (±0.785) (for comparison)
START = [0.60, -2.20, -0.03, 2.02, 0.59, -0.48, 0.84]                # start pose: the hand orientation differs from the carry pose by 16°, and the joints are more than 0.3 rad from their limits
                                                                     # chosen from the samples of reach_samples.py: close to the grasp orientation, with the largest joint margin

# The box the goals come from (front, left, height relative to the robot) [m]. In the start pose the end link is at (0.20, 0.25, 0.87), and the fingertip is 19 cm further forward
# The end link reaches at most 0.44 m forward in any pose. Keeping the grasp orientation, 0.37 m (measured in section 5 of Lesson 52)
TARGET_BOX = ((0.15, 0.30), (0.12, 0.32), (0.80, 0.96))
WIDE_BOX = ((0.20, 0.45), (0.00, 0.30), (0.70, 0.95))                # the box first set by guess. It includes places out of reach (for comparison)
TWIST = (math.pi / 12, math.pi / 18)                                 # range for varying the goal orientation: roll ±15° · yaw ±10°. Kept narrow because wrist joint 6 turns only ±45°
FULL_TWIST = (math.pi / 6, math.pi / 9)                              # the range of the OpenArm Reach task: roll ±30° · yaw ±20° (for comparison)


def set_target_box(cfg, box):
    """Changes the range the goals come from."""
    cfg.commands.ee_pose.ranges.pos_x, cfg.commands.ee_pose.ranges.pos_y, cfg.commands.ee_pose.ranges.pos_z = box


def set_twist(cfg, roll, yaw):
    """Range for varying the goal orientation [rad]. From the pose with the hand facing forward (pitch 90°), roll · yaw by ± this much."""
    cfg.commands.ee_pose.ranges.roll, cfg.commands.ee_pose.ranges.yaw = (-roll, roll), (-yaw, yaw)
    cfg.commands.ee_pose.ranges.pitch = (math.pi / 2, math.pi / 2)


def set_start(cfg, pose):
    """Start pose of the left arm (seven joints [rad])."""
    cfg.scene.robot.init_state.joint_pos = {f"openarm_left_joint{i + 1}": value for i, value in enumerate(pose)}


PL2M_CFG = ArticulationCfg(
    spawn=sim_utils.UrdfFileCfg(
        asset_path=URDF,
        fix_base=True,                                               # only the arm is trained, so the base is fixed to the ground
        merge_fixed_joints=True,                                     # same as Lesson 37: empty links attached by fixed joints are merged into the parent
        self_collision=False,
        joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
            gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=None, damping=None)),      # the gains are given in actuators below
        rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False, max_depenetration_velocity=5.0),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False, solver_position_iteration_count=8, solver_velocity_iteration_count=0),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={f"openarm_left_joint{i + 1}": value for i, value in enumerate(START)},        # the right arm is 0 (lowered). Joints that get no action have target 0 and stay there
    ),
    actuators={
        "arms": ImplicitActuatorCfg(joint_names_expr=["openarm_.*_joint[1-7]"], stiffness=500.0, damping=35.0),         # values of Lesson 39 (the original MuJoCo settings)
        "fingers": ImplicitActuatorCfg(joint_names_expr=["openarm_.*_finger_joint.*"], stiffness=1800.0, damping=15.0),
        "wheels": ImplicitActuatorCfg(joint_names_expr=[".*_wheel_joint"], stiffness=0.0, damping=100.0),
    },
)


@configclass
class Pl2mReachEnvCfg(ReachEnvCfg):
    """A task that sends the left hand of PL-2M to a goal pose."""

    def __post_init__(self):
        super().__post_init__()
        # Scene: swap the robot, remove the table, raise the ground to the robot's feet
        self.scene.robot = PL2M_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.table = None
        self.scene.ground.init_state.pos = (0.0, 0.0, 0.0)
        # Observations · actions · penalties: look only at the left-arm joints
        self.observations.policy.joint_pos.params["asset_cfg"] = SceneEntityCfg("robot", joint_names=[ARM])
        self.observations.policy.joint_vel.params["asset_cfg"] = SceneEntityCfg("robot", joint_names=[ARM])
        self.rewards.joint_vel.params["asset_cfg"] = SceneEntityCfg("robot", joint_names=[ARM])
        self.actions.arm_action = mdp.JointPositionActionCfg(asset_name="robot", joint_names=[ARM], scale=0.5, use_default_offset=True)
        # Rewards: position and orientation of the left hand
        for term in (self.rewards.end_effector_position_tracking, self.rewards.end_effector_position_tracking_fine_grained,
                     self.rewards.end_effector_orientation_tracking):
            term.params["asset_cfg"].body_names = [HAND]
        # Goal: in front · left of the robot
        self.commands.ee_pose.body_name = HAND
        set_target_box(self, TARGET_BOX)
        set_twist(self, *TWIST)
        # Start from 0.9 to 1.1 times the start pose
        self.events.reset_robot_joints.params["position_range"] = (0.9, 1.1)
        self.viewer.eye = (2.2, 2.2, 1.8)
        self.viewer.lookat = (0.3, 0.1, 0.8)

