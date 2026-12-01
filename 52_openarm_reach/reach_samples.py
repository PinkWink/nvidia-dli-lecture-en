"""Lesson 52: Measures the reach of PL-2M's left arm. The joints are set randomly within their limits, and where the end link ends up, and in which orientation, is collected.

    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/reach_samples.py --headless                    # 24 thousand poses
    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/reach_samples.py --headless --save work/reach_samples.npy

Run it before deciding the box the goals come from (TARGET_BOX in pl2m_reach_env.py). If goals are placed out of reach, an error remains no matter how long you train.
"""
import argparse
import math
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--save", metavar="NPY", help="save the samples to this file (position 3 · orientation 4 · joints 7)")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import numpy as np  # noqa: E402
import torch  # noqa: E402
from isaaclab.envs import ManagerBasedRLEnv  # noqa: E402
from isaaclab.utils.math import quat_error_magnitude, quat_from_euler_xyz, subtract_frame_transforms  # noqa: E402

from pl2m_reach_env import HAND, TARGET_BOX, WIDE_BOX, Pl2mReachEnvCfg  # noqa: E402

cfg = Pl2mReachEnvCfg()
cfg.scene.num_envs = 4096
cfg.events.reset_robot_joints = None
env = ManagerBasedRLEnv(cfg)
env.reset()
robot = env.scene["robot"]
joints = [robot.joint_names.index(f"openarm_left_joint{i}") for i in range(1, 8)]
limits = robot.data.soft_joint_pos_limits[0, joints]
hand = robot.body_names.index(HAND)


def hand_pose():
    """Position and orientation of the end link (relative to the robot)."""
    return subtract_frame_transforms(robot.data.root_pos_w, robot.data.root_quat_w, robot.data.body_pos_w[:, hand], robot.data.body_quat_w[:, hand])


zero = torch.zeros(1, device=robot.device)
grasp = quat_from_euler_xyz(zero, zero + math.pi / 2.0, zero)        # hand orientation when gripping a cup: the hand faces forward (pitch 90°). It differs from the carry-pose orientation by 3°
generator = torch.Generator(device=robot.device).manual_seed(0)
rows = []
for _ in range(6):
    q = robot.data.default_joint_pos.clone()
    q[:, joints] = limits[:, 0] + (limits[:, 1] - limits[:, 0]) * torch.rand(q.shape[0], 7, generator=generator, device=q.device)
    robot.write_joint_state_to_sim(q, torch.zeros_like(q))         # puts the joints at those values directly
    for _ in range(3):
        robot.set_joint_position_target(q)
        robot.write_data_to_sim()
        env.sim.step(render=False)
        robot.update(env.sim.get_physics_dt())
    position, orientation = hand_pose()
    turned = quat_error_magnitude(orientation, grasp.expand_as(orientation))               # angle away from the grasp orientation [rad]
    rows.append(torch.cat([position, orientation, robot.data.joint_pos[:, joints], turned[:, None]], dim=1).cpu().numpy())
samples = np.concatenate(rows)
position, turned = samples[:, :3], np.degrees(samples[:, -1])
print(f"{len(samples)} poses.  Range the end link reached: front {position[:, 0].min():.2f} ~ {position[:, 0].max():.2f} m,  left {position[:, 1].min():.2f} ~ {position[:, 1].max():.2f} m,  "
      f"height {position[:, 2].min():.2f} ~ {position[:, 2].max():.2f} m", flush=True)
near = turned < 35.0
print(f"Of these, {near.sum()} within 35° of the grasp orientation: front {np.percentile(position[near, 0], 5):.2f} ~ {np.percentile(position[near, 0], 95):.2f} m,  "
      f"left {np.percentile(position[near, 1], 5):.2f} ~ {np.percentile(position[near, 1], 95):.2f} m,  height {np.percentile(position[near, 2], 5):.2f} ~ {np.percentile(position[near, 2], 95):.2f} m  (5 ~ 95 %)", flush=True)
for name, box in (("TARGET_BOX", TARGET_BOX), ("WIDE_BOX", WIDE_BOX)):
    inside = np.all([(position[:, k] >= box[k][0]) & (position[:, k] <= box[k][1]) for k in range(3)], axis=0)
    corner = np.array([box[0][1], box[1][0], box[2][0]])                                   # the farthest corner: most forward · most inward · lowest
    print(f"{name}: {inside.sum()} poses inside the box ({(inside & near).sum()} within 35° of the grasp orientation),  "
          f"from the farthest corner to the nearest sample {np.linalg.norm(position - corner, axis=1).min() * 100:.1f} cm", flush=True)
if args.save:
    np.save(args.save, samples)
    print("Saved:", args.save, flush=True)
env.close()
app.close()
