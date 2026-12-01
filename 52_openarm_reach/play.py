"""Lesson 52: Moves the left arm of PL-2M with the trained policy.

    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/play.py                                   # plays 9 robots continuously in a window
    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/play.py --headless --num_envs 256 --seconds 12     # evaluate with numbers
    Options: --checkpoint file (default: the last policy of the most recent training)  --wide · --carry_start · --full_twist (same as given for training)

Evaluation: the goal changes every 4 seconds. Just before it changes, how far the hand is from the goal (position · orientation) is collected and averaged.
"""
import argparse
import glob
import math
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", default=None, help="policy file model_N.pt")
parser.add_argument("--num_envs", type=int, default=9)
parser.add_argument("--seconds", type=float, default=0.0, help="run only this long and print the result. 0 = until the window is closed")
parser.add_argument("--wide", action="store_true", help="for a policy trained with --wide: the goal range is set the same as then")
parser.add_argument("--carry_start", action="store_true", help="for a policy trained with --carry_start")
parser.add_argument("--full_twist", action="store_true", help="for a policy trained with --full_twist")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import torch  # noqa: E402
from isaaclab.envs import ManagerBasedRLEnv  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from isaaclab_tasks.manager_based.manipulation.reach.config.openarm.unimanual.agents.rsl_rl_ppo_cfg import OpenArmReachPPORunnerCfg  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from pl2m_reach_env import CARRY, FULL_TWIST, WIDE_BOX, Pl2mReachEnvCfg, set_start, set_target_box, set_twist  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
checkpoint = args.checkpoint
if checkpoint is None:
    runs = sorted(glob.glob(os.path.join(REPO, "work", "reach_logs", "*")))
    assert runs, "No training result found. Run train.py first."
    checkpoint = max(glob.glob(os.path.join(runs[-1], "model_*.pt")), key=os.path.getmtime)
print(f"Policy: {checkpoint}", flush=True)

env_cfg = Pl2mReachEnvCfg()
if args.wide:
    set_target_box(env_cfg, WIDE_BOX)
if args.carry_start:
    set_start(env_cfg, CARRY)
if args.full_twist:
    set_twist(env_cfg, *FULL_TWIST)
env_cfg.scene.num_envs = args.num_envs
env_cfg.observations.policy.enable_corruption = False            # no noise is added to the observations during playback
env_cfg.episode_length_s = 1.0e6 if args.seconds <= 0 else args.seconds + 1.0
env = ManagerBasedRLEnv(env_cfg)
wrapped = RslRlVecEnvWrapper(env)
runner = OnPolicyRunner(wrapped, OpenArmReachPPORunnerCfg().to_dict(), log_dir=None, device=env.device)
runner.load(checkpoint)
policy = runner.get_inference_policy(device=env.device)

command = env.command_manager.get_term("ee_pose")
period = round(env_cfg.commands.ee_pose.resampling_time_range[0] / env.step_dt)        # interval between goal changes [steps]
steps = int(args.seconds / env.step_dt) if args.seconds > 0 else None
positions, orientations, count = [], [], 0
observations = wrapped.get_observations()
with torch.inference_mode():
    while app.is_running() and (steps is None or count < steps):
        observations, _, _, _ = wrapped.step(policy(observations))
        count += 1
        if count % period == period - 2:                         # just before the goal changes
            positions.append(command.metrics["position_error"].clone())
            orientations.append(command.metrics["orientation_error"].clone())
if positions:
    position, orientation = torch.cat(positions) * 1000.0, torch.rad2deg(torch.cat(orientations))
    print(f"{len(position)} goals.  Position error: mean {position.mean():.1f} mm · max {position.max():.1f} mm · within 2 cm {(position < 20.0).float().mean() * 100:.0f} %", flush=True)
    print(f"            Orientation error: mean {orientation.mean():.1f}° · max {orientation.max():.1f}°", flush=True)
env.close()
app.close()
