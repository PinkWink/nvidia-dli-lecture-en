"""Lesson 52: Trains the left arm of PL-2M to reach its hand to a goal, with PPO (rsl_rl).

    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/train.py --headless                      # 1000 iterations without a window (about 6 minutes)
    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/train.py --headless --max_iterations 300
    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/train.py --headless --no_orientation     # for comparison: leaves out the orientation reward
    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/train.py --headless --wide               # for comparison: widens the goal range to places out of reach
    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/train.py --headless --carry_start        # for comparison: starts from the carry pose
    ~/IsaacLab/isaaclab.sh -p 52_openarm_reach/train.py --headless --full_twist         # for comparison: varies the goal orientation widely
    Options: --num_envs 4096

Output: work/reach_logs/<date_time>/model_N.pt (policy), events.* (TensorBoard log)
"""
import argparse
import os
import time
from datetime import datetime

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=4096, help="number of robots run at the same time")
parser.add_argument("--max_iterations", type=int, default=1000, help="number of policy updates")
parser.add_argument("--no_orientation", action="store_true", help="for comparison: leave out the reward for matching the hand orientation")
parser.add_argument("--wide", action="store_true", help="for comparison: use the wide box first set by guess for the goals")
parser.add_argument("--carry_start", action="store_true", help="for comparison: use the carry pose as the start pose (joint 6 is at its limit)")
parser.add_argument("--full_twist", action="store_true", help="for comparison: vary the goal orientation as widely as the OpenArm Reach task")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

from isaaclab.envs import ManagerBasedRLEnv  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from isaaclab_tasks.manager_based.manipulation.reach.config.openarm.unimanual.agents.rsl_rl_ppo_cfg import OpenArmReachPPORunnerCfg  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from pl2m_reach_env import CARRY, FULL_TWIST, WIDE_BOX, Pl2mReachEnvCfg, set_start, set_target_box, set_twist  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
log_dir = os.path.join(REPO, "work", "reach_logs", datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + ("_no_orientation" if args.no_orientation else "") + ("_wide" if args.wide else "") + ("_carry" if args.carry_start else "")
                       + ("_full_twist" if args.full_twist else ""))

env_cfg = Pl2mReachEnvCfg()
if args.wide:
    set_target_box(env_cfg, WIDE_BOX)
if args.carry_start:
    set_start(env_cfg, CARRY)
if args.full_twist:
    set_twist(env_cfg, *FULL_TWIST)
env_cfg.scene.num_envs = args.num_envs
if args.no_orientation:
    env_cfg.rewards.end_effector_orientation_tracking.weight = 0.0
env = RslRlVecEnvWrapper(ManagerBasedRLEnv(env_cfg))

agent_cfg = OpenArmReachPPORunnerCfg()                 # the PPO values of Isaac Lab's OpenArm Reach task are used as they are
agent_cfg.max_iterations = args.max_iterations
runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)

started = time.time()
runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)
print(f"Training time: {time.time() - started:.0f} s", flush=True)
print(f"Saved: {log_dir}", flush=True)
env.close()
app.close()
