"""Lesson 32: trains the PinkLAB rotary inverted pendulum with PPO (rsl_rl).

    ~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/train.py --headless            # 600 iterations without a window (about 8 minutes)
    ~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/train.py                       # with a window
    ~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/train.py --headless --realistic   # Lesson 33: with delay · friction · sensor noise
    Options: --num_envs 4096  --max_iterations 600  --energy_weight 0.5

Result: work/pendulum_logs/<date_time>/model_N.pt (policy), events.* (TensorBoard record)
"""
import argparse
import os
import time
from datetime import datetime

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=4096, help="number of pendulums to run at once")
parser.add_argument("--max_iterations", type=int, default=600, help="number of policy updates")
parser.add_argument("--energy_weight", type=float, default=0.5, help="weight of the energy term in the reward. 0 removes it")
parser.add_argument("--arm_center_weight", type=float, default=0.02, help="weight of the penalty for the arm being off center in the reward")
parser.add_argument("--realistic", action="store_true",
                    help="adds the imperfections of the real device: delay 0 to 40 ms, friction 0.5 to 1.5 times, sensor resolution and noise")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from pendulum_env import PendulumEnv, PendulumEnvCfg  # noqa: E402
from ppo_cfg import PendulumPpoCfg  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
log_dir = os.path.join(REPO, "work", "pendulum_logs", datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + ("_realistic" if args.realistic else ""))

env_cfg = PendulumEnvCfg()
env_cfg.scene.num_envs = args.num_envs
env_cfg.energy_weight = args.energy_weight
env_cfg.arm_center_weight = args.arm_center_weight
if args.realistic:
    env_cfg.delay_range = (0.0, 0.040)
    env_cfg.friction_range = (0.5, 1.5)
    env_cfg.sensor_noise = True
env = RslRlVecEnvWrapper(PendulumEnv(env_cfg))

agent_cfg = PendulumPpoCfg()
agent_cfg.max_iterations = args.max_iterations
runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)

started = time.time()
runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)
print(f"Training time: {time.time() - started:.0f} s", flush=True)
print(f"Saved: {log_dir}", flush=True)
env.close()
app.close()
