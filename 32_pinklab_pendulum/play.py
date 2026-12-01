"""Lesson 32: stands up the hanging pendulum with the trained policy.

    ~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py                 # keep playing 16 pendulums in a window
    ~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py --headless --num_envs 256 --seconds 8     # evaluate with numbers
    ~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py --headless --num_envs 256 --seconds 8 --delay 20 --sensor_noise   # Lesson 33
    Options: --checkpoint file (default: the last policy of the most recent training)  --random_start (start from any pose, as in training)  --eye X Y Z (camera position of the window)

Evaluation: every pendulum starts hanging down. "Stood up" = the pendulum stayed within ±10° of upright for 1 second.
"""
import argparse
import glob
import math
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", default=None, help="policy file model_N.pt")
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--eye", type=float, nargs=3, default=None, metavar=("X", "Y", "Z"), help="camera position of the window [m] (default 1.5 1.5 0.9)")
parser.add_argument("--seconds", type=float, default=0.0, help="run only this long and print the result. 0 runs until the window is closed")
parser.add_argument("--delay", type=float, default=0.0, help="command delay [ms]")
parser.add_argument("--friction", type=float, default=1.0, help="scale of the pendulum friction")
parser.add_argument("--sensor_noise", action="store_true", help="add sensor resolution and noise")
parser.add_argument("--trace", default=None, help="write time · angle · action of pendulum 0 to this CSV file")
parser.add_argument("--random_start", action="store_true", help="start from any pose instead of the hanging pose")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import torch  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from pendulum_env import PendulumEnv, PendulumEnvCfg  # noqa: E402
from ppo_cfg import PendulumPpoCfg  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
checkpoint = args.checkpoint
if checkpoint is None:
    runs = sorted(glob.glob(os.path.join(REPO, "work", "pendulum_logs", "*")))
    assert runs, "No training result found. Run train.py first."
    checkpoint = max(glob.glob(os.path.join(runs[-1], "model_*.pt")), key=os.path.getmtime)
print(f"Policy: {checkpoint}", flush=True)

env_cfg = PendulumEnvCfg()
env_cfg.scene.num_envs = args.num_envs
if args.eye:
    env_cfg.viewer.eye = tuple(args.eye)
env_cfg.start_hanging = not args.random_start
env_cfg.delay_range = (args.delay / 1000.0, args.delay / 1000.0)
env_cfg.friction_range = (args.friction, args.friction)
env_cfg.sensor_noise = args.sensor_noise
env_cfg.episode_length_s = 8.0 if args.seconds <= 0 else args.seconds + 1.0
env = PendulumEnv(env_cfg)
wrapped = RslRlVecEnvWrapper(env)
agent_cfg = PendulumPpoCfg()
runner = OnPolicyRunner(wrapped, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
runner.load(checkpoint)
policy = runner.get_inference_policy(device=env.device)

step_time = env_cfg.sim.dt * env_cfg.decimation
steps = int(args.seconds / step_time) if args.seconds > 0 else None
inside = torch.zeros(args.num_envs, device=env.device)                 # number of consecutive steps within ±10°
stood_at = torch.full((args.num_envs,), float("nan"), device=env.device)
max_arm = torch.zeros(args.num_envs, device=env.device)
observation = wrapped.get_observations()
trace = []
step = 0
with torch.inference_mode():
    while app.is_running() and (steps is None or step < steps):
        observation, _, _, _ = wrapped.step(policy(observation))
        step += 1
        if args.trace:
            trace.append((step * step_time, math.degrees(float(env.upright_angle()[0])),
                          math.degrees(float(env.robot.data.joint_pos[0, env.arm])), float(env.action[0])))
        if steps is None:
            continue
        theta = env.upright_angle().abs()
        inside = torch.where(theta < math.radians(10.0), inside + 1, torch.zeros_like(inside))
        just_stood = (inside * step_time >= 1.0) & torch.isnan(stood_at)
        stood_at[just_stood] = step * step_time - 1.0                  # the time it first came within ±10°
        max_arm = torch.maximum(max_arm, env.robot.data.joint_pos[:, env.arm].abs())

if args.trace:
    with open(args.trace, "w") as file:
        file.write("time,pendulum_deg,arm_deg,action\n")
        file.writelines(f"{t:.4f},{p:.2f},{a:.2f},{u:.3f}\n" for t, p, a, u in trace)
    print(f"Trace: {args.trace}", flush=True)
if steps is not None:
    stood = ~torch.isnan(stood_at)
    still_up = env.upright_angle().abs() < math.radians(10.0)
    print(f"Ran {args.num_envs} pendulums from the hanging pose for {args.seconds:.0f} seconds. "
          f"(delay {args.delay:.0f} ms, friction x{args.friction:.1f}, sensor noise {'on' if args.sensor_noise else 'off'})", flush=True)
    print(f"  Pendulums that stood up: {int(stood.sum())} ({100.0 * stood.float().mean():.0f} %)", flush=True)
    if stood.any():
        print(f"  Time to stand up: mean {stood_at[stood].mean():.2f} s, slowest {stood_at[stood].max():.2f} s", flush=True)
    print(f"  Pendulums standing at the end: {int(still_up.sum())}", flush=True)
    print(f"  Farthest arm angle: mean {math.degrees(max_arm.mean()):.0f}°, max {math.degrees(max_arm.max()):.0f}°", flush=True)
env.close()
app.close()
