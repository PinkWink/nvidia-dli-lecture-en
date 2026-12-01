# 31. A Closer Look at Cartpole: Playback, Training Curves, Task Code — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [30. First Reinforcement Learning](../30_cartpole_train/README.md).


## 1. Playing Back the Policy

### From train to play

```bash
cd ~/Cartpole
~/IsaacLab/isaaclab.sh -p scripts/skrl/play.py --task=Template-Cartpole-v0 --num_envs=32
```

```text
[INFO] Loading experiment from directory: /home/myname/Cartpole/logs/skrl/cartpole_direct
```

- In the training command, `train.py` was changed to `play.py`. `--num_envs=32` starts only 32 robots.
- It automatically picks `best_agent.pt` of the most recent training folder. To use another one, add `--checkpoint <file path>`.
- Playback is not training. The policy does not change and no record is left.

### The playback screen

- Close the Simulation Settings window and zoom out with the wheel to see the 32 robots.

- When a pole tilts, the cart moves that way and stands it up again.
- Every 5 seconds it restarts from a random pose, so the balancing keeps being shown.

### Quitting

- Playback does not end by itself. Press `Ctrl` + `C` in the terminal.

## 2. Training Curves: TensorBoard

### Starting it

```bash
~/IsaacLab/isaaclab.sh -p -m tensorboard.main --logdir logs/skrl/cartpole_direct
```

```text
TensorBoard 2.21.0 at http://localhost:6006/ (Press CTRL+C to quit)
```

- Open `http://localhost:6006/` in a web browser. TensorBoard is already included in the Python of Isaac Sim.

### The first screen

- One **Run** on the left is one training run. If you trained several times, they are drawn on top of each other as lines of different colors.
- The horizontal axis is the step (0 to 4,800).

### Filtering with Total

- Typing `Total` in the **Filter tags** box at the top leaves the two most important graphs.
- **Episode / Total timesteps (mean)**: the mean episode length. The maximum is 300 (lasting the full 5 seconds).
- **Reward / Total reward (mean)**: the mean of the episode reward sum.

### Reading the curves

| Step | Episode length | Reward sum | Randomness of the action |
|---|---|---|---|
| 48 | 31.6 | -1.14 | 1.00 |
| 960 | 15.2 | 0.00 | 0.66 |
| 1,920 | 225.9 | 3.53 | 0.33 |
| 2,400 | 291.8 | 4.64 | 0.29 |
| 4,800 | 291.8 | 4.73 | 0.14 |

- These values were read from the training run of November 20, 2026 on the lesson PC.
- **At first the length actually gets shorter** (31.6 → 15.2). This is when the cart is pushed hard, leaves the rail, and the episode ends early.
- Between steps 1,000 and 2,400 the policy finds how to balance the pole, and the length and the reward rise quickly.
- **Policy / Standard deviation** is how randomly the policy tries to move. It dropped from 1.0 to 0.14. It shrinks as the policy becomes more certain.

### Viewing each reward term

- Filtering with `Episode_Reward` shows a separate graph for each reward term.
- When training behaves strangely, this is where you find which term is the problem.

## 3. Task Code: The Big Picture

### Opening the files

```bash
cd ~/Cartpole/source/Cartpole/Cartpole/tasks/manager_based/cartpole
ls
```

| File | Contents |
|---|---|
| `cartpole_env_cfg.py` | Scene · action · observation · reset · reward · termination |
| `mdp/rewards.py` | The one reward function specific to this task |
| `__init__.py` | Registers the task name `Template-Cartpole-v0` |
| `agents/skrl_ppo_cfg.yaml` | PPO settings |

- Open `cartpole_env_cfg.py` in an editor (VS Code, gedit, etc.).

### Elements of reinforcement learning and the configuration classes

- There is one class for each element of the loop diagram of Lesson 29. This is the **Manager-Based** style.

### The tables printed in the terminal when training starts

```text
[INFO] Action Manager:  <ActionManager> contains 1 active terms.
| Index | Name         | Dimension |
|   0   | joint_effort |         1 |

[INFO] Observation Manager: <ObservationManager> contains 1 groups.
| Active Observation Terms in Group: 'policy' (shape: (4,)) |
|     0      | joint_pos_rel              |    (2,)    |
|     1      | joint_vel_rel              |    (2,)    |

[INFO] Termination Manager:  <TerminationManager> contains 2 active terms.
|   0   | time_out           |   True   |
|   1   | cart_out_of_bounds |  False   |

[INFO] Reward Manager:  <RewardManager> contains 5 active terms.
|   0   | alive       |    1.0 |
|   1   | terminating |   -2.0 |
|   2   | pole_pos    |   -1.0 |
|   3   | cart_vel    |  -0.01 |
|   4   | pole_vel    | -0.005 |
```

- This is the beginning of the training output of Lesson 30 (border lines are shortened). The names and numbers in these tables are exactly the same as in the code below.

## 4. Task Code: One by One

### Action

```python
@configclass
class ActionsCfg:
    joint_effort = mdp.JointEffortActionCfg(asset_name="robot", joint_names=["slider_to_cart"], scale=100.0)
```

- The single number a that the policy outputs goes into the cart joint `slider_to_cart` as a **force of a × 100 N**.
- No force is applied to the pole joint `cart_to_pole`.

### Observation

```python
@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        joint_pos_rel = ObsTerm(func=mdp.joint_pos_rel)
        joint_vel_rel = ObsTerm(func=mdp.joint_vel_rel)

        def __post_init__(self) -> None:
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()
```

- 2 positions + 2 velocities of the two joints = **4 numbers**.
- They are concatenated in the order written. When moving to a real robot, this order must be the same.
- `enable_corruption = False` means no noise is added to the observation.

### Reward

```python
@configclass
class RewardsCfg:
    alive = RewTerm(func=mdp.is_alive, weight=1.0)
    terminating = RewTerm(func=mdp.is_terminated, weight=-2.0)
    pole_pos = RewTerm(
        func=mdp.joint_pos_target_l2,
        weight=-1.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["cart_to_pole"]), "target": 0.0},
    )
    cart_vel = RewTerm(
        func=mdp.joint_vel_l1,
        weight=-0.01,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["slider_to_cart"])},
    )
    pole_vel = RewTerm(
        func=mdp.joint_vel_l1,
        weight=-0.005,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["cart_to_pole"])},
    )
```

| Term | Weight | Meaning |
|---|---|---|
| `alive` | +1.0 | Added every time while alive. Lasting long is the goal itself |
| `terminating` | -2.0 | Subtracted when the cart leaves the rail and the episode ends |
| `pole_pos` | -1.0 | Subtracted more the farther the pole angle is from 0 (upright). **The key term** |
| `cart_vel` | -0.01 | Subtracted a little when the cart is fast |
| `pole_vel` | -0.005 | Subtracted a little when the pole rotates fast |

- The value actually added is "function value × weight × 1/60 s". So the reward sum of an episode that lasts the full 5 seconds is near 5, not 300 (4.73 in the table above).

### One reward function: mdp/rewards.py

```python
def joint_pos_target_l2(env: ManagerBasedRLEnv, target: float, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    joint_pos = wrap_to_pi(asset.data.joint_pos[:, asset_cfg.joint_ids])
    return torch.sum(torch.square(joint_pos - target), dim=1)
```

- It wraps the pole angle to -π to π and returns (angle - target)².
- This function computes **all 4,096 robots at once**. `joint_pos` is a tensor with 4,096 rows, and there is no loop. This is why it is computed in parallel on the GPU.
- The other functions such as `is_alive` are provided in common by Isaac Lab. List them like this.

```bash
grep -n "^def " ~/IsaacLab/source/isaaclab/isaaclab/envs/mdp/rewards.py
```

```text
32:def is_alive(env: ManagerBasedRLEnv) -> torch.Tensor:
37:def is_terminated(env: ManagerBasedRLEnv) -> torch.Tensor:
...
149:def joint_vel_l1(env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
```

### Termination

```python
@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    cart_out_of_bounds = DoneTerm(
        func=mdp.joint_pos_out_of_manual_limit,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["slider_to_cart"]), "bounds": (-3.0, 3.0)},
    )
```

- The episode ends after 5 seconds. `time_out=True` marks it as "not a failure, the time just ran out".
- The episode ends when the cart goes beyond ±3 m. This is a failure and receives the `terminating` penalty.
- The pole falling over does not end the episode by itself.

### Reset

```python
@configclass
class EventCfg:
    reset_cart_position = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=["slider_to_cart"]),
            "position_range": (-1.0, 1.0),
            "velocity_range": (-0.5, 0.5),
        },
    )
    reset_pole_position = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=["cart_to_pole"]),
            "position_range": (-0.25 * math.pi, 0.25 * math.pi),
            "velocity_range": (-0.25 * math.pi, 0.25 * math.pi),
        },
    )
```

- This runs when an environment whose episode has ended is placed again.
- The cart starts randomly within ±1 m and the pole within ±45°. Always starting from the same pose gives a policy that is good only at that pose.

### Scene

```python
@configclass
class CartpoleSceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg(size=(100.0, 100.0)))
    robot: ArticulationCfg = CARTPOLE_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
    dome_light = AssetBaseCfg(
        prim_path="/World/DomeLight",
        spawn=sim_utils.DomeLightCfg(color=(0.9, 0.9, 0.9), intensity=500.0),
    )
```

- Only one ground and one light are created, and all environments share them.
- `{ENV_REGEX_NS}/Robot` is cloned once per environment: `/World/envs/env_0/Robot`, `env_1/Robot`, …
- `CARTPOLE_CFG` is the Cartpole robot configuration included in Isaac Lab (USD file, initial pose, actuators).

### Putting it together, and time

```python
@configclass
class CartpoleEnvCfg(ManagerBasedRLEnvCfg):
    scene: CartpoleSceneCfg = CartpoleSceneCfg(num_envs=4096, env_spacing=4.0)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    events: EventCfg = EventCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()

    def __post_init__(self) -> None:
        self.decimation = 2
        self.episode_length_s = 5
        self.viewer.eye = (8.0, 0.0, 5.0)
        self.sim.dt = 1 / 120
        self.sim.render_interval = self.decimation
```

- `num_envs=4096`, `env_spacing=4.0`: 4,096 robots, 4 m apart. `--num_envs` on the command line overrides this value.
- `sim.dt = 1/120`, `decimation = 2`: physics runs 120 times per second, the policy once every two of those = 60 times per second.
- `episode_length_s = 5`: an episode is at most 5 seconds = 300 decisions.
- `viewer.eye = (8, 0, 5)`: the camera position of the window. This is why only a few robots were seen, large, at first in Lesson 30.

### Registering the task: __init__.py

```python
gym.register(
    id="Template-Cartpole-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.cartpole_env_cfg:CartpoleEnvCfg",
        "skrl_cfg_entry_point": f"{agents.__name__}:skrl_ppo_cfg.yaml",
    },
)
```

- `--task=Template-Cartpole-v0` is this `id`.

## 5. Training Settings: skrl_ppo_cfg.yaml

| Item | Value | Meaning |
|---|---|---|
| `seed` | 42 | Random seed. The same seed gives the same result |
| `models.policy.network.layers` | [32, 32] | Policy network: observation 4 → 32 → 32 → action 1 |
| `agent.rollouts` | 32 | Number of steps collected before the policy is updated |
| `agent.learning_epochs`, `mini_batches` | 8, 8 | How many times, and in how many pieces, the collected experience is used for an update |
| `agent.discount_factor` | 0.99 | How much rewards in the far future matter |
| `agent.learning_rate` | 5e-4 | How large one update is |
| `trainer.timesteps` | 4800 | Training length |

- The policy is updated once every time 32 steps × 4,096 robots = 131,072 experiences are collected. With 4,800 steps that is 150 updates.

## 6. Things to Try

- Reduce `bounds` in `TerminationsCfg` to `(-2.0, 2.0)`, train again, and compare the curves.
- What does it learn if the `pole_pos` weight in `RewardsCfg` is changed to `0.0`? Train and then play it back.
- These two were not run in this lesson. Check the results yourself.

## 7. Summary

- View the trained policy with `play.py`, and read the curves with TensorBoard.
- A Manager-Based task lists **action · observation · reward · termination · reset · scene** as configuration classes.
- A reward function is a tensor operation that computes all environments at once.
- When training behaves strangely, look at the graph of each reward term.

### Next lesson

- Apply the same flow to a robot that exists in the real world: the rotary inverted pendulum made by PinkLAB.
