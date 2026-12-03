# 32. PinkLAB Rotary Inverted Pendulum: Standing It Up with a Reward You Design — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [31. A Closer Look at Cartpole](../31_cartpole_code/README.md).

| File |
|---|
| [pendulum_env.py](pendulum_env.py) |
| [play.py](play.py) |
| [ppo_cfg.py](ppo_cfg.py) |
| [train.py](train.py) |

## 1. The Rotary Inverted Pendulum

### What it is

- A motor turns the **arm** horizontally. The **pendulum** at the end of the arm has no motor and rotates freely.
- The arm is swung well to bring the hanging pendulum up (swing-up), and then keeps it upright (balance).
- It is a device that PinkLAB built for real and ran at exhibitions. This lesson uses the simulation model of that device.

### Differences from Cartpole

| | Cartpole (Lessons 30 to 31) | Rotary inverted pendulum |
|---|---|---|
| What moves | The cart, in a straight line | The arm, in a circle |
| Initial pose | Pole within ±45° of the top | Pendulum **hanging down** |
| What to do | Balance | Swing up + balance |
| Action | Force pushing the cart | Angular acceleration of the arm |
| Task code | Made by the generator | **Written by hand** |
| Style | Manager-Based | Direct |
| Learning library | skrl | rsl_rl |

### What is hard

- Unlike Cartpole, which only has to balance, it first has to **take a long way around**. To bring the pendulum up, it first has to swing the other way. This is why reward design becomes important.

### Matched to the real device

| Item | Real device | Simulation |
|---|---|---|
| Arm drive | Stepper motor. The computer sends an angular acceleration, which is integrated to a speed | The same calculation. The arm follows the given speed exactly |
| Size of the action | Angular acceleration ±150 rad/s², speed ±5 rad/s | Same |
| Arm limit | Brake beyond ±125° | Same |
| Pendulum friction | Values measured from how it stops after being swung | Those values applied as a torque |
| Control period | 58.33 Hz | Physics 700 Hz ÷ 12 |

- The numbers above are the values written in the handover material of the team that built the device. They were not measured again on the real device in this lesson.

## 2. Setup

### Checking the files

```bash
cd ~/nvidia-dli-lecture
git pull
ls 32_pinklab_pendulum 32_pinklab_pendulum/model
```

```text
32_pinklab_pendulum:
model  pendulum_env.py  play.py  ppo_cfg.py  README.md  train.py

32_pinklab_pendulum/model:
configuration  model_v3_nodisc.usd
```

| File | Contents |
|---|---|
| `model/model_v3_nodisc.usd` | Simulation model of the pendulum |
| `pendulum_env.py` | **Task**: observation · action · reward · termination · reset |
| `ppo_cfg.py` | PPO settings |
| `train.py`, `play.py` | Training · playback |

- The Isaac Lab installation of Lesson 29 (including rsl_rl) must be done.

### Opening the model

- This is `model_v3_nodisc.usd` opened in Isaac Sim. The pink bar is the pendulum, and the gray block above it is the arm.
- `ViewLight` in the Stage is a light added to take the picture and is not in the model.

### Structure of the model

| Name | Role |
|---|---|
| `base` | Body fixed to the ground |
| `arm` | The arm turned by the motor. Joint `base_to_arm` |
| `pendulum` | The pendulum at the end of the arm. Joint `arm_to_pendulum` (rotates without limit) |

- Like the Carter of Lesson 8, it is a model imported from URDF.

## 3. Writing the Task

- This is what is written in `pendulum_env.py`. The code is read in section 7.

### 1 action

- The number a (-1 to 1) that the policy outputs → arm angular acceleration 150 · a rad/s².
- The angular acceleration is accumulated over time into a speed (clipped at ±5 rad/s), and the arm turns at that speed.

### 6 observations

| Order | Value |
|---|---|
| 1 | Arm angle φ |
| 2, 3 | sin, cos of the pendulum angle θ (θ = 0 is upright) |
| 4 | Arm speed |
| 5 | Pendulum speed |
| 6 | Previous action |

- The pendulum can make any number of turns. If the angle is given as it is, the value jumps from 180° to -180°. Given as sin and cos, the value is continuous.

### Termination

- An episode ends only after 8 seconds. It does not end when the pendulum falls or when the arm reaches the limit.

### Reset

- In training the pendulum starts **anywhere in a full turn**. Environments that start near the upright pose learn to balance, and environments that start from the hanging pose learn to swing up.

### Reward (first version)

```text
reward = uprightness - 0.02 × arm_angle² - 0.001 × arm_speed² - 0.01 × (change of action)²
uprightness = (1 + cos θ) / 2        1 when upright, 0 when hanging
```

- It is the same idea as `pole_pos` of Cartpole. The closer the pendulum is to the top, the higher the score.
- The other three terms mean "the arm near the center, slowly, smoothly".

## 4. First Training: Failure

### 300 iterations without the energy term

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/train.py --headless --energy_weight 0 --max_iterations 300
```

- `--energy_weight 0` is the first version above. It takes 4 minutes 10 seconds on the lesson PC.

### The last output of training

```text
                       Mean reward: 233.25
               Mean episode length: 466.00
              Mean episode upright: 0.5193
Training time: 250 s
```

- `Mean episode upright` is the mean of the "uprightness". It stays near 0.5 (0.52 at the end).

### Evaluating from the hanging pose

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py --headless --num_envs 256 --seconds 8
```

- `play.py` loads the most recently trained policy and starts every pendulum from the hanging pose.
- The criterion for "stood up" is that the pendulum stayed within ±10° of upright for 1 second.

### Evaluation result

```text
Ran 256 pendulums from the hanging pose for 8 seconds. (delay 0 ms, friction x1.0, sensor noise off)
  Pendulums that stood up: 0 (0 %)
  Pendulums standing at the end: 9
  Farthest arm angle: mean 77°, max 77°
```

- **Not a single one stood up.** The 9 counted as standing at the end only happened to pass within ±10° at that moment.

### Why it failed

- To bring up the hanging pendulum, it must be swung first. But while it swings only a little, the "uprightness" hardly rises, and only the penalty for moving the arm accumulates.
- The policy cannot get out of "staying still is better". The mean of about 0.5 seems to be the result of balancing only the environments that started near the top. (This agrees with the evaluation, where none was stood up from the hanging pose. However, the environments that started near the top were not counted separately.)
- This problem did not exist in Cartpole. Cartpole started near the top from the beginning.

## 5. Fixing the Reward: Energy

### The idea

- A pendulum hanging still has the lowest energy, and a pendulum standing still has a high one. The larger the swing, the higher the energy.
- Add to the reward "the closer the pendulum energy is to **the energy of standing still upright**, the better". Then the score rises even with a small swing. It is like placing steps on the way up.

### Reward (second version)

```text
energy = (kinetic energy + potential energy) scaled so that "standing still = 0, hanging still = -1"
reward = uprightness - 0.5 × |energy| - (penalties for arm angle · arm speed · change of action)
```

### Training for 600 iterations

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/train.py --headless
```

```text
              Mean episode upright: 0.9522
Training time: 498 s
Saved: /home/myname/nvidia-dli-lecture/work/pendulum_logs/2026-12-02_04-44-42
```

- Without options, the weight of the energy term is 0.5 and there are 600 iterations. 8 minutes 18 seconds on the lesson PC (4,096 pendulums, 0.83 seconds per iteration).

### Training curves

- The red line is the first version, and the blue line is with the energy term added.
- The blue line climbs between iterations 50 and 170 (0.5 → 0.9). This is when it finds how to swing up.
- It can also be viewed with TensorBoard: `~/IsaacLab/isaaclab.sh -p -m tensorboard.main --logdir work/pendulum_logs`

### Evaluating from the hanging pose

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py --headless --num_envs 256 --seconds 8
```

### Evaluation result: all stood up

```text
Ran 256 pendulums from the hanging pose for 8 seconds. (delay 0 ms, friction x1.0, sensor noise off)
  Pendulums that stood up: 256 (100 %)
  Time to stand up: mean 1.16 s, slowest 1.18 s
  Pendulums standing at the end: 256
  Farthest arm angle: mean 61°, max 63°
```

### Policies from the middle of training

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py --headless --num_envs 256 --seconds 8 \
    --checkpoint work/pendulum_logs/myfolder/model_100.pt
```

- A policy is saved every 100 iterations during training. Pick one with `--checkpoint` and evaluate it.

### Comparing four policies

| Policy | Pendulums that stood up (out of 256) | Time to stand up (mean) | Farthest arm angle (max) |
|---|---|---|---|
| `model_100.pt` | 0 (0 %) | - | 75° |
| `model_200.pt` | 256 (100 %) | 2.35 s | 83° |
| `model_300.pt` | 256 (100 %) | 1.87 s | 76° |
| `model_599.pt` | 256 (100 %) | 1.16 s | 63° |

- At 200 iterations all of them already stand up. Going on to 600 halves the time to stand up (2.35 s → 1.16 s).
- The arm swing differs from policy to policy (63° to 83° here; the limit is 125°). In another training run on the lesson PC the fastest policy swung the arm as far as 105°. So do not choose a policy only by "stands up fast": look at the arm angle too.

## 6. Playback

### Watching in a window

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py
```

- 16 pendulums start from the hanging pose and stand up. They restart every 8 seconds.
- Close the Simulation Settings window with X. To quit, press `Ctrl` + `C` in the terminal.

### 8 seconds of one pendulum

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py --headless --num_envs 256 --seconds 8 --trace work/pendulum_trace.csv
```

- `--trace` writes the angles and the action of pendulum 0 to a file.

### Pendulum angle · arm angle · action

### Reading the graph

- **0 to 1.2 seconds**: The arm swings widely left and right. The action goes back and forth between +1 and -1. The pendulum swings more and more from ±180° (hanging) and then goes over the top.
- **After 1.2 seconds**: The pendulum stays at 0°. The action is a small value within ±0.06.
- While it stands, the arm stays near the center (0°) and wobbles within about ±8°.

## 7. Reading the Code

- These are the important parts of `32_pinklab_pendulum/pendulum_env.py`. Cartpole listed configuration items (Manager-Based); here the functions are written directly (**Direct**).

### Actuators

```python
actuators={
    "motor": ImplicitActuatorCfg(joint_names_expr=["base_to_arm"], stiffness=0.0, damping=16414.0,
                                 effort_limit_sim=0.14, velocity_limit_sim=50.0),
    "pendulum": ImplicitActuatorCfg(joint_names_expr=["arm_to_pendulum"], stiffness=0.0, damping=0.0),
},
```

- Arm: the force that holds a position (`stiffness`) is 0, and the force that follows a speed (`damping`) is very large. This imitates a stepper motor that follows the given speed exactly.
- Pendulum: both are 0. There is no motor.

### Action: on every physics step

```python
def _apply_action(self):
    accel = self.action * MAX_ACCEL
    arm_angle = self.robot.data.joint_pos[:, self.arm]
    accel = torch.where(arm_angle >= ARM_RAIL, torch.full_like(accel, -MAX_ACCEL), accel)
    accel = torch.where(arm_angle <= -ARM_RAIL, torch.full_like(accel, MAX_ACCEL), accel)
    self.arm_speed_command = (self.arm_speed_command + accel * self.physics_dt).clamp(-MAX_ARM_SPEED, MAX_ARM_SPEED)
    self.robot.set_joint_velocity_target(self.arm_speed_command.unsqueeze(-1), joint_ids=[self.arm])
    speed = self.robot.data.joint_vel[:, self.pendulum]
    friction = -VISCOUS * speed - COULOMB * torch.tanh(speed / 0.05)
    self.robot.set_joint_effort_target(friction.unsqueeze(-1), joint_ids=[self.pendulum])
```

- When the arm goes beyond the limit (±125°), the policy command is discarded and the arm accelerates at maximum the other way.
- The angular acceleration is accumulated into a speed command.
- Friction is applied to the pendulum as a torque. There are two kinds: one proportional to speed and one that follows only the direction.

### Observation

```python
def _get_observations(self) -> dict:
    theta = self.upright_angle()
    observation = torch.stack([
        self.robot.data.joint_pos[:, self.arm],
        torch.sin(theta), torch.cos(theta),
        self.robot.data.joint_vel[:, self.arm],
        self.robot.data.joint_vel[:, self.pendulum],
        self.action,
    ], dim=-1)
    return {"policy": observation}
```

### Reward

```python
def _get_rewards(self) -> torch.Tensor:
    theta = self.upright_angle()
    speed = self.robot.data.joint_vel[:, self.pendulum]
    upright = (1.0 + torch.cos(theta)) / 2.0
    energy = (0.5 * PENDULUM_INERTIA * speed ** 2 + GRAVITY_TORQUE * (torch.cos(theta) - 1.0)) / (2.0 * GRAVITY_TORQUE)
    ...
    return (upright
            - self.cfg.energy_weight * energy.abs().clamp(max=2.0)
            - self.cfg.arm_center_weight * arm_angle ** 2
            - self.cfg.arm_speed_weight * arm_speed ** 2
            - self.cfg.action_rate_weight * (self.action - self.previous_action) ** 2)
```

- The first part of `energy` is the kinetic energy and the second part is the potential energy. It is 0 when standing still upright.
- As in Cartpole, every line computes all 4,096 pendulums at once.

### Termination

```python
def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
    time_out = self.episode_length_buf >= self.max_episode_length - 1
    return torch.zeros_like(time_out), time_out
```

- No episode ends in failure. In a task where penalties accumulate, allowing "ending early" can make the policy learn to end early on purpose.

> **In the video**: all the outputs and tables in this sheet are from the run recorded on December 2, 2026 on the lesson PC. Training is not exactly repeatable, so your numbers will differ a little.

## 8. Summary

### What was done in this lesson

- The task was written by hand: 1 action, 6 observations, reward, termination, reset.
- With the "uprightness" alone, the hanging pendulum could not be brought up (0 %). After adding the **energy term**, all 256 stood up in 1.16 seconds on average.

### What to remember

- A large part of what people do in reinforcement learning is **reward design**. You place steps of score on the way to where you want to go.
- Save several policies, evaluate them, and choose. Look not only at how fast it stands up but also at how far the arm swings.

### Next lesson

- This policy learned only in a simulation where "commands arrive at once and the sensors are exact". See what happens when delay · friction differences · sensor noise are added as on the real device, and train again under those conditions.
