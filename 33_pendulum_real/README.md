# 33. PinkLAB Rotary Inverted Pendulum 2: Retraining with Delay · Friction · Sensor Noise — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [32. PinkLAB Rotary Inverted Pendulum](../32_pinklab_pendulum/README.md).


## 1. The Gap Between Simulation and the Real Device

### The simulation of Lesson 32

- A command reached the arm the moment it was sent.
- The policy received the exact angles and speeds of the arm and the pendulum.
- All 4,096 pendulums had exactly the same friction.

### The real device

| What the real device has | Contents |
|---|---|
| Delay | Tens of ms until a command reaches the arm through communication and the motor |
| Pendulum angle sensor | 12 bit. A resolution of one turn divided into 4,096 counts (0.088°), plus noise |
| Pendulum speed | There is no speed sensor. Computed by dividing the angle difference by time |
| Arm angle | The arm is not measured. The number of steps sent to the motor is counted (1,600 steps per turn) |
| Friction | Differs from device to device and from day to day |

- The resolution, the step count, and the fact that the delay is tens of ms are written in the handover material of the team that built the device. They were not measured on the real device in this lesson.

### The order of this lesson

- ① Evaluate the policy of Lesson 32 under imperfect conditions.
- ② Train again with the imperfections included.
- ③ Compare the two policies under the same conditions.

## 2. Three Things Added to the Environment

- `32_pinklab_pendulum/pendulum_env.py` has three settings. In Lesson 32 they were all off.

### Settings

```python
delay_range = (0.0, 0.0)      # delay until the command reaches the arm [s]
friction_range = (1.0, 1.0)   # scale multiplied to the pendulum friction
sensor_noise = False          # sensor resolution · noise, speed from angle differences
```

- A value given as a range is drawn **once per environment** at the start of an episode.

### Delay

```python
self.accel_history = torch.roll(self.accel_history, 1, dims=1)
self.accel_history[:, 0] = self.action * MAX_ACCEL
accel = self.accel_history[self.rows, self.delay_steps]
```

- The 32 most recent commands are remembered. They are shifted back by one slot on every physics step (1/700 s).
- The arm is given not the current command but the command from `delay_steps` slots ago. 28 slots are 40 ms.

### Friction

```python
friction = self.friction_scale * (-VISCOUS * speed - COULOMB * torch.tanh(speed / 0.05))
```

- The friction formula of Lesson 32 is multiplied by a scale that differs per environment.

### Sensor: pendulum

```python
theta = torch.round(theta / ENCODER_STEP) * ENCODER_STEP + ENCODER_NOISE * torch.randn_like(theta)
difference = theta - self.measured_angle
difference = torch.atan2(torch.sin(difference), torch.cos(difference))
pendulum_speed = difference / self.step_dt
```

- The angle is rounded to the resolution and noise (0.002 rad) is added.
- The speed is "this angle - the previous angle" divided by the control period. The noise of the angle shows up larger in the speed.

### Sensor: arm

```python
arm_angle = torch.floor(self.arm_angle_command / MOTOR_STEP) * MOTOR_STEP
arm_speed = self.arm_speed_command
```

- Instead of the actual arm angle, the angle counted by accumulating the commands sent to the motor is given.

### The reward stays the same

- The reward is computed with the exact values of the simulator. What changes is **what the policy sees** and **when the arm moves**.

## 3. Testing the Policy of Lesson 32

### Evaluating with a 40 ms delay and sensor noise

```bash
cd ~/nvidia-dli-lecture
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py --headless --num_envs 256 --seconds 8 --delay 40 --sensor_noise --checkpoint work/pendulum_logs/myfolder/model_599.pt
```

- Give `--checkpoint` the policy trained in Lesson 32.
- `--delay` is in ms, and `--friction` is a scale.

### Result

```text
Ran 256 pendulums from the hanging pose for 8 seconds. (delay 40 ms, friction x1.0, sensor noise on)
  Pendulums that stood up: 0 (0 %)
  Pendulums standing at the end: 9
  Farthest arm angle: mean 108°, max 117°
```

- Not a single one is stood up. This is the policy that stood up all 256 when there was no delay.

### Changing the conditions one at a time

| Condition | Pendulums that stood up (out of 256) | Time to stand up (mean) |
|---|---|---|
| Nothing added | 256 | 1.43 s |
| Sensor noise only | 256 | 1.49 s |
| Delay 20 ms only | 256 | 2.84 s |
| Delay 20 ms + sensor noise | 173 (68 %) | 4.45 s |
| Delay 40 ms only | 0 | — |
| Delay 40 ms + sensor noise | 0 | — |
| Friction x0.5 only | 256 | 1.27 s |
| Friction x1.5 only | 256 | 1.62 s |

### What is the weak point

- It is the **delay**. At 20 ms it becomes twice as slow, and at 40 ms it collapses.
- With half or 1.5 times the friction, all of them still stand up. Sensor noise alone does not make it collapse either.
- The policy learned on the assumption that "commands arrive at once". When they arrive late, the fine adjustments at the moment of standing up fall out of step.

## 4. Training Again with the Imperfections

### Domain randomization

- In Lesson 27 the lighting and the object positions were changed for every image. That was to keep the model from memorizing one condition.
- Here the **physical values** are changed for every environment. This keeps the policy from memorizing one delay and one friction.

### Training command

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/train.py --headless --realistic --max_iterations 2000
```

- `--realistic` turns on delay 0 to 40 ms, friction 0.5 to 1.5 times, and sensor noise.
- `_realistic` is appended to the name of the result folder.

### Time taken

```text
              Mean episode upright: 0.9227
Training time: 1631 s
```

- 27 minutes 11 seconds for 2,000 iterations on the lesson PC. Another Isaac Sim window was open for a few minutes during training, so it would be a little shorter when run alone.

### Training curve

- Lesson 32 passed 0.9 at about iteration 250. Here it takes 600. It is a harder problem.
- **It collapses badly near iteration 1,000** and then comes back up. Training does not always only get better.

### 600 iterations were not enough

- At first it was trained for only 600 iterations, as in Lesson 32. The uprightness ended at 0.77, and with a 40 ms delay only 3 of 256 stood up.
- The curve above is the same command run again for 2,000 iterations. In this run, the policy of iteration 500 already stood up all 256.
- The result of training differs on every run. This environment does not fix the random seed.

## 5. Choosing a Policy

### Intermediate policies: delay 40 ms + sensor noise

```bash
~/IsaacLab/isaaclab.sh -p 32_pinklab_pendulum/play.py --headless --num_envs 256 --seconds 8 --delay 40 --sensor_noise --checkpoint work/pendulum_logs/myfolder_realistic/model_800.pt
```

| Policy | Pendulums that stood up (out of 256) | Time to stand up (mean) | Farthest arm angle (mean / max) |
|---|---|---|---|
| `model_500.pt` | 256 | 2.66 s | 74° / 124° |
| `model_600.pt` | 252 | 2.94 s | 90° / 126° |
| `model_700.pt` | 256 | 2.01 s | 88° / 126° |
| `model_800.pt` | 256 | 1.88 s | 84° / 128° |
| `model_900.pt` | 0 | — | 130° / 130° |
| `model_1000.pt` | 0 | — | 130° / 130° |
| `model_1500.pt` | 144 | 3.08 s | 105° / 130° |
| `model_1999.pt` | 256 | 2.35 s | 130° / 130° |

### The last one is not the best

- `model_900` and `model_1000` do not stand up a single one. This is when the curve collapsed.
- The last one, `model_1999`, stands up all of them, but **every pendulum sends the arm to 130°**. This motion goes beyond the limit (125°) and hits the brake. It would be hard to use on the real device.
- So several policies are saved, evaluated, and one is chosen.

### Three policies under several conditions

| Condition | `model_500` | `model_800` | `model_1999` |
|---|---|---|---|
| Nothing added | 256 | 256 | 256 |
| Delay 20 ms + sensor noise | 256 | 256 | 242 |
| Delay 40 ms + sensor noise | 256 | 256 | 256 |
| Delay 40 ms + sensor noise + friction x0.5 | 56 | 249 | 256 |
| Delay 40 ms + sensor noise + friction x1.5 | 254 | 256 | 256 |

### Choosing model_800

- `model_500` is weak when the friction is low (56).
- `model_1999` stands them up evenly but sends the arm to the limit.
- `model_800` stands up 249 (97 %) or more under every condition, and the mean arm angle is 67 to 108°.
- However, even with `model_800` the maximum arm angle is 127 to 129° under the four conditions with imperfections. Some of the 256 reach the limit.

## 6. Comparing the Two Policies

### Under the same conditions

| Condition | Policy of Lesson 32 | `model_800` of this lesson |
|---|---|---|
| Nothing added | 256, 1.43 s | 256, 2.12 s |
| Delay 20 ms + sensor noise | 173, 4.45 s | 256, 1.76 s |
| Delay 40 ms + sensor noise | 0 | 256, 1.88 s |

- Without imperfections, the policy of Lesson 32 is faster (1.43 s versus 2.12 s). This is because it learned by seeing only that condition.
- With a delay, this is reversed. The policy that learned through many conditions does not collapse under any of them.

### 8 seconds with a 40 ms delay

- Left (policy of Lesson 32): the pendulum gets near the top but cannot be caught and keeps rotating.
- Right (`model_800`): it stands up at 2.5 seconds and holds while wobbling within ±5°.
- The arm on the right stays near -50°, not at the center. This was also seen in Lesson 32.

## 7. Limits

### What was not done in this lesson

- **It was not tested on the real device.** Everything so far is a comparison inside the simulation.
- The problem of the arm reaching the limit was not solved. An option that increases the penalty for the arm being off center (`--arm_center_weight`, default 0.02) is provided, but training with other values was not tried.
- The training is the result of one run (2,000 iterations). Running it again can change when it collapses and which policy numbers are good.

### Differences from the policy used at the exhibition

- The policy used at the exhibition randomized more things. The handover material says that how late the arm follows a command, the sensor offset, and even the magnitude of gravity were given as ranges.
- Training was also done for thousands of iterations over several stages. The environment of this lesson carries over only three of those.

## 8. Summary

### What was seen in this lesson

- The policy that learned in the ideal simulation could not stand up a single pendulum with a 40 ms delay.
- The policy that learned with delay · friction · sensor noise varied per environment stood up all 256 under the same condition.

### What to remember

- **Domain randomization**: values that can differ on the real device are given as ranges for learning.
- It is a harder problem, so training takes longer and sometimes collapses on the way.
- **The last policy is not the best.** Save several, evaluate them under several conditions, and choose.
- Do not look only at "stood up". Also look at motions that would be a problem on the real device, such as whether the arm reaches the limit.

### Next lesson

- Make the quadruped robot ANYmal walk. It is a task with 11 reward terms.
