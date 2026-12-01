# 34. Making a Quadruped Robot Walk: ANYmal Locomotion Training — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [33. PinkLAB Rotary Inverted Pendulum 2](../33_pendulum_real/README.md).


## 1. The Task

### Walking by following a velocity command

- Task name: `Isaac-Velocity-Flat-Anymal-C-v0`. Flat ground, Manager-Based style.
- The robot receives a "forward/backward velocity, sideways velocity, turning rate" command and learns to walk at that velocity.

### Episode

- An episode is 20 seconds. The policy acts every 0.02 seconds, so it is at most 1,000 steps.
- When the base touches the ground, the robot is considered fallen and the episode ends.

### Comparison with the lessons so far

| | Cartpole | PinkLAB pendulum | ANYmal |
|---|---|---|---|
| Observation | 4 | 6 | 48 |
| Action | 1 | 1 | 12 |
| Reward terms | 5 | 5 | 11 |
| Training time (without a window) | 36 s | 7 min 54 s | 2 min 54 s |
| Task code | Generator | Written by hand | Included in Isaac Lab |

- The numbers are larger but the flow is the same: training → curves → playback.

## 2. Training

### Training command

```bash
cd ~/IsaacLab
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py --task Isaac-Velocity-Flat-Anymal-C-v0 --headless
```

- It uses rsl_rl, the same learning library as Lesson 32. This is the training script included in Isaac Lab.
- The first run takes longer because the robot model is downloaded.

### Tables printed at the start: observation

```text
| Active Observation Terms in Group: 'policy' (shape: (48,)) |
|     0     | base_lin_vel                    |    (3,)   |
|     1     | base_ang_vel                    |    (3,)   |
|     2     | projected_gravity               |    (3,)   |
|     3     | velocity_commands               |    (3,)   |
|     4     | joint_pos                       |   (12,)   |
|     5     | joint_vel                       |   (12,)   |
|     6     | actions                         |   (12,)   |
```

### 48 observations

| Term | Count | Meaning |
|---|---|---|
| `base_lin_vel`, `base_ang_vel` | 3 + 3 | Linear and angular velocity of the base |
| `projected_gravity` | 3 | Direction of gravity seen from the base. How much the body is tilted |
| `velocity_commands` | 3 | **Velocity command** |
| `joint_pos`, `joint_vel` | 12 + 12 | Angles and velocities of the 12 leg joints |
| `actions` | 12 | Previous action |

### 12 actions

```text
|  Active Action Terms (shape: 12)   |
|   0    | joint_pos   |          12 |
```

- These are the **target angles** of the 12 leg joints.
- Cartpole output a force and the pendulum an acceleration. Here the policy outputs target angles, and the joint actuators follow those angles.

### Tables printed at the start: reward

```text
|   0   | track_lin_vel_xy_exp |      1.0 |
|   1   | track_ang_vel_z_exp  |      0.5 |
|   2   | lin_vel_z_l2         |     -2.0 |
|   3   | ang_vel_xy_l2        |    -0.05 |
|   4   | dof_torques_l2       | -2.5e-05 |
|   5   | dof_acc_l2           | -2.5e-07 |
|   6   | action_rate_l2       |    -0.01 |
|   7   | feet_air_time        |      0.5 |
|   8   | undesired_contacts   |     -1.0 |
|   9   | flat_orientation_l2  |     -5.0 |
|   10  | dof_pos_limits       |      0.0 |
```

- There are 11 reward terms. The next three parts read them in groups.

### Reward ①: what to do (added terms)

| Term | Weight | Meaning |
|---|---|---|
| `track_lin_vel_xy_exp` | 1.0 | Added more the closer to the commanded forward/backward · sideways velocity |
| `track_ang_vel_z_exp` | 0.5 | Added more the closer to the commanded turning rate |
| `feet_air_time` | 0.5 | Added when a foot is lifted long enough. So that the feet are not dragged |

### Reward ②: posture (subtracted terms)

| Term | Weight | Meaning |
|---|---|---|
| `lin_vel_z_l2` | -2.0 | The base bounces up and down |
| `ang_vel_xy_l2` | -0.05 | The base rocks forward/backward · sideways |
| `flat_orientation_l2` | -5.0 | The base is tilted |
| `undesired_contacts` | -1.0 | A thigh touches the ground |

### Reward ③: smoothly (subtracted terms)

| Term | Weight | Meaning |
|---|---|---|
| `dof_torques_l2` | -2.5e-05 | The joint torque is large |
| `dof_acc_l2` | -2.5e-07 | A joint moves abruptly |
| `action_rate_l2` | -0.01 | The action changes abruptly |
| `dof_pos_limits` | 0.0 | The weight is 0, so it is not used now |

### Why the reward is written this way

- "Walking well" is not written as one formula. It is written as **the sum of many small terms**.
- As seen in Lesson 32, adding or removing one term changes the result. These 11 are the outcome of such trial and error.

### Termination

```text
|   0   | time_out     |   True   |
|   1   | base_contact |  False   |
```

- The episode ends after 20 seconds, or when the base touches the ground.

### When training ends

```text
                       Computation: 173521 steps/s (collection: 0.514s, learning 0.052s)
                       Mean reward: 21.24
               Mean episode length: 982.10
                   Total timesteps: 29491200
Training time: 174.28 seconds
```

- Lesson PC (RTX 5060 Ti 16 GB): 2 minutes 54 seconds for 300 iterations.
- Episode length 982 (maximum 1,000): the robot lasts the 20 seconds almost without falling.

### How much walking is that

- 29.49 million steps × 0.02 s = about 6.8 days of walking for one robot.
- The result is saved in `logs/rsl_rl/anymal_c_flat/<date_time>/`.
- The policy files are `model_0.pt` … `model_299.pt`, one every 50 iterations.

## 3. Training Curves

### Four graphs

- From the left: reward, episode length, difference from the commanded velocity, and the fraction of episodes that ended by falling.

### In numbers

| Iteration | Reward | Episode length | Velocity error [m/s] | Fraction ended by falling |
|---|---|---|---|---|
| 30 | -3.34 | 224 | 0.33 | 0.74 |
| 60 | 0.40 | 184 | 0.15 | 0.99 |
| 90 | 8.65 | 786 | 0.39 | 0.80 |
| 120 | 14.24 | 956 | 0.36 | 0.24 |
| 200 | 19.35 | 963 | 0.24 | 0.05 |
| 299 | 21.24 | 982 | 0.22 | 0.05 |

### Reading the curves

- **Iterations 0 to 60**: almost all fall (fall fraction 0.99).
- **Iterations 60 to 120**: it learns not to fall. The episode length rises close to 1,000.
- **After iteration 120**: falls drop to 5 %, and the difference from the commanded velocity drops to 0.22 m/s.

### Viewing it yourself with TensorBoard

```bash
./isaaclab.sh -p -m tensorboard.main --logdir logs/rsl_rl/anymal_c_flat
```

- Open `http://localhost:6006/` in a browser (Lesson 31).

## 4. Watching Training in a Window

### Training for only 30 iterations

```bash
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py --task Isaac-Velocity-Flat-Anymal-C-v0 --max_iterations 30 --run_name gui
```

- Without `--headless` a window opens. `--max_iterations 30` runs only 30 iterations.
- The result is saved separately in a folder whose name ends with `_gui`.

### The screen during training

- For the first few dozen iterations the robots flail their legs and collapse.
- The green arrow is the commanded velocity, and the blue arrow is the actual velocity.

### Train without a window

- Opening a window slows down the computation.
- So train with `--headless` and check with playback.

## 5. Playback

### Finding the training folder

```bash
ls logs/rsl_rl/anymal_c_flat/
```

```text
2026-11-20_11-09-35
```

- Check the name of the folder of the 300-iteration run. On your PC the date and time are different.

### Playback command

```bash
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/play.py --task Isaac-Velocity-Flat-Anymal-C-Play-v0 --num_envs 32 --load_run 2026-11-20_11-09-35
```

- Give `--load_run` the folder name seen above.
- Without it, the most recent folder is used. If the `_gui` run of section 4 (30 iterations) was done later, that one is loaded and the robot cannot walk properly.

### The -Play- task

- A task name with `-Play-` is the playback version of the same task.
- There are fewer robots, and noise and pushes are turned off.

### How it walks

- When the green (command) and blue (actual) arrows almost overlap, the robot is walking as commanded.

### Animation

### The exported policy

```bash
ls logs/rsl_rl/anymal_c_flat/2026-11-20_11-09-35/exported
```

```text
policy.onnx  policy.pt
```

- Playback saves the policy in two formats. These are files to be loaded outside the training environment (for example, on the computer of a real robot).

### About the screenshots

- The screens and animations of sections 4 · 5 were captured on the lesson PC in October 2026 with the same task · the same commands.
- The tables, numbers, and training curves are the results of training again on November 20, 2026.
- On that day, playback was checked as far as loading the policy and creating the `exported` folder, and the training with a window of section 4 was not run again.

## 6. Things to Try

### Three things

- How do the time and the final reward change when training with `--num_envs 1024`?
- Add `--checkpoint model_50.pt` and play back the policy of iteration 50. Which point of the training curve does it look like?
- Another quadruped robot: `Isaac-Velocity-Flat-Unitree-Go2-v0`.
- These three were not run in this lesson.

## 7. Summary

### Through the three tasks

- Cartpole (balance) → PinkLAB pendulum (swing up and balance, imperfections of the real device) → ANYmal (walking).
- Even as the task grows, the structure is the same. Observation · action · reward · termination · reset, and thousands of robots running at once.

### What to remember

- A complex motion such as walking is written as **the sum of many reward terms**.
- Train without a window, and check with playback.
- Playback produces a policy file that can be used outside.
