# 52. Training an Arm to Reach a Goal: OpenArm Reach and the Left Arm of PL-2M — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [51. Building an Extension](../51_extension/README.md).

| File |
|---|
| [pl2m_reach_env.py](pl2m_reach_env.py) |
| [play.py](play.py) |
| [reach_samples.py](reach_samples.py) |
| [train.py](train.py) |

## 1. The Arm with Reinforcement Learning

### The result of this lesson

- The colored arrows are the goal, which changes every 4 seconds. The left arm brings its hand to that position and orientation.
- What moves the arm is not MoveIt but a neural network trained for 6 minutes. It gets to within 5.9 mm of the goal on average, and 2.9° in orientation.

### The task: Reach

| | Content |
|---|---|
| Goal | The position and orientation the hand must reach. A new one is drawn every 4 seconds |
| Observation | Angles · velocities of the arm joints, the goal, the previous action |
| Action | Target angles of the seven arm joints |
| Reward | Larger the closer the hand is to the goal and the better the orientation matches |

- It is the same framework as the Cartpole of Lesson 30 and the quadruped walking of Lesson 34. It is the most basic task for a robot arm.
- The NVIDIA course builds this task with a UR10. This lesson does it with OpenArm, the arm of PL-2M.

### Compared with MoveIt of Lesson 42

| | MoveIt (Lesson 42) | Trained policy (this lesson) |
|---|---|---|
| What moves the arm | Plans a path each time | Put in the observation and the action comes out at once |
| Obstacles | Avoids the ones it was told about | Does not know them |
| Error at the fingertip | 1.6 mm (compensated arm) | 5.9 mm |
| Preparation | The robot's configuration files | Set up the task and train for 6 minutes |

- The policy does not know obstacles, because this task had nothing to avoid.
- Picking cups in the booth is rightly done with MoveIt. This lesson moves the same arm in a different way.

### What we build

| File | What it does |
|---|---|
| `pl2m_reach_env.py` | The OpenArm Reach task of Isaac Lab with the robot swapped for PL-2M |
| `reach_samples.py` | Measures the reach of the arm |
| `train.py` · `play.py` | Training · playback and evaluation |

- Sections 2 and 3 use no files and run the task included in Isaac Lab as it is.

## 2. The OpenArm Reach Included in Isaac Lab

### Terminal: training

```bash
cd ~/IsaacLab
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py --task Isaac-Reach-OpenArm-v0 --headless
```

```text
                      Learning iteration 999/1000
                       Computation: 363576 steps/s (collection: 0.218s, learning 0.052s)
                       Mean reward: 0.58
    Metrics/ee_pose/position_error: 0.0107
 Metrics/ee_pose/orientation_error: 0.2536
Training time: 272.47 seconds
```

- Isaac Lab 2.3.2 includes a single-arm OpenArm Reach task. 1,000 updates with 4,096 robots took 4 minutes 32 seconds.
- At the end the position error is 1.07 cm and the orientation error 0.25 rad (14.5°). It is the average over every step during training, so it includes the moments right after the goal changed.

### The task settings

```python
ranges=mdp.UniformPoseCommandCfg.Ranges(
    pos_x=(0.25, 0.35), pos_y=(-0.2, 0.2), pos_z=(0.3, 0.4),
    roll=(-math.pi / 6, math.pi / 6), pitch=(math.pi / 2, math.pi / 2), yaw=(-math.pi / 9, math.pi / 9),
)
```

- The goal is drawn from a box relative to the robot. It is 10 cm deep · 40 cm wide · 10 cm high.
- The orientation is varied by roll ±30° · yaw ±20° from the pose with the hand facing forward (pitch 90°).

### Rewards

| Term | Weight | Meaning |
|---|---|---|
| `end_effector_position_tracking` | -0.2 | Distance between the hand and the goal |
| `end_effector_position_tracking_fine_grained` | +0.1 | Extra score when close (grows within 10 cm) |
| `end_effector_orientation_tracking` | -0.1 | Angle by which the orientation is off |
| `action_rate` · `joint_vel` | -0.0001 → larger | Actions changing abruptly · joints moving fast |

- The two penalties grow as training goes on (Curriculum). First the policy learns to get there, and later to get there smoothly.

## 3. Without the Orientation Reward

### Terminal

```bash
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py --task Isaac-Reach-OpenArm-v0 --headless \
    env.rewards.end_effector_orientation_tracking.weight=0.0
```

- A value starting with `env.` at the end of the command line makes the task run with that setting changed. The file does not need to be edited.

### Result

| | Position error | Orientation error |
|---|---|---|
| Default | 1.1 cm | 14.7° |
| Without the orientation reward | 0.3 cm | 63.6° |

- Without the orientation reward the position matches better and the orientation ends up anywhere. The orientation error of 64° is a value nobody tried to match.
- To match both, the position loses a little. What goes into the reward decides what the policy gives up.

## 4. Switching to PL-2M

### Terminal: setup

```bash
cd ~/nvidia-dli-lecture
git pull
ls work/pl2m/pl2m.urdf
```

- This uses the URDF made in Lesson 37. If it is missing, run `prepare_pl2m.sh` of Lesson 37 first.

### Code: the robot configuration

```python
PL2M_CFG = ArticulationCfg(
    spawn=sim_utils.UrdfFileCfg(
        asset_path=URDF,
        fix_base=True,                                               # only the arm is trained, so the base is fixed to the ground
        merge_fixed_joints=True,
        ...
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        joint_pos={f"openarm_left_joint{i + 1}": value for i, value in enumerate(START)},
    ),
    actuators={
        "arms": ImplicitActuatorCfg(joint_names_expr=["openarm_.*_joint[1-7]"], stiffness=500.0, damping=35.0),         # values of Lesson 39
        ...
    },
)
```

- Isaac Lab takes a URDF directly (`UrdfFileCfg`). It converts it to USD on the first run and uses that from then on.
- The arm gains are the values used in Lesson 39 (500 · 35). The base is fixed to the ground.

### Code: what was changed in the task

```python
class Pl2mReachEnvCfg(ReachEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = PL2M_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.table = None
        self.actions.arm_action = mdp.JointPositionActionCfg(
            asset_name="robot", joint_names=[ARM], scale=0.5, use_default_offset=True)
        self.commands.ee_pose.body_name = HAND
        set_target_box(self, TARGET_BOX)
```

- It inherits from Isaac Lab's `ReachEnvCfg` and changes only the robot, the joints to move, the hand and the goal range. The rewards and the PPO values stay the same.
- Only the seven joints of the left arm (`openarm_left_joint.*`) move. The right arm stays lowered.

### The hand has a different name

| | Import of Lesson 37 | `UrdfFileCfg` of Isaac Lab |
|---|---|---|
| `openarm_left_hand` | Stays separate | Merged into `openarm_left_link7` |
| Number of rigid bodies | 33 | 21 |

- It is the same URDF, but the links were merged differently depending on the conversion tool. Writing the hand as `openarm_left_hand` gave an error saying there is no such name.
- So the last link, which carries the hand (`openarm_left_link7`), is used as the end point. The fingertip is 19 cm further forward from there.

## 5. Where to Place the Goals

### Terminal: the reach of the arm

```bash
~/IsaacLab/isaaclab.sh -p 52_openarm_reach/reach_samples.py --headless
```

```text
24576 poses.  Range the end link reached: front -0.44 ~ 0.44 m,  left -0.10 ~ 0.59 m,  height 0.48 ~ 1.35 m
Of these, 283 within 35° of the grasp orientation: front -0.12 ~ 0.37 m,  left 0.07 ~ 0.50 m,  height 0.73 ~ 1.26 m  (5 ~ 95 %)
TARGET_BOX: 551 poses inside the box (12 within 35° of the grasp orientation),  from the farthest corner to the nearest sample 2.2 cm
WIDE_BOX: 817 poses inside the box (16 within 35° of the grasp orientation),  from the farthest corner to the nearest sample 10.9 cm
```

- The joints of the left arm are set randomly within their limits, and where the end link ends up is collected. 4,096 robots are reset six times, giving 24 thousand poses.
- The end link reaches at most 0.44 m forward in any pose.

### The two boxes

- The orange box is the one first set by guess. Its lower right sticks out of the region the arm can reach. The farthest corner is 10.9 cm from the nearest sample.
- The blue box is the fixed one. It lies inside the reachable region.

### The start pose

| | Carry pose (Lesson 39) | Chosen start pose |
|---|---|---|
| Joint 6 (limits ±0.785) | -0.78 | -0.48 |
| Joint 4 (limits 0 ~ 2.44) | 2.37 | 2.02 |
| Hand orientation | Grasp orientation | 16° from the grasp orientation |

- The action is given as how far to move from the start pose. In the carry pose, joint 6 is already at its limit, so it cannot move to one side.
- From the samples above, the pose that is close to the grasp orientation and has its joints farthest from their limits was chosen as the start pose.

## 6. Training and Evaluation

### Terminal: training

```bash
~/IsaacLab/isaaclab.sh -p 52_openarm_reach/train.py --headless
```

```text
                       Computation: 254724 steps/s (collection: 0.325s, learning 0.061s)
    Metrics/ee_pose/position_error: 0.0057
 Metrics/ee_pose/orientation_error: 0.0525
Training time: 390 s
Saved: /home/user/nvidia-dli-lecture/work/reach_logs/2026-12-02_16-49-12
```

- It took 6 minutes 30 seconds. That is slower than the single-arm task (4 minutes 32 seconds). PL-2M has 20 joints, so there is more to compute.

### Terminal: evaluation

```bash
~/IsaacLab/isaaclab.sh -p 52_openarm_reach/play.py --headless --num_envs 256 --seconds 12
```

```text
768 goals.  Position error: mean 5.9 mm · max 23.6 mm · within 2 cm 100 %
            Orientation error: mean 2.9° · max 8.4°
```

- This collects how far the hand is from the goal just before the goal changes. 256 robots with three goals each make 768.
- To watch in a window, leave out `--headless` and the options after it. The picture in section 1 is that screen.

### Changing one thing at a time

| What was changed | Option | Position error | Within 2 cm | Orientation error |
|---|---|---|---|---|
| (default) | | 5.9 mm | 100 % | 2.9° |
| The wide box for the goals | `--wide` | 96.1 mm | 2 % | 4.2° |
| The carry pose as the start pose | `--carry_start` | 42.7 mm | 12 % | 11.5° |
| Orientation varied widely (roll ±30° · yaw ±20°) | `--full_twist` | 5.8 mm | 99 % | 6.8° |
| Without the orientation reward | `--no_orientation` | 7.5 mm | 99 % | 50.1° |

- Placing goals out of reach leaves 9.6 cm. It is an error that does not shrink no matter how long you train.
- With the start pose at a joint limit, 4.3 cm remains. The joint cannot follow the target angle the policy outputs.
- Widening the orientation range left the position almost unchanged. At first this was thought to be the cause and the range was narrowed, but measuring showed it was not.
- All five are values from a single training run each. The default row is the run shown in the video; the other four rows are from earlier runs (the default then gave 5.4 mm · 3.0°).

### What was seen while fixing

| Step | What was done | Position error |
|---|---|---|
| 1 | Box set by guess + carry pose | 62 mm |
| 2 | Only the box moved into reach | 92 mm |
| 3 | Logged how the policy moves | Joint 6 is at its limit for 83 % of the goals |
| 4 | Changed the start pose | 5.4 mm (5.9 mm in the run of the video) |

- In step 2 the error grew instead, so the cause was searched for again. Looking only at the hand position did not show it. Only after logging the joint angles did the limit become visible.
- The boxes of steps 1 · 2 were slightly different from the current one. "Changing one thing at a time" above was measured again with the current settings.

## 7. Things to Try

### Change it yourself

- Train briefly with `train.py --max_iterations 200` and look at the error with `play.py`.
- Move `TARGET_BOX` in `pl2m_reach_env.py` to straight in front of the robot (`(0.15, 0.30), (-0.05, 0.15), (0.80, 0.96)`) and first check with `reach_samples.py` whether it is reachable.
- Change `ARM` and `HAND` to the right arm (`openarm_right_...`), mirror the start pose and the box left to right, and train.
- Look at the curves in TensorBoard: `~/IsaacLab/isaaclab.sh -p -m tensorboard.main --logdir work/reach_logs`.

## 8. Summary

### What to remember

- Reach is the task of sending the hand to a goal pose. It is made of four parts: goal · observation · action · reward.
- Inherit from an existing task and change only the robot and the ranges, and it becomes a task for your robot.
- Goals must be placed where the arm can reach. Measure the reach to decide.
- Choose a start pose where the joints are far from their limits.
- If the error does not shrink, look at the joints, not only the hand. Whether they are stuck at a limit comes first.

### Limits

- The trained policy was not used for the booth missions (Lessons 46 · 48). The policy does not avoid the furniture and the cups.
- The end point is not the fingertip but the link that carries the hand. To make the fingertip the goal, the 19 cm offset has to be added separately.
- The base was fixed. The base being pushed when the arm moves (Lesson 39) is not included.
- Each setting was trained only once. It was not repeated with different seeds.
- The playback (play) of the OpenArm task included in Isaac Lab was not run. Only the training log was looked at.
