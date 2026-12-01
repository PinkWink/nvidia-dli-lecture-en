# 30. First Reinforcement Learning: Creating a Cartpole Project and Training It — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [29. Getting Started with Isaac Lab](../29_isaac_lab/README.md).


## 1. Cartpole

### What is learned

- A **cart** that moves on a rail, and a **pole** attached freely to the cart.
- All the policy can do is push the cart left and right. The pole has no motor.
- Goal: keep the pole standing upright.

### Why start with Cartpole

- The observation is 4 numbers and the action is 1 number. Training ends within a minute, so the result can be seen right away.
- The order learned here (project → training → playback → reading the curves) is used as it is for the pendulum and the quadruped later.

## 2. Creating the Project

### External project

- Instead of editing inside the Isaac Lab folder, make **your own folder outside** and write the task there. Your code remains even when Isaac Lab is replaced with a new version.
- `isaaclab.sh --new` asks a few questions and creates the folder. A template that contains the Cartpole task is created.

### Running the generator

```bash
cd ~/IsaacLab
./isaaclab.sh --new
```

- On the first run it downloads a few small Python packages. An internet connection is needed.

### Six questions

| Question | Answer | Keys to press |
|---|---|---|
| Task type | External | `Enter` |
| Project path | `/home/myname` (the value already filled in) | `Enter` |
| Project name | `Cartpole` | Type it, then `Enter` |
| Isaac Lab workflow | Manager-based | `↓` `↓` `Space` `Enter` |
| RL library | skrl | `↓` `↓` `Space` `Enter` |
| RL algorithms for skrl | PPO | `↓` `Space` `Enter` |

- The last three questions are **lists where several items can be selected**. Move with `↑` `↓`, mark (◉) with `Space`, then confirm with `Enter`. Pressing `Enter` without a mark does not move on.
- Type the Project name exactly as `Cartpole`, starting with a capital `C`. It becomes the folder name and the Python package name.

```text
? RL library: skrl
? RL algorithms for skrl: PPO

Validating specification...
Generating external project...
  |-- Copying repo files...
  |-- Copying scripts...
  |-- Copying extension files...
  |-- Generating tasks...
  |    |-- Generating 'Template-Cartpole-v0' task...
  |-- Copying vscode files...
Setting up git repo in /home/myname/Cartpole path...
  |  Initialized empty Git repository in /home/myname/Cartpole/.git/

--------------------------------------------------------------------------------
Project 'Cartpole' generated successfully in /home/myname/Cartpole path.
```

- The task name is set automatically to `Template-Cartpole-v0`.

> **What was done differently on the lesson PC**: On the lesson PC, Isaac Lab is in another folder and `~/IsaacLab` is a shortcut to that folder. So the default of Project path was different, and `/home/myname` was typed by hand. If you downloaded to `~/IsaacLab` as in the commands above, just press `Enter` on the default.

### The created folder

```bash
cd ~/Cartpole
ls
ls source/Cartpole/Cartpole/tasks/manager_based/cartpole
```

```text
pyproject.toml  README.md  scripts  source
agents  cartpole_env_cfg.py  __init__.py  mdp
```

| Location | Contents |
|---|---|
| `scripts/skrl/train.py`, `play.py` | Training · playback scripts |
| `scripts/list_envs.py` | Task list of this project |
| `source/Cartpole/Cartpole/tasks/manager_based/cartpole/` | **Task code**. Read in Lesson 31 |

### Installing the project

```bash
~/IsaacLab/isaaclab.sh -p -m pip install -e source/Cartpole
```

- Always run it in `~/Cartpole`.
- `-e` installs by pointing at this folder instead of copying the files. Code changes take effect without installing again.
- Installing means "registering my task with Isaac Lab".

### Checking that the task is registered

```bash
~/IsaacLab/isaaclab.sh -p scripts/list_envs.py
```

- It is fine if `Template-Cartpole-v0` appears in the table.
- If `ModuleNotFoundError: No module named 'Cartpole'` appears, the install command was run in another folder.

## 3. Training

### Training command

```bash
cd ~/Cartpole
~/IsaacLab/isaaclab.sh -p scripts/skrl/train.py --task=Template-Cartpole-v0
```

- `scripts/skrl/train.py` is the script that trains with skrl, and `--task` is the name of the task just created.

### The window opens and training starts

- On the lesson PC, training starts 14 seconds after the command.
- Close the **Simulation Settings** window at the top left with X.
- The camera is close, so only a few robots are seen, large.

### The progress bar in the terminal

```text
 19%|█▊        | 896/4800 [00:24<01:58, 33.04it/s]
```

- It means: step 896 of 4,800, 24 seconds elapsed, about 2 minutes left, 33 steps per second.
- One step is 4,096 robots each acting once at the same time.

### Viewing from far away with the mouse wheel

- Rolling the wheel down over the viewport zooms out. The 4,096 robots are lined up 4 m apart.

### Changes during training

- Start: the carts move fast and the poles fall over and spin.
- Middle: fewer poles fall, and the carts follow under the poles.
- End: most poles stand and the carts move only a little.
- Nobody wrote code for how to balance the pole. Only a reward was given.

### End of training

```text
100%|██████████| 4800/4800 [02:12<00:00, 36.36it/s]
Training time: 132.97 seconds
```

- When training ends, the window closes by itself.

### Counting the time

- The policy decides 60 times per second. 4,096 robots × 4,800 steps = about 19.66 million decisions.
- With one robot in real time, that is about 91 hours. It was done in a little over 2 minutes.

## 4. The Result Folder

### What is left

```bash
ls logs/skrl/cartpole_direct/
ls logs/skrl/cartpole_direct/*/checkpoints
```

```text
2026-11-20_10-29-01_ppo_torch
agent_1440.pt  agent_1920.pt  agent_2400.pt  agent_2880.pt  agent_3360.pt  agent_3840.pt
agent_4320.pt  agent_4800.pt  agent_480.pt   agent_960.pt   best_agent.pt
```

| Location | Contents |
|---|---|
| `logs/skrl/cartpole_direct/<date_time>_ppo_torch/` | The result of one training run. A new one is created on every run |
| `checkpoints/agent_480.pt` … `agent_4800.pt` | Policies saved every 480 steps |
| `checkpoints/best_agent.pt` | The policy at the time the reward was best |
| `events.out.tfevents.*` | Training curve record (TensorBoard in Lesson 31) |
| `params/env.yaml`, `agent.yaml` | The settings used for this training run |

- The project was made as Manager-Based, but the folder name is `cartpole_direct`. That is just how the 2.3.2 template is written, and it does not affect operation.

## 5. Training Without a Window

### --headless

```bash
~/IsaacLab/isaaclab.sh -p scripts/skrl/train.py --task=Template-Cartpole-v0 --headless
```

```text
100%|██████████| 4800/4800 [00:34<00:00, 137.22it/s]
Training time: 35.85 seconds
```

| Mode | Training time | Per second |
|---|---|---|
| With a window | 133 s | 36 steps |
| `--headless` | 36 s | 137 steps |

- It is 3.7 times faster because the screen is not drawn. Measured on the lesson PC (RTX 5060 Ti 16 GB).
- The training curves of the two runs were exactly the same. This is because the random seed is fixed at 42.
- If the PC struggles, reduce the number of robots, as in `--num_envs 1024`. With fewer robots, less experience is collected in the same 4,800 steps.

> **Screenshots**: The screenshots and animations of section 3 were captured on the lesson PC in October 2026 with the same task · the same command. The text output and the times were measured again on November 20, 2026 after creating `~/Cartpole` anew.

## 6. Summary

- Create your own project outside Isaac Lab with `isaaclab.sh --new`, and register it with `pip install -e`.
- Train with `train.py --task=<task name>`. Adding `--headless` runs it fast without a window.
- 4,096 robots at once for 4,800 steps. Without a window, 36 seconds is enough to balance the pole.
- The results are left as policy files in `logs/skrl/.../checkpoints`.

### Next lesson

- Play back the trained policy, read the training curves, and read the task code (observation · action · reward).
