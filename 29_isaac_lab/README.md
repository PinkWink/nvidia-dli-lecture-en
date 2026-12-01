# 29. Getting Started with Isaac Lab: The Idea of Reinforcement Learning, Installation, a Tour — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [28. Training YOLO with Synthetic Data](../28_palletjack_detect/README.md).


## 1. Reinforcement Learning

### What is different from before

- In the lane following of Lesson 21, a person wrote the rule. "Steer the opposite way by as much as you are off the lane center."
- Lessons 20 · 28 are **supervised learning**. The model learned from data with answers attached (road masks, boxes).
- **Reinforcement learning** gives neither rules nor answers. The robot tries things itself and is told only by a score (reward) how well it did.

### One loop

| Word | Meaning | Example (balancing a pole) |
|---|---|---|
| Policy | A neural network that takes an observation and picks an action | 4 numbers → 1 number |
| Observation | The values the robot can know right now | Cart position · velocity, pole angle · angular velocity |
| Action | The value the policy outputs | The force pushing the cart |
| Reward | A score for how good the last action was | Higher when the pole is more upright |
| Episode | One run from start to end | 5 seconds, or until the cart leaves the rail |

- The first policy moves randomly. The neural network is adjusted little by little so that the sum of rewards grows.
- The algorithm used for this is **PPO**. It is the most widely used one in Isaac Lab.

### Why a simulator

- Reinforcement learning needs millions of tries. With one real robot it takes too long and the robot breaks.
- In a simulator, thousands of copies of the same robot run at once on a single GPU. The next lesson runs 4,096 of them together.

## 2. Isaac Lab

### Relation to Isaac Sim

- **Isaac Sim** is the simulator. It computes the physics and draws the screen.
- **Isaac Lab** is a robot learning tool that runs on top of Isaac Sim. You write a task (observation · action · reward) in Python, and it connects the task to a learning library.
- Isaac Lab uses the Python of Isaac Sim as it is. No separate Python is installed.

### From asset to policy

- The USD robots made in this course become the input of ①.
- When training ends, a policy file (`.pt`) is left.

## 3. Installation

### Setup

- Isaac Sim 5.1 installed in Lesson 1 (`~/isaacsim`).
- An internet connection. GitHub and Python packages are downloaded, and robot models are downloaded at run time.

### Downloading and linking Isaac Sim

```bash
cd ~
git clone -b v2.3.2 https://github.com/isaac-sim/IsaacLab.git
cd ~/IsaacLab
ln -s ~/isaacsim _isaac_sim
ls -l _isaac_sim
```

```text
lrwxrwxrwx 1 myname myname 20 ... _isaac_sim -> /home/myname/isaacsim
```

- `-b v2.3.2` downloads version 2.3.2. It is the version that matches Isaac Sim 5.1. A `detached HEAD` notice appears; it means one version was downloaded as it is.
- `ln -s` makes a shortcut. Isaac Lab finds Isaac Sim under the name `_isaac_sim`.

### Installing Isaac Lab itself

```bash
sudo apt install -y cmake build-essential
./isaaclab.sh --install none
```

```text
Successfully installed isaaclab_assets-0.2.4
Successfully installed isaaclab_mimic-1.0.16
Successfully installed isaaclab_rl-0.4.7
```

- It takes a few minutes to download the packages.
- `none` means the reinforcement learning libraries are not installed yet. The next step adds only the two that are used.

> **Why not just --install**: `./isaaclab.sh --install` installs all the reinforcement learning libraries. When this was tried on the lesson PC in October 2026, one of them required a newer PyTorch, downloaded several GB, and then had to be reverted to the PyTorch 2.7.0 of Isaac Sim. So only the two needed ones are installed.

### Two reinforcement learning libraries

```bash
./isaaclab.sh -p -m pip install -e "source/isaaclab_rl[skrl,rsl-rl]"
./isaaclab.sh -p -m pip install "skrl==1.4.3"
./isaaclab.sh -p -c "import torch, skrl; print(torch.__version__, skrl.__version__)"
```

```text
2.7.0+cu128 1.4.3
```

- **`./isaaclab.sh -p`** means "run with the Python of Isaac Sim". From now on every Isaac Lab script is run this way.
- **skrl** is used for the Cartpole of Lessons 30 to 31, and **rsl_rl** for the pendulum and the quadruped after that.
- The second line pins skrl to 1.4.3. If you leave it out, skrl 2.x stays. Training then works, but the playback of Lesson 31 stops with `'PPO' object has no attribute 'set_running_mode'` (confirmed on the lesson PC).

> **Installation on the lesson PC**: On the lesson PC it was installed with the commands above on October 25, 2026, and the output above is the record from then. The installation was not redone from scratch this time. The version check line and sections 4 · 5 below were run again on November 20, 2026.

## 4. The Included Environments

### Environment list

```bash
./isaaclab.sh -p scripts/environments/list_envs.py --keyword Cartpole
```

```text
|   28   | Isaac-Cartpole-v0         | isaaclab.envs:ManagerBasedRLEnv | ...cartpole_env_cfg:CartpoleEnvCfg |
|   29   | Isaac-Cartpole-RGB-v0     | isaaclab.envs:ManagerBasedRLEnv | ...
```

- Isaac Sim starts briefly without a window and closes, so it takes 10 to 20 seconds. Ignore the yellow warnings at the top.
- Without `--keyword` everything is listed. Version 2.3.2 contains more than 160 environments.
- The names have the form `Isaac-<task>-<robot>-v0`.

### Two ways to write a task

| | Manager-Based | Direct |
|---|---|---|
| How it is written | Observation · action · reward listed as **configuration items** | Directly as functions in one class |
| Advantage | Items are easy to swap and easy to read | Free and fast |
| Name | `Isaac-Cartpole-v0` | `Isaac-Cartpole-Direct-v0` |
| This course | Lessons 30 to 31 (Cartpole), quadruped | PinkLAB pendulum |

## 5. A Tour of the Robots

### Robot arms: arms.py

```bash
./isaaclab.sh -p scripts/demos/arms.py
```

- Isaac Lab scripts open the Isaac Sim window as it is.
- The first run can take 1 to 2 minutes to download the robot models. From the second run it is about 15 seconds.
- If a small window named **Simulation Settings** appears at the top left, close it with X.
- To quit, press `Ctrl` + `C` in the terminal.

- Franka, UR10, Kinova, and Sawyer move their joints randomly.

### Quadruped robots: quadrupeds.py

```bash
./isaaclab.sh -p scripts/demos/quadrupeds.py
```

- These are ANYmal B · C · D, Spot, and Unitree A1 · Go1 · Go2. At the end of the reinforcement learning part of this course, ANYmal is made to walk.

### Hands: hands.py

```bash
./isaaclab.sh -p scripts/demos/hands.py
```

### Bipeds · humanoids: bipeds.py

```bash
./isaaclab.sh -p scripts/demos/bipeds.py
```

- These are Cassie, Unitree H1, and Unitree G1.

> **Screenshots**: The screens of section 5 were captured on the lesson PC in October 2026 with the same commands. On November 20, `arms.py` and `quadrupeds.py` were checked again to start without errors. `hands.py` and `bipeds.py` were not run again this time.

## 6. Summary

- **Reinforcement learning**: The policy takes an observation and acts, and is adjusted so that the sum of rewards grows.
- **Isaac Lab**: A tool that runs on top of Isaac Sim, where you write a task and connect it to a learning library. It runs thousands of robots at once.
- Scripts are run with `./isaaclab.sh -p`.
- Installed: Isaac Lab 2.3.2, skrl 1.4.3, rsl_rl.

### Next lesson

- Create the simplest task, Cartpole, as your own project and train it.
