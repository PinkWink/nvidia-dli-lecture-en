# 23. SIL · HIL and the Script Editor: Working with a Scene from Code — Command Sheet

- The terminal commands typed in the video and the code pasted into the Script Editor, in order. It follows [22. Giving Commands by Place Name](../22_city_mission/README.md).

| File | Contents |
|---|---|
| [01_usd_api.py](01_usd_api.py) | Makes a ground and a falling box with the USD API |
| [02_core_api.py](02_core_api.py) | Makes the same scene with the Core API |
| [03_drive_pinky.py](03_drive_pinky.py) | Changes the wheel speeds of the open Pinky Pro scene |

- These three files are not run with `python.sh`. They are **code to paste into the Script Editor of Isaac Sim**. The Script Editor of Isaac Sim 5.1 shows Korean text as `??`, so the comments and printed messages are written in English.

## 1. Opening the Script Editor

```bash
cd ~/isaacsim
./isaac-sim.sh
```

| Step | Action | Value |
|---|---|---|
| 1 | `Window > Script Editor` | |
| 2 | Type into the lower box and press `Run` (or `Ctrl` + `Enter`) | `robot_name = "Pinky Pro"` |
| 3 | `Tab > Add Tab` in the Script Editor | |
| 4 | Type into the new tab and press `Run` | `print(robot_name)` → prints `Pinky Pro` |

- Move the Script Editor window by dragging its title bar, and resize it by dragging its lower right corner. In the video it was moved to the right and made taller so that it does not cover the viewport.

## 2. Dropping a Box with the USD API

| Step | Action |
|---|---|
| 5 | `File > New` (if asked whether to save, `Don't Save`) |
| 6 | Paste the contents of [01_usd_api.py](01_usd_api.py) and press `Run` |
| 7 | `Play` → the box falls → `Stop` |

- Expected output:

```text
created: ['/World/PhysicsScene', '/World/Ground', '/World/Cube']
```

- Measured on the lesson PC: height of the box center 1.0 m → 0.2 m.

## 3. Doing the Same with the Core API

| Step | Action |
|---|---|
| 8 | `File > New` |
| 9 | Paste the contents of [02_core_api.py](02_core_api.py) and press `Run` |
| 10 | `Play` → the box falls → `Stop` |

- Expected output:

```text
cube position: [0. 0. 1.]
```

## 4. Changing the Wheel Speeds of Pinky Pro from Code

- Make the scene file in a new terminal (the setup of [11. Importing Your Own Robot: Pinky Pro](../11_pinky_import/README.md) must be done).

```bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 11_pinky_import/import_pinky.py --wheels 0 0 --seconds 0.5 --save work/pinky_scene.usd
```

```text
Scene saved: /home/user/nvidia-dli-lecture/work/pinky_scene.usd
Result: left 0 °/s, right 0 °/s for 0.5 s → moved (0.000, 0.000) m, turned +0.0°.
```

| Step | Action |
|---|---|
| 11 | In the Isaac Sim window, `File > Open` → `~/nvidia-dli-lecture/work/pinky_scene.usd` |
| 12 | `Play` (the robot stands still) |
| 13 | Paste the contents of [03_drive_pinky.py](03_drive_pinky.py) and press `Run` → the robot draws a circle to the right |
| 14 | Change the `LEFT, RIGHT` numbers and press `Run` again (in the video `180.0, 360.0` → it turns to the left) |

- If the robot looks small, roll the mouse wheel in the viewport to move closer.

- Expected output:

```text
l_wheel_joint target 360.0 deg/s
r_wheel_joint target 180.0 deg/s
robot position: x=0.000 y=-0.000 z=0.028 m
```

- Measured on the lesson PC (`360.0, 180.0`): a circle about 0.28 m in diameter, turning about 56° per second.
