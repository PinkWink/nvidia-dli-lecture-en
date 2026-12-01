# 3. First Scene: Physics Basics with a Falling Cube — Command Sheet

- This page collects the terminal commands and menu steps used in the video. It follows [2. Launching Isaac Sim and the Screen Layout](../02_launch/README.md).

## 1. Setup

```bash
mkdir -p ~/nvidia-dli-lecture/work
cd ~/isaacsim
./isaac-sim.sh
```

- When Isaac Sim opens, start from a new scene with `File > New`.

## 2. Steps on the screen

| Step | Action | Result |
|---|---|---|
| 1 | `Create > Mesh > Cube` | A cube appears (only a visible shape) |
| 2 | ▶ Play → ■ Stop | Nothing happens |
| 3 | `Create > Physics > Physics Scene` | Gravity is added |
| 4 | ▶ Play → ■ Stop | Still nothing (the cube is not a physics object) |
| 5 | Click Cube in the Stage → right-click → `Add > Physics > Rigid Body with Colliders Preset` | Rigid body + collider |
| 6 | Eye icon above the viewport → `Show By Type > Physics > Colliders > Selected` | The collision shape is shown as green lines |
| 7 | ▶ Play → ■ Stop | Falls forever (no ground) |
| 8 | `Create > Physics > Ground Plane` | The ground is added |
| 9 | Select Cube → set Translate Z in Property to `1` | The cube floats 0.5 m above the ground |
| 10 | ▶ Play → ■ Stop | Stops on the ground (Translate Z = 0.5) |
| 11 | `File > Save As` | Saved to the path below |

- Values to enter in the save window:

```text
Path      ~/nvidia-dli-lecture/work/
File name first_scene.usd
```

- Always change values while in the ■ Stop state.

## 3. The same scene in code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 03_first_scene/falling_cube.py
```

```text
 time[s]      cube z[m]
    0.00          1.000
    0.25          0.673
    0.50          0.500
    0.75          0.500
    1.00          0.500
    1.25          0.500
    1.50          0.500
    1.75          0.500
    2.00          0.500
Result: the cube stopped on the ground (center height 0.5 m for a 1 m cube).
```

## 4. Remove one thing at a time

```bash
~/isaacsim/python.sh 03_first_scene/falling_cube.py --no-rigid-body --seconds 1
~/isaacsim/python.sh 03_first_scene/falling_cube.py --no-ground --seconds 1
```

| Option | What is missing | Cube height after 1 s |
|---|---|---|
| (none) | Nothing | 0.500 m (on the ground) |
| `--no-rigid-body` | Rigid body · collider | 1.000 m (unchanged) |
| `--no-ground` | Ground | -3.987 m (keeps falling) |

## 5. Watch in a window · Save the scene

```bash
~/isaacsim/python.sh 03_first_scene/falling_cube.py --gui
~/isaacsim/python.sh 03_first_scene/falling_cube.py --save work/falling_cube.usd
```

- `--gui` opens a window. Closing the window also ends the script.
- To open a file saved with `--save`, start Isaac Sim with `~/isaacsim/isaac-sim.sh` and use `File > Open`.

## 6. Things to try

```bash
~/isaacsim/python.sh 03_first_scene/falling_cube.py --gravity-up --seconds 1
~/isaacsim/python.sh 03_first_scene/falling_cube.py --height 5 --seconds 3
```

- `--gravity-up`: gravity points up.
- `--height 5`: drops the cube from 5 m. Compare the time it reaches the ground with the value calculated from ½ · 9.81 · t² = 4.5.

## All options

| Option | Meaning | Default |
|---|---|---|
| `--no-rigid-body` | Do not give the cube a rigid body or collider | |
| `--no-ground` | Do not create the ground | |
| `--gravity-up` | Point gravity along +Z | |
| `--height H` | Initial height of the cube center [m] | 1.0 |
| `--seconds S` | Time to simulate [s] | 2.0 |
| `--gui` | Open a window | |
| `--save USD` | Save the scene to a file before Play | |
