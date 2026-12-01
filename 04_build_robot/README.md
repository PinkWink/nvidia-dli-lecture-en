# 4. Building a Robot: Body · Wheels · Revolute Joints · Drive — Command Sheet

- This page collects, in order, the terminal commands and the values entered on screen in the video. It follows [3. First Scene](../03_first_scene/README.md).

## 1. Setup

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/first_scene.usd` (the scene saved in Lesson 3)
- `File > Save As` → `simple_robot.usd` in the same folder

## 2. Steps on the screen

- Always change values while in the ■ Stop state.

### Body

| Step | Action | Value |
|---|---|---|
| 1 | Select Cube → Translate | `0` `0` `0` |
| 2 | Cube → Scale | `2` `1` `0.5` |
| 3 | Right-click World → `Create > Xform` → rename | `SimpleRobot` |
| 4 | Drag Cube and drop it on SimpleRobot | |
| 5 | SimpleRobot → Translate Z | `1` |

### Four wheels

| Step | Action | Value |
|---|---|---|
| 6 | Right-click SimpleRobot → `Create > Mesh > Cylinder` | |
| 7 | Cylinder → Orient | `90` `0` `0` |
| 8 | Cylinder → Scale | `0.75` `0.75` `0.25` |
| 9 | Cylinder → Translate, rename | `0.5` `0.75` `0`, `Front_Left_Wheel` |
| 10 | Right-click → `Duplicate` three times, set the name and Translate | See the table below |
| 11 | Hold Ctrl and click the 4 wheels → right-click → `Add > Physics > Rigid Body with Colliders Preset` | |

| Wheel | Translate |
|---|---|
| `Front_Left_Wheel` | `0.5` `0.75` `0` |
| `Front_Right_Wheel` | `0.5` `-0.75` `0` |
| `Rear_Left_Wheel` | `-0.5` `0.75` `0` |
| `Rear_Right_Wheel` | `-0.5` `-0.75` `0` |

### Revolute joints (once per wheel, four times)

| Step | Action | Value |
|---|---|---|
| 12 | Click Cube → hold Ctrl and click the wheel (the order matters) | |
| 13 | Right-click on the wheel → `Create > Physics > Joint > Revolute Joint` | |
| 14 | Rename the joint | `Front_Left_Joint` · `Front_Right_Joint` · `Rear_Left_Joint` · `Rear_Right_Joint` |
| 15 | Axis | `Y` |
| 16 | Local Rotation 0 | `0` `0` `0` |
| 17 | Local Rotation 1 | `-90` `0` `0` |
| 18 | (After all four joints are made) SimpleRobot → Translate Z | `0.4` |

### Rear-wheel drive (Rear_Left_Joint · Rear_Right_Joint)

| Step | Action | Value |
|---|---|---|
| 19 | Right-click the joint → `Add > Physics > Angular Drive` | |
| 20 | Drive > Angular > Damping | `10000` |
| 21 | Target Velocity | `50` |
| 22 | ▶ Play for 4 s → ■ Stop | About 1.27 m forward |
| 23 | Challenge: set the Target Velocity of Rear_Right_Joint to `-50` → ▶ Play | Turns to the right |
| 24 | Set both Target Velocity values back to `0` and press `Ctrl` + `S` | |

## 3. The same robot in code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 04_build_robot/build_robot.py
```

```text
 time[s]     x[m]     y[m]     z[m]   yaw[°]
    0.00    0.000    0.000    0.400      0.0
    0.50    0.136   -0.000    0.375      0.0
    1.00    0.296   -0.000    0.375      0.0
    1.50    0.453   -0.000    0.376     -0.0
    2.00    0.614   -0.000    0.374      0.0
    2.50    0.775   -0.000    0.374     -0.0
    3.00    0.934   -0.000    0.375      0.0
    3.50    1.094   -0.000    0.375     -0.0
    4.00    1.254   -0.000    0.374     -0.0
Result: in 4 s the robot moved 1.25 m forward, yaw -0.0°.
```

## 4. Change one thing at a time

```bash
~/isaacsim/python.sh 04_build_robot/build_robot.py --no-joints --seconds 1.5
~/isaacsim/python.sh 04_build_robot/build_robot.py --left 50 --right -50
```

| Option | Result |
|---|---|
| (none) | 1.25 m forward in 4 s |
| `--no-joints --seconds 1.5` | There are no joints, so the parts fall separately (body z = 0.25 m, wheel z = 0.37 m) |
| `--left 50 --right -50` | Turns 18.7° to the right in 4 s |

### Wheel shape and turning

```bash
~/isaacsim/python.sh 04_build_robot/build_robot.py --left 50 --right -50 --round-wheels
```

| Wheel | Straight for 4 s | Turning in place for 4 s |
|---|---|---|
| Mesh Cylinder (default. The same 32-sided prism as `Create > Mesh > Cylinder` in the GUI) | 1.25 m | 18.7° |
| `--round-wheels` (perfectly round `UsdGeom.Cylinder`) | 1.28 m | 30.3° |

- The script creates the wheels with the same command as the menu (`CreateMeshPrimWithDefaultXform`), so it gives the same values as the robot built in the GUI.
- A 4-wheel skid turn needs the wheels to slide sideways, so it is sensitive to the wheel collision shape. Driving straight is almost the same.

## 5. Watch in a window · Save the scene

```bash
~/isaacsim/python.sh 04_build_robot/build_robot.py --gui
~/isaacsim/python.sh 04_build_robot/build_robot.py --save work/simple_robot_code.usd
```

## All options

| Option | Meaning | Default |
|---|---|---|
| `--left V` | Target Velocity of the rear left wheel [°/s] | 50 |
| `--right V` | Target Velocity of the rear right wheel [°/s] | 50 |
| `--no-joints` | Do not create the joints | |
| `--round-wheels` | Make the wheels perfectly round cylinders instead of 32-sided Meshes | |
| `--seconds S` | Time to simulate [s] | 4.0 |
| `--gui` | Open a window | |
| `--save USD` | Save the scene to a file before Play | |

- Next: [5. Driving the Robot](../05_control/README.md)
