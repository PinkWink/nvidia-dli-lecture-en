# 5. Driving the Robot: Articulation Root · Differential Controller · Keyboard — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It follows [4. Building a Robot](../04_build_robot/README.md).

## 1. Setup

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/simple_robot.usd`

## 2. Click Order on Screen

| Step | Action | Value |
|---|---|---|
| 1 | Right-click SimpleRobot → `Add > Physics > Articulation Root` | |
| 2 | `Tools > Robotics > OmniGraph Controllers > Differential Controller` | Table below → OK |
| 3 | Right-click `Graphs/differential_controller` in the Stage → `Open Graph` | |
| 4 | Select the DifferentialController node → Desired Linear Velocity | `1` |
| 5 | ▶ Play for 3 seconds → ■ Stop | About 2.8 m forward |
| 6 | Desired Linear Velocity `0`, Desired Angular Velocity | `1` |
| 7 | ▶ Play for 3 seconds → ■ Stop | Turns left |

### Values for the Differential Controller Window

| Field | Value |
|---|---|
| graph path | `/Graphs/differential_controller` (default) |
| Robot Prim | `/World/SimpleRobot` |
| wheel radius | `0.375` |
| distance between wheels | `1.5` |
| Right Joint Name | `Rear_Left_Joint` |
| Left Joint Name | `Rear_Right_Joint` |
| Use Keyboard Control (WASD) | Off at first, on for keyboard driving |

- **Caution (Isaac Sim 5.1)**: Enter `Rear_Left_Joint` in the Right field and `Rear_Right_Joint` in the Left field. If you follow the field names, the turning direction is reversed.

### Keyboard Driving

| Step | Action | Value |
|---|---|---|
| 8 | Right-click `Graphs/differential_controller` → `Delete` | |
| 9 | Open the menu again, enter the same values + check `Use Keyboard Control (WASD)` → OK | |
| 10 | `Open Graph` → select the ScaleLinear node → Value | `1.5` |
| 11 | ▶ Play → click the viewport once → W · A · S · D | |
| 12 | ■ Stop → `Ctrl` + `S` | |

## 3. The Same Driving in Code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 05_control/drive_robot.py
```

```text
 time[s]     x[m]     y[m]     z[m]   yaw[°]
    0.00    0.000    0.000    0.400      0.0
    0.50    0.316   -0.000    0.377     -0.0
    1.00    0.808   -0.001    0.375     -0.0
    1.50    1.302   -0.001    0.374     -0.0
    2.00    1.795   -0.002    0.375     -0.1
    2.50    2.287   -0.002    0.376     -0.1
    3.00    2.777   -0.003    0.378     -0.1
Result: v = 1 m/s, ω = 0 rad/s for 3 s → position (2.78, -0.00) m, yaw -0.1°.
```

## 4. Try Other Velocities

```bash
~/isaacsim/python.sh 05_control/drive_robot.py --linear 0 --angular 1
~/isaacsim/python.sh 05_control/drive_robot.py --linear -1 --seconds 2
```

| Option | Result |
|---|---|
| (none) v = 1 m/s | 2.78 m forward in 3 seconds |
| `--linear 0 --angular 1` | 11.0° to the left in 3 seconds (yaw + = left) |
| `--linear -1 --seconds 2` | 1.67 m backward in 2 seconds |

- Turning in place makes the wheels slip sideways and judder, so the value can vary a little (on the PC used for the lessons: 11~17°).

## 5. Driving with the Keyboard

```bash
~/isaacsim/python.sh 05_control/drive_robot.py --keyboard
```

- When the window opens, click the viewport once, then use W (forward) · S (backward) · A (left) · D (right). Close the window to finish.

```bash
~/isaacsim/python.sh 05_control/drive_robot.py --keyboard --key-linear 1 --key-angular 3
```

## All Options

| Option | Meaning | Default |
|---|---|---|
| `--linear V` | Linear velocity [m/s] (+ forward) | 1.0 |
| `--angular W` | Angular velocity [rad/s] (+ turn left) | 0.0 |
| `--seconds S` | Time to simulate [s] | 3.0 |
| `--keyboard` | Opens a window and drives with W A S D | |
| `--key-linear V` | Velocity given by the W · S keys [m/s] | 1.5 |
| `--key-angular W` | Velocity given by the A · D keys [rad/s] | 6.0 |
| `--gui` | Opens a window | |
| `--save USD` | Saves the scene before Play to a file | |

- Next: [6. Adding Sensors](../06_sensors/README.md)
