# 9. Driving the Imported Robot: Ground · Joints · Differential Controller · Speed Limit — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It follows [8. Importing a URDF Robot](../08_urdf_import/README.md).

## 1. Setup

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/carter_gui.usd` (the scene saved in Lesson 8)

## 2. Click Order on Screen

### Putting It on the Ground

| Step | Action | Value |
|---|---|---|
| 1 | `Create > Environments > Flat Grid` | |
| 2 | Turn off the eye icon of `Environment` in the Stage | |
| 3 | Select `carter` → Translate Z | `0.3` |
| 4 | ▶ Play for 2 seconds → ■ Stop | Body height 0.24 m |

### Looking at the Joints · Turning the Wheels Directly

| Step | Action | Value |
|---|---|---|
| 5 | Click `carter > joints > left_wheel` | Axis `Y`, Damping about 308 |
| 6 | Click `rear_pivot` | Axis `Z`, Damping 0 |
| 7 | Click `left_wheel`, `Ctrl` + click `right_wheel` → Target Velocity under Drive | `20` |
| 8 | ▶ Play for 4 seconds | About 0.34 m forward |
| 9 | During Play, Target Velocity of `left_wheel` only | `0` → turns left |
| 10 | ■ Stop → both Target Velocity values | `0` |

### Differential Controller · Speed Limit

| Step | Action | Value |
|---|---|---|
| 11 | `Tools > Robotics > OmniGraph Controllers > Differential Controller` | Table below → OK |
| 12 | ▶ Play → click the viewport → `W` for 3 seconds → ■ Stop | Too fast, so it wobbles |
| 13 | Select `Graphs > differential_controller > DifferentialController` in the Stage → maxLinearSpeed | `0.5` |
| 14 | maxAngularSpeed | `0.5` |
| 15 | ▶ Play → `W` for 3 seconds | About 1.4 m straight ahead |
| 16 | ■ Stop → `Ctrl` + `S` | |

### Values for the Differential Controller Window

| Field | Value |
|---|---|
| Robot Prim | `/World/carter` |
| wheel radius | `0.24` |
| distance between wheels | `0.62` |
| Right Joint Name | `left_wheel` |
| Left Joint Name | `right_wheel` |
| Use Keyboard Control (WASD) | Checked |

- **Caution (Isaac Sim 5.1)**: Enter `left_wheel` in the Right field and `right_wheel` in the Left field. If you follow the field names, the turning direction is reversed (the same problem as in Lesson 5).

## 3. The Same Driving in Code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 09_carter_drive/drive_carter.py
```

```text
 time[s]     x[m]     y[m]     z[m]   yaw[°]
     0.0     0.00     0.00     0.30      0.0
     0.5     0.18     0.00     0.24      0.1
     1.0     0.43     0.00     0.24      0.1
     1.5     0.68     0.00     0.24      0.2
     2.0     0.93     0.00     0.24      0.2
     2.5     1.18     0.00     0.24      0.2
     3.0     1.43     0.00     0.24      0.2
Wheel command: left 2.08 rad/s, right 2.08 rad/s (max 0.5 m/s · 0.5 rad/s)
Result: v = 0.5 m/s, ω = 0 rad/s for 3 s → position (1.43, 0.00) m, yaw +0.2°.
```

- Wheel command 2.08 rad/s = 0.5 m/s ÷ wheel radius 0.24 m.

## 4. Setting the Wheel Velocities Directly

```bash
~/isaacsim/python.sh 09_carter_drive/drive_carter.py --wheels 20 20 --seconds 4
~/isaacsim/python.sh 09_carter_drive/drive_carter.py --wheels 0 20 --seconds 4
```

```text
 time[s]     x[m]     y[m]     z[m]   yaw[°]
     0.0     0.00     0.00     0.30      0.0
     0.5     0.03     0.00     0.24      0.0
     1.0     0.08     0.00     0.24      0.0
     1.5     0.12     0.00     0.24      0.0
     2.0     0.16     0.00     0.24      0.0
     2.5     0.20     0.00     0.24      0.0
     3.0     0.25     0.00     0.24      0.0
     3.5     0.29     0.00     0.24      0.0
     4.0     0.33     0.00     0.24      0.0
Result: left 20 °/s, right 20 °/s for 4 s → position (0.33, 0.00) m, yaw +0.0°.
```

| Option | Result |
|---|---|
| `--wheels 20 20 --seconds 4` | 0.33 m forward in 4 seconds (calculation: 20 °/s = 0.349 rad/s × 0.24 m × 4 s = 0.335 m) |
| `--wheels 0 20 --seconds 4` | 22.4° to the left in 4 seconds |

## 5. Comparing Speed Limits

```bash
~/isaacsim/python.sh 09_carter_drive/drive_carter.py --linear 5 --no-limit
~/isaacsim/python.sh 09_carter_drive/drive_carter.py --linear 5
~/isaacsim/python.sh 09_carter_drive/drive_carter.py --linear 0 --angular 0.5
```

| Option | Wheel command | Result (3 seconds) |
|---|---|---|
| `--linear 5 --no-limit` | 20.83 rad/s | (3.27, 1.12) m, yaw -110.6° — wobbles and veers off |
| `--linear 5` | 2.08 rad/s (limited to 0.5 m/s) | (1.43, 0.00) m, yaw +0.2° — straight |
| `--linear 0 --angular 0.5` | ∓0.65 rad/s | 86.4° to the left in place |

## 6. Driving with the Keyboard

```bash
~/isaacsim/python.sh 09_carter_drive/drive_carter.py --keyboard
```

- When the window opens, click the viewport once, then use W · A · S · D. Close the window to finish.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Pressing A turns the robot right | Check that the Right · Left fields of the controller window are swapped as shown |
| Pressing W does not move the robot | Check that ▶ Play is running and that you clicked the viewport once |
| The robot is sunk into the ground and bounces up | Set Translate Z of `carter` to `0.3` |
| `URDF file not found` (code) | Run the `cp -r` command in section 1 of Lesson 8 first |

## All Options

| Option | Meaning |
|---|---|
| `--wheels L R` | Target Velocity of the left · right wheels without the controller [°/s] |
| `--linear V` | Linear velocity [m/s] (default 0.5) |
| `--angular W` | Angular velocity [rad/s] (+ left) |
| `--max-linear` · `--max-angular` | Speed limit (default 0.5 · 0.5) |
| `--no-limit` | No speed limit |
| `--seconds S` | Time to simulate (default 3) |
| `--keyboard` | Opens a window and drives with W A S D |
| `--gui` | Opens a window |
| `--save USD` | Saves the scene before Play |

- Next: [10. Adding Sensors to the Imported Robot · Nova Carter](../10_carter_sensors/README.md)
