# 10. Adding Sensors to the Imported Robot · The Ready-Made Robot Nova Carter — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It follows [9. Driving the Imported Robot](../09_carter_drive/README.md).

## 1. Setup

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/carter_gui.usd` (the scene saved in Lesson 9)

## 2. Click Order on Screen

### RGB Camera · Obstacles

| Step | Action | Value |
|---|---|---|
| 1 | Click `carter > chassis_link` → right-click → `Create > Camera` | |
| 2 | Double-click `Camera` → name | `RGB_Sensor` |
| 3 | Translate | `0.1`, `0`, `0.33` |
| 4 | Orient | `90`, `-90`, `0` |
| 5 | Click an empty spot in the Stage → `Create > Mesh > Cube` → Translate | `2`, `0.6`, `0.5` |
| 6 | Cylinder · Cone · Cube in the same way | (`2.5`, `-1`, `0.5`) · (`-1.5`, `1.5`, `0.5`) · (`0.5`, `-2.2`, `0.5`) |
| 7 | `Perspective > Cameras > RGB_Sensor` at the top of the viewport → check the view, then back to `Perspective` | |
| 8 | `Window > Viewports > Viewport 2` → `Perspective > Cameras > RGB_Sensor` in Viewport 2 | |

### 2D Lidar

| Step | Action | Value |
|---|---|---|
| 9 | Select `chassis_link` → `Create > Sensors > PhysX Lidar > Rotating` | |
| 10 | Translate of `Lidar` | `-0.05`, `0`, `0.42` |
| 11 | Type `draw` in the Property search box → check drawLines → clear the search box | |
| 12 | ▶ Play → ■ Stop | All lines are gray (it does not see the obstacles) |
| 13 | Select the 4 obstacles with `Ctrl` → right-click → `Add > Physics > Rigid Body with Colliders Preset` | |
| 14 | ▶ Play | Lines that hit an obstacle are red |
| 15 | Click the viewport → drive around with W · A · S · D → ■ Stop → `Ctrl` + `S` | |

### Nova Carter

| Step | Action | Value |
|---|---|---|
| 16 | `File > New` → `Create > Environments > Flat Grid` | |
| 17 | `Create > Robots > Nova Carter with Sensors` | The first time takes a few minutes to download |
| 18 | Expand `Nova_Carter > chassis_link > sensors` in the Stage | `front_hawk` · `front_RPLidar` and others |

## 3. The Same Sensors in Code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py
```

```text
Camera looks toward: (1.00, 0.00, 0.00)  ← (1, 0, 0) means the front of the robot
Lidar position: (-0.05, 0.00, 0.66) m, 900 beams (0.4° apart), 235 of them hit an object
    Obstacle Bearing[°]  Center[m] Measured[m]
      0 Cube       16.3       2.14        1.61
  1 Cylinder      -21.4       2.74        2.24
      2 Cone      134.0       2.09        1.92
      3 Cube      -76.0       2.27        1.75
Camera image saved: /home/pw/nvidia-dli-lecture/work/carter_camera.png
Result: The lidar sees the obstacles.
```

- `Center` is the distance from the lidar to the center of the obstacle. `Measured` is the distance to the surface that the lidar measured.
- The camera image is saved to `work/carter_camera.png`.

## 4. Try Changing Things

```bash
~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py --no-obstacle-physics
~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py --gui
~/isaacsim/python.sh 10_carter_sensors/carter_sensors.py --keyboard
```

| Option | Result |
|---|---|
| (none) | 235 of the 900 beams hit an obstacle |
| `--no-obstacle-physics` | 0 — without colliders the beams pass through (`no hit`) |
| `--gui` | Watch in a window. The lidar lines are drawn |
| `--keyboard` | Opens a window and drives with W A S D (max 0.5 m/s) |

## 5. Looking at Nova Carter

```bash
~/isaacsim/python.sh 10_carter_sensors/nova_carter.py
```

```text
Asset: https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd
Sensor group     Kind         Count  Prim names
front_hawk       Camera           2  camera_right, camera_left
front_hawk       IMU              1  Imu_Sensor
left_hawk        Camera           2  camera_right, camera_left
left_hawk        IMU              1  Imu_Sensor
right_hawk       Camera           2  camera_right, camera_left
right_hawk       IMU              1  Imu_Sensor
back_hawk        Camera           2  camera_right, camera_left
back_hawk        IMU              1  Imu_Sensor
front_RPLidar    Lidar (RTX)      1  RPLidar_S2E
rear_RPLidar     Lidar (RTX)      1  RPLidar_S2E
XT_32            Lidar (RTX)      1  PandarXT_32_10hz
front_owl        Camera           1  camera
left_owl         Camera           1  camera
right_owl        Camera           1  camera
back_owl         Camera           1  camera
chassis_imu      IMU              1  Imu_Sensor
Total: Camera × 12, IMU × 5, Lidar (RTX) × 3
Revolute joint         Drive Damping
joint_caster_base      10
joint_swing_left       1e-05
joint_swing_right      1e-05
joint_caster_left      0
joint_caster_right     0
joint_wheel_left       1e+06
joint_wheel_right      1e+06
Result: Nova Carter carries Camera × 12 · IMU × 5 · Lidar (RTX) × 3.
```

- The first run can take a few minutes because the asset is downloaded from the internet.

```bash
~/isaacsim/python.sh 10_carter_sensors/nova_carter.py --gui
```

## Troubleshooting

| Symptom | Fix |
|---|---|
| The screen moves strangely in the camera view | Moving the mouse in the camera view moves the camera. Go back to `Perspective` before navigating |
| The lidar lines are not visible | Check drawLines on `Lidar` and check that ▶ Play is running |
| All lines are gray | Check that you added `Rigid Body with Colliders Preset` to the obstacles |
| `Could not connect to the asset server` | Check your internet connection |
| `URDF file not found` (code) | Run the `cp -r` command in section 1 of Lesson 8 first |

## All Options (carter_sensors.py)

| Option | Meaning |
|---|---|
| `--no-obstacle-physics` | Does not give the obstacles colliders |
| `--image PATH` | Path to save the camera image (default `work/carter_camera.png`) |
| `--keyboard` | Opens a window and drives with W A S D |
| `--gui` | Opens a window |
| `--save USD` | Saves the scene before Play |

- Next: 11. Importing Your Own Robot: Pinky Pro (Writing the URDF · Import · Motors) (coming soon)
