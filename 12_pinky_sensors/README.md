# 12. Pinky Pro Sensors: Lidar · Camera · Ultrasonic · IMU — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It follows [11. Importing Your Own Robot: Pinky Pro](../11_pinky_import/README.md).

## 1. Setup

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/pinky_gui.usd` (the scene saved in Lesson 11)

## 2. Click Order on Screen

### Lidar (the RPLidar Frame)

| Step | Action | Value |
|---|---|---|
| 1 | Click `pinky > rplidar_mount > rplidar_link` | |
| 2 | `Create > Sensors > PhysX Lidar > Rotating` | `rplidar_link/Lidar` is created |
| 3 | Select `Lidar` → type `range` in the Property search box → minRange | `0.15` |
| 4 | maxRange | `12` |
| 5 | Type `draw` in the search box → check drawLines → clear the search box | |

### Obstacles · Wall

| Step | Action | Value |
|---|---|---|
| 6 | Click an empty spot in the Stage → `Create > Mesh > Cube` → Translate / Scale | (`0.5`, `0.3`, `0.1`) / (`0.1`, `0.1`, `0.2`) |
| 7 | Cylinder · Cone · Cube in the same way | Table below |
| 8 | Wall: Cube → name `Wall` → Translate / Scale | (`1.01`, `0`, `0.1`) / (`0.02`, `0.3`, `0.2`) |
| 9 | ▶ Play → ■ Stop | All lines are light gray (it does not see them) |
| 10 | Select the 4 obstacles and Wall with `Ctrl` → right-click → `Add > Physics > Colliders Preset` | |
| 11 | ▶ Play → ■ Stop | Lines that hit an obstacle are colored |

| Shape | Translate | Scale |
|---|---|---|
| Cube | (0.5, 0.3, 0.1) | (0.1, 0.1, 0.2) |
| Cylinder | (0.4, -0.3, 0.1) | (0.1, 0.1, 0.2) |
| Cone | (-0.4, 0.3, 0.1) | (0.15, 0.15, 0.2) |
| Cube | (0, -0.5, 0.1) | (0.1, 0.1, 0.2) |

### Camera

| Step | Action | Value |
|---|---|---|
| 12 | Right-click `pinky > front_camera_mount > front_camera_link` → `Create > Camera` | |
| 13 | Select `Camera` → Orient | `90`, `-90`, `0` |
| 14 | Focal Length | `16.13` |
| 15 | `Perspective > Cameras > Camera` at the top of the viewport → check the view, then back to `Perspective` | |
| 16 | `Window > Viewports > Viewport 2` → `Perspective > Cameras > Camera` in Viewport 2 | |

### Ultrasonic (a Narrowed PhysX Lidar)

| Step | Action | Value |
|---|---|---|
| 17 | Click `pinky > base_link > ultrasonic_link` → `Create > Sensors > PhysX Lidar > Rotating` | |
| 18 | Double-click the new `Lidar` → name | `Ultrasonic` |
| 19 | Search `fov` → horizontalFov / verticalFov | `15` / `1` |
| 20 | Search `resolution` → horizontalResolution / verticalResolution | `1` / `1` |
| 21 | Search `rotation` → rotationRate | `0` |
| 22 | Search `range` → minRange / maxRange | `0.02` / `4` |
| 23 | Search `draw` → check drawLines → clear the search box | |
| 24 | ▶ Play → ■ Stop | Fan of lines up to the front wall |

### IMU

| Step | Action | Value |
|---|---|---|
| 25 | Click `pinky > base_link > imu_link` → `Create > Sensors > Imu Sensor` | `imu_link/Imu_Sensor` is created |
| 26 | `Ctrl` + `S` | Check the values with the code in section 3 |

## 3. The Same Sensors in Code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py
```

```text
Lidar position: (-0.017, 0.000, 0.125) m, 720 beams (0.5° apart), 119 of them hit an object
     Object Bearing[°]  Center[m] Measured[m]
      0 Cube      30.1       0.60        0.54
  1 Cylinder     -35.7       0.51        0.46
      2 Cone     141.9       0.49        0.46
      3 Cube     -88.1       0.50        0.45
        Wall       0.0       1.03        1.02
Ultrasonic: nearest of 15 beams 0.973 m (actual sensor-to-wall distance 0.973 m)
Camera image saved: /home/pw/nvidia-dli-lecture/work/pinky_camera.png
IMU (at rest)        : acceleration (0.00, 0.00, 9.81) m/s², angular velocity (0.00, 0.00, 0.00) rad/s
IMU (turning 1 rad/s): acceleration (0.00, 0.00, 9.81) m/s², angular velocity (0.00, 0.00, 0.99) rad/s
Result: The lidar and the ultrasonic sensor see the obstacles.
```

- The ultrasonic value is the nearest of the 15 beams in the fan. The sensor is 0.027 m in front of the robot center, so the distance to the wall (1.0 m) is 0.973 m.
- The camera image is saved to `work/pinky_camera.png` (1280 × 720).
- The IMU is read once at rest and once while turning at 1 rad/s. The acceleration z of 9.81 is gravity.

## 4. Try Changing Things

```bash
~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py --wall 0.5
~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py --no-obstacle-physics
~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py --gui
~/isaacsim/python.sh 12_pinky_sensors/pinky_sensors.py --keyboard
```

| Option | Result |
|---|---|
| (none) wall at 1.0 m | Ultrasonic 0.973 m |
| `--wall 0.5` | Ultrasonic 0.473 m |
| `--no-obstacle-physics` | Lidar 0 hits, ultrasonic no hit on any beam — without colliders the beams pass through |
| `--gui` · `--keyboard` | Watch in a window · drive with W A S D |

## Troubleshooting

| Symptom | Fix |
|---|---|
| The lidar lines are cut off right next to the robot | It saw its own body (LED bar · screen) → set minRange to `0.15` |
| Obstacles are not detected | Check that the obstacles are taller than the lidar height (0.125 m) and that you added `Colliders Preset` |
| minRange is not shown in Property | Expand `Raw USD Properties` at the bottom and type `range` in the search box |
| The camera view lies on its side | Check that Orient is (`90`, `-90`, `0`) |
| `URDF file not found` (code) | Run section 1 of Lesson 11 first |

## All Options

| Option | Meaning |
|---|---|
| `--wall D` | Distance to the wall in front of the robot [m] (default 1.0) |
| `--no-obstacle-physics` | Does not give the obstacles colliders |
| `--image PATH` | Path to save the camera image (default `work/pinky_camera.png`) |
| `--keyboard` | Opens a window and drives with W A S D |
| `--gui` | Opens a window |
| `--save USD` | Saves the scene before Play |

- Next: [13. Pinky Pro Screen and LED](../13_pinky_lcd_led/README.md)
