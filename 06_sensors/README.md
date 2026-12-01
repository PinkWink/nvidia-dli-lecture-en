# 6. Adding Sensors: Camera · 2D Lidar — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It follows [5. Driving the Robot](../05_control/README.md).

## 1. Setup

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/simple_robot.usd`

## 2. Click Order on Screen

- Do all of this in the ■ Stop state.

### Sensor Position

| Step | Action | Value |
|---|---|---|
| 1 | Right-click SimpleRobot → `Create > Xform` → rename | `Front_Sensor` |
| 2 | Front_Sensor → Translate | `0.9` `0` `0.3` |
| 3 | Right-click Front_Sensor → `Add > Physics > Rigid Body` | |
| 4 | Click Cube → hold Ctrl and click Front_Sensor → right-click → `Create > Physics > Joint > Fixed Joint` | |
| 5 | Right-click Front_Sensor → `Create > Mesh > Cube` → rename | `Sensor_Mount` |
| 6 | Sensor_Mount → Scale | `0.1` `0.1` `0.1` |
| 7 | Right-click Sensor_Mount → `Add > Physics > Colliders Preset` | (Do not add a Rigid Body) |

### Camera

| Step | Action | Value |
|---|---|---|
| 8 | Right-click Sensor_Mount → `Create > Camera` → rename | `Robot_Camera` |
| 9 | Robot_Camera → Translate | `0.5` `0` `0` |
| 10 | Robot_Camera → Orient | `90` `-90` `0` |
| 11 | Clear the selection and make 4 obstacles with `Create > Mesh > Cube` (also Cone · Cylinder) | 1~5 m in front of the robot (+X) |
| 12 | `Perspective > Cameras > Robot_Camera` at the top of the viewport | Robot camera view |
| 13 | `Window > Viewports > Viewport 2` → set Viewport 2 to Robot_Camera | Two views |

- Obstacle positions used in the video:

| Name | Shape | Translate |
|---|---|---|
| `Obstacle_0` | Cube | `4` `0.5` `0.5` |
| `Obstacle_1` | Cone | `5` `-1.5` `0.5` |
| `Obstacle_2` | Cylinder | `3.5` `-3` `0.5` |
| `Obstacle_3` | Cube | `6` `2` `0.5` |

### 2D Lidar

| Step | Action | Value |
|---|---|---|
| 14 | Select Front_Sensor → `Create > Sensors > PhysX Lidar > Rotating` | |
| 15 | Lidar → Translate Z | `0.1` |
| 16 | Raw USD Properties in Property → type `draw` in the search box → check drawLines · drawPoints | |
| 17 | ▶ Play → ■ Stop | Lines pass through the obstacles |
| 18 | Hold Ctrl and select the 4 obstacles → right-click → `Add > Physics > Rigid Body with Colliders Preset` | |
| 19 | ▶ Play → ■ Stop | Lines stop at the obstacles |
| 20 | `Ctrl` + `S`, then close Isaac Sim | |

## 3. The Same Sensors in Code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 06_sensors/add_sensors.py
```

```text
Camera looks toward: (1.00, 0.00, 0.00)  ← (1, 0, 0) means the front of the robot
Lidar position: (0.90, 0.00, 0.77) m, 900 beams (0.4° apart), 115 of them hit an object
  Obstacle Bearing[°] Distance[m]
    0 Cube        9.2        2.63
    1 Cone      -20.1        4.25
2 Cylinder      -49.1        3.47
    3 Cube       21.4        4.95
Camera image saved: /home/pw/nvidia-dli-lecture/work/robot_camera.png
Result: The lidar sees the obstacles.
```

- The camera image is saved to `work/robot_camera.png`. Open it in the file manager.

## 4. Try Removing the Colliders

```bash
~/isaacsim/python.sh 06_sensors/add_sensors.py --no-obstacle-physics
```

```text
Result: The lidar sees nothing. Without colliders on the obstacles, the beams pass straight through.
```

## 5. Watching in a Window · Driving with the Keyboard

```bash
~/isaacsim/python.sh 06_sensors/add_sensors.py --gui
~/isaacsim/python.sh 06_sensors/add_sensors.py --keyboard
```

## All Options

| Option | Meaning | Default |
|---|---|---|
| `--no-obstacle-physics` | Does not give the obstacles colliders | |
| `--image PNG` | Path to save the camera image | `work/robot_camera.png` |
| `--keyboard` | Opens a window and drives with W A S D | |
| `--gui` | Opens a window | |
| `--save USD` | Saves the scene before Play to a file | |

- Next: [7. Sending Data over ROS 2](../07_ros2/README.md)
