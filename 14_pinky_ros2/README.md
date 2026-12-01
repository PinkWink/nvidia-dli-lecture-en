# 14. Driving Pinky Pro over ROS 2: cmd_vel Subscriber · teleop — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It follows [13. Pinky Pro Screen and LED](../13_pinky_lcd_led/README.md).

- In Lesson 7, Isaac Sim **only published** to ROS 2. This time it **receives** the ROS 2 velocity command `/cmd_vel` and moves the robot. It is the same topic that drives the real Pinky Pro ([official repository](https://github.com/pinklab-art/pinky_pro)).

## 1. Setup

- Install the keyboard teleop program (once only).

```bash
sudo apt install -y ros-jazzy-teleop-twist-keyboard
```

- Run `source` before starting Isaac Sim.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/pinky_gui.usd` (the scene saved in Lessons 12 · 13)

## 2. Click Order on Screen

### Preparation: Deleting the Keyboard Graph · Checking the Solver

| Step | Action | Value |
|---|---|---|
| 1 | Right-click `Graphs > differential_controller` in the Stage → `Delete` | Deletes the keyboard graph of Lesson 11 |
| 2 | Select `physicsScene` → check Solver Type in Property | `PGS` (changed in Lesson 11. With TGS the standing robot slowly turns) |

### Building the Graph

| Step | Action | Value |
|---|---|---|
| 3 | Right-click `pinky` → `Create > Visual Scripting > Action Graph` | The Action Graph window opens below (make the window large) |
| 4 | Type a name in the search box on the left and drag the node onto the canvas | The 10 nodes below |
| 5 | Select the `Make Array` node → `+` (Add New Input) in Property | input1 appears |
| 6 | Connect the nodes with wires | The connection table below |

- The 10 nodes (search term → node name):

| Search term | Node | Count |
|---|---|---|
| `Playback Tick` | On Playback Tick | 1 |
| `ROS2 Context` | ROS2 Context | 1 |
| `Subscribe Twist` | ROS2 Subscribe Twist | 1 |
| `Break 3-Vector` | Break 3-Vector | 2 |
| `Differential Controller` | Differential Controller | 1 |
| `Constant Token` | Constant Token | 2 |
| `Make Array` | Make Array | 1 |
| `Articulation Controller` | Articulation Controller | 1 |

- Connections (drag from an output pin and drop on an input pin):

| From (right-side pin of the left node) | To (left-side pin of the right node) |
|---|---|
| On Playback Tick › Tick | ROS2 Subscribe Twist › Exec In |
| On Playback Tick › Tick | Differential Controller › Exec In |
| On Playback Tick › Tick | Articulation Controller › Exec In |
| ROS2 Context › Context | ROS2 Subscribe Twist › Context |
| ROS2 Subscribe Twist › Linear Velocity | Break 3-Vector (upper) › Vector |
| ROS2 Subscribe Twist › Angular Velocity | Break 3-Vector (lower) › Vector |
| Break 3-Vector (upper) › X | Differential Controller › Linear Velocity |
| Break 3-Vector (lower) › Z | Differential Controller › Angular Velocity |
| Differential Controller › Velocity Command | Articulation Controller › Velocity Command |
| Constant Token (upper) › Value | Make Array › Input0 |
| Constant Token (lower) › Value | Make Array › Input1 |
| Make Array › Array | Articulation Controller › Joint Names |

### Node Values

| Step | Node | Attribute | Value |
|---|---|---|---|
| 7 | Differential Controller | wheelRadius | `0.028` |
| 8 | Differential Controller | wheelDistance | `0.0961` |
| 9 | Differential Controller | maxLinearSpeed | `0.2` |
| 10 | Differential Controller | maxAngularSpeed | `2.0` |
| 11 | Articulation Controller | targetPrim → `Add Target...` → `pinky` → Select | `/World/pinky` |
| 12 | Constant Token (upper) | Value | `l_wheel_joint` |
| 13 | Constant Token (lower) | Value | `r_wheel_joint` |
| 14 | ROS2 Subscribe Twist | topicName | `cmd_vel` (leave the default) |

- Save with `Ctrl` + `S`, then ▶ Play.

## 3. Driving over ROS 2

- Do this in a new terminal while Isaac Sim is in ▶ Play.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
```

- If `/cmd_vel` is listed, Isaac Sim is listening.

- Forward (0.1 m/s). Stop sending with `Ctrl` + `C`.

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

- Stop (the robot stops only when you send 0).

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

- Turn left in place (1 rad/s).

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 1.0}}"
```

- Drive with the keyboard.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Key | Action |
|---|---|
| `i` | Forward |
| `,` | Backward |
| `j` · `l` | Turn left · right |
| `k` | Stop |

- Press the keys with the terminal that runs teleop clicked (focused). The default speed of 0.5 m/s is cut to 0.2 m/s.

## 4. The Same Thing in Code

- Close the Isaac Sim window first, then in Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py
```

```text
ROS 2 connection: subscribes to /cmd_vel, publishes /odom · /tf · /joint_states · /clock · /scan · /camera/image_raw · /imu.
ROS_DOMAIN_ID = 0. Press Ctrl+C to finish.
 time[s]     x[m]     y[m]   yaw[°]
       1    0.000    0.000      0.1
       2    0.000    0.000      0.1
       3    0.000    0.000      0.2
```

- One line with the robot pose is printed every second. Send the commands of Section 3 from Terminal 2 and the numbers change. Finish with `Ctrl` + `C`.

- Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list -t
```

```text
/camera/image_raw [sensor_msgs/msg/Image]
/clock [rosgraph_msgs/msg/Clock]
/cmd_vel [geometry_msgs/msg/Twist]
/imu [sensor_msgs/msg/Imu]
/joint_states [sensor_msgs/msg/JointState]
/odom [nav_msgs/msg/Odometry]
/scan [sensor_msgs/msg/LaserScan]
/tf [tf2_msgs/msg/TFMessage]
```

- Measured on the lesson PC: sending `x: 0.1` for 5 seconds moves the robot 0.41 m forward, and sending `z: 1.0` for 3 seconds turns it 176° (this includes the delay until the command arrives). While there is no command, the position · yaw stay the same.

## 5. Try Changing Things

```bash
~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py --gui
~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py --no-sensors
~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py --seconds 30
```

| Option | Result |
|---|---|
| `--gui` | Watch in a window |
| `--no-sensors` | Does not create `/scan` · `/camera/image_raw` · `/imu` (lighter) |
| `--seconds S` | Finishes after S seconds |

## Troubleshooting

| Symptom | Fix |
|---|---|
| `ROS 2 environment not found` | Run `source /opt/ros/jazzy/setup.bash` first in the same terminal |
| `/cmd_vel` is not in `ros2 topic list` | Check that Isaac Sim is in ▶ Play and that `ROS_DOMAIN_ID` is the same in both terminals |
| The robot keeps going after the command stopped | The last command is still in effect → send the stop command (`"{}"`) or press `k` in teleop |
| Sent forward, but the robot spins in place | Check the values of the two Constant Token nodes (upper `l_wheel_joint`, lower `r_wheel_joint`) and the Make Array connections |
| There are no `ROS2 ...` nodes in the graph | Isaac Sim was started without `source` → close it and start again from Section 1 |
| The teleop keys do nothing | Click the terminal that runs teleop, then press the keys |

- Next: Publishing the Pinky Pro sensors and pose over ROS 2 (`/scan` · `/camera/image_raw` · `/imu` · `/odom`) and RViz2.
