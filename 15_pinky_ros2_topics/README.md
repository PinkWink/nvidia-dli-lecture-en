# 15. Publishing Pinky Pro's Sensors and Position over ROS 2 · RViz2 — Command Sheet

- The terminal commands typed in the video and the values entered on screen are collected here in order. This follows [14. Driving Pinky Pro over ROS 2](../14_pinky_ros2/README.md).

- Lesson 14 was the **receiving** side of ROS 2 (`/cmd_vel`). This time it is the **publishing** side: publish the robot's position (`/odom` · `/tf` · `/joint_states`) and sensors (`/scan` · `/camera/image_raw` · `/imu`) and view them in RViz2. The topic names follow the [official repository](https://github.com/pinklab-art/pinky_pro).

## 1. Setup

```bash
source /opt/ros/jazzy/setup.bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/pinky_gui.usd` (the scene saved in Lesson 14)
- Select `pinky` → set Translate Z to `0` (the robot must start on the ground for the height in `/odom` to be 0)

- If you are on the same network as other ROS 2 devices, it is safer to set the same number in every terminal (for example `export ROS_DOMAIN_ID=83`, after `source` · before starting Isaac Sim).

## 2. Position Graph (Second Graph)

- Right-click `pinky` → `Create > Visual Scripting > Action Graph`. 7 nodes:

| Search term | Node | What it does |
|---|---|---|
| `Playback Tick` | On Playback Tick | Execution signal every frame |
| `Simulation Time` | Isaac Read Simulation Time | Simulation time (the timestamp of the messages) |
| `Compute Odometry` | Isaac Compute Odometry Node | Position · velocity of the robot seen from the starting point |
| `Publish Odometry` | ROS2 Publish Odometry | Publishes `/odom` |
| `Raw Transform` | ROS2 Publish Raw Transform Tree | odom → base_footprint in `/tf` |
| `Joint State` | ROS2 Publish Joint State | `/joint_states` (wheel angles) |
| `Publish Clock` | ROS2 Publish Clock | `/clock` (simulation time) |

- Connections:

| From | To |
|---|---|
| On Playback Tick › Tick | Isaac Compute Odometry Node › Exec In |
| On Playback Tick › Tick | ROS2 Publish Joint State › Exec In |
| On Playback Tick › Tick | ROS2 Publish Clock › Exec In |
| Isaac Compute Odometry Node › Exec Out | ROS2 Publish Odometry › Exec In |
| Isaac Compute Odometry Node › Exec Out | ROS2 Publish Raw Transform Tree › Exec In |
| Compute Odometry › Position · Orientation · Linear Velocity · Angular Velocity | The same names on ROS2 Publish Odometry |
| Compute Odometry › Position | Raw Transform Tree › Translation |
| Compute Odometry › Orientation | Raw Transform Tree › Rotation |
| Isaac Read Simulation Time › Simulation Time | Timestamp of the 4 publish nodes |

- Node values:

| Node | Property | Value |
|---|---|---|
| Isaac Compute Odometry Node | chassisPrim → `Add Target...` | `/World/pinky/base_footprint` |
| ROS2 Publish Odometry | chassisFrameId | `base_footprint` |
| ROS2 Publish Raw Transform Tree | childFrameId | `base_footprint` |
| ROS2 Publish Joint State | targetPrim → `Add Target...` | `/World/pinky/base_footprint` |

- The rest (`odom` · `tf` · `joint_states` · `clock`) stay at their defaults.

## 3. Sensor Graph (Third Graph)

- Right-click `pinky` → `Create > Visual Scripting > Action Graph` once more. 8 nodes:

| Search term | Node | What it does |
|---|---|---|
| `Playback Tick` | On Playback Tick | Execution signal every frame |
| `Simulation Time` | Isaac Read Simulation Time | Timestamp |
| `Read Lidar` | Isaac Read Lidar Beams Node | Reads the lidar values |
| `Laser Scan` | ROS2 Publish Laser Scan | Publishes `/scan` |
| `Render Product` | Isaac Create Render Product | Creates the place where the camera image is rendered |
| `Camera Helper` | ROS2 Camera Helper | Publishes `/camera/image_raw` |
| `Isaac Read IMU` | Isaac Read IMU Node | Reads the IMU values |
| `Publish Imu` | ROS2 Publish Imu | Publishes `/imu` |

- Connections:

| From | To |
|---|---|
| On Playback Tick › Tick | Exec In of Read Lidar Beams · Create Render Product · Read IMU |
| Isaac Read Lidar Beams Node › Exec Out | ROS2 Publish Laser Scan › Exec In |
| Read Lidar Beams › Azimuth Range · Depth Range · Horizontal Fov · Horizontal Resolution · Intensities Data · Linear Depth Data · Num Cols · Num Rows · Rotation Rate | The same names on ROS2 Publish Laser Scan (9) |
| Isaac Create Render Product › Exec Out | ROS2 Camera Helper › Exec In |
| Isaac Create Render Product › Render Product Path | ROS2 Camera Helper › Render Product Path |
| Isaac Read IMU Node › Exec Out | ROS2 Publish Imu › Exec In |
| Read IMU › Angular Velocity Vector · Linear Acceleration Vector · Sensor Orientation Quaternion | Publish Imu › Angular Velocity · Linear Acceleration · Orientation |
| Isaac Read Simulation Time › Simulation Time | Timestamp of Publish Laser Scan · Publish Imu |

- Node values:

| Node | Property | Value |
|---|---|---|
| Isaac Read Lidar Beams Node | lidarPrim → `Add Target...` | `…/rplidar_mount/rplidar_link/Lidar` |
| ROS2 Publish Laser Scan | frameId | `rplidar_link` (topicName stays at the default `scan`) |
| Isaac Create Render Product | cameraPrim → `Add Target...` | `…/front_camera_mount/front_camera_link/Camera` |
| Isaac Create Render Product | width / height | `640` / `360` |
| ROS2 Camera Helper | topicName | `camera/image_raw` |
| ROS2 Camera Helper | frameId | `front_camera_link` |
| Isaac Read IMU Node | IMU Prim → `Add Target...` | `…/base_link/imu_link/Imu_Sensor` |
| ROS2 Publish Imu | frameId | `imu_link` (topicName stays at the default `imu`) |

- Save with `Ctrl` + `S`, then press ▶ Play.

## 4. Checking the Topics

- In a new terminal:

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

```bash
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 topic echo /scan --once
ros2 topic echo /imu --once
ros2 topic echo /camera/image_raw --once --no-arr
```

- Stop `ros2 topic hz` with `Ctrl` + `C`. On the lesson PC: `/odom` · `/tf` · `/joint_states` · `/imu` · `/clock` about 60 Hz, `/scan` about 19 Hz, `/camera/image_raw` about 45 Hz.

## 5. robot_state_publisher and RViz2

- Terminal 2 (computes the robot's link frames and publishes them to `/tf`):

```bash
source /opt/ros/jazzy/setup.bash
ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=true \
    -p robot_description:="$(cat ~/nvidia-dli-lecture/work/pinky_description/urdf/pinky.urdf)"
```

- Terminal 3:

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
rviz2 -d ~/nvidia-dli-lecture/15_pinky_ros2_topics/rviz/pinky.rviz --ros-args -p use_sim_time:=true
```

- Terminal 4 (try moving the robot):

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

- Check the frames:

```bash
ros2 run tf2_ros tf2_echo odom rplidar_link --ros-args -p use_sim_time:=true
```

```text
- Translation: [-0.017, -0.000, 0.125]
- Matrix:
 -1.000 -0.000  0.000 -0.017
  0.000 -1.000  0.000 -0.000
  0.000  0.000  1.000  0.125
  0.000  0.000  0.000  1.000
```

- If the lidar height 0.125 m appears, `odom → base_footprint → … → rplidar_link` is connected all the way.

## 6. The Same Thing in Code

- Close the Isaac Sim window, then in terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 14_pinky_ros2/pinky_ros2.py
```

- The script of Lesson 14 also builds all the graphs of this lesson. Use the commands of sections 4 · 5 as they are. In the code, `/scan` is about 10 Hz (because the lidar is made to turn 10 times per second).

## Troubleshooting

| Symptom | Fix |
|---|---|
| The robot looks like a white lump in RViz2, or RobotModel is red | Check that you ran `source ~/pinky_pro/install/setup.bash` in terminal 3 and that robot_state_publisher is running in terminal 2 |
| LaserScan does not show · "queue is full" message | `/tf` is broken. Check that you gave `use_sim_time:=true` to robot_state_publisher · RViz2 |
| Topics of other devices are mixed in · the frames look wrong | Mixed up with other ROS 2 devices on the same network. Set the same `ROS_DOMAIN_ID` to a new number in every terminal and Isaac Sim |
| z of `/odom` is -0.03 | Started with Translate Z of `pinky` still at 0.05 → set it to `0` |
| `/camera/image_raw` is missing | Check cameraPrim of Isaac Create Render Product and the Camera Helper connections. Press ▶ Play again |
| No `ROS2 ...` nodes in the graph | Isaac Sim was started without running `source` |
