# 7. Sending Data over ROS 2: LaserScan · Camera · RViz2 — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It follows [6. Adding Sensors](../06_sensors/README.md).

## 1. Installing ROS 2 Jazzy

- Skip this if it is already installed (if `ls /opt/ros/jazzy` shows files, it is installed).

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

```bash
sudo apt update
sudo apt install -y ros-jazzy-desktop
```

### Check

- Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run demo_nodes_cpp talker
```

- Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run demo_nodes_py listener
```

- If Terminal 2 prints `I heard: [Hello World: N]`, it works. Stop both with `Ctrl` + `C`.

## 2. Opening Isaac Sim with ROS 2

- Run `source` before starting Isaac Sim.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
~/isaacsim/isaac-sim.sh
```

- `File > Open Recent` → `simple_robot.usd`
- `Window > Extensions` → type `ros2` in the search box → check that `isaacsim.ros2.bridge` is enabled

- If other ROS 2 devices on the same network mix in topics you do not know, run this first in every terminal you open in this lesson:

```bash
export ROS_DOMAIN_ID=83
```

## 3. Click Order on Screen

- Do all of this in the ■ Stop state.

### Lidar → LaserScan

| Step | Action | Value |
|---|---|---|
| 1 | Right-click World → `Create > Visual Scripting > Action Graph` → rename | `ROS2_LidarStream` |
| 2 | Right-click ROS2_LidarStream → `Open Graph` | |
| 3 | Search for the nodes → drag them onto the canvas (4 nodes) | `On Playback Tick` · `Isaac Read Lidar Beams` · `ROS2 Publish Laser Scan` · `Isaac Read Simulation Time` |
| 4 | Connect the wires | Table below |
| 5 | Select Read Lidar Beams → Lidar Prim → `Add Target...` | `/World/SimpleRobot/Front_Sensor/Lidar` |
| 6 | Select Publish Laser Scan → Topic Name | `scan_lidar` |
| 7 | Check Frame Id | `sim_lidar` (default) |

| Output (from) | Input (to) |
|---|---|
| `Tick` of On Playback Tick | `Exec In` of Read Lidar Beams |
| `Exec Out` of Read Lidar Beams | `Exec In` of Publish Laser Scan |
| `Azimuth Range` · `Depth Range` · `Horizontal Fov` · `Horizontal Resolution` · `Intensities Data` · `Linear Depth Data` · `Num Cols` · `Num Rows` · `Rotation Rate` of Read Lidar Beams | The input of the same name on Publish Laser Scan |
| `Simulation Time` of Read Simulation Time | `Time Stamp` of Publish Laser Scan |

### Camera → Image

| Step | Action | Value |
|---|---|---|
| 8 | Right-click World → `Create > Visual Scripting > Action Graph` → rename → `Open Graph` | `ROS2_Camera` |
| 9 | Drag in 3 nodes | `On Playback Tick` · `Isaac Create Render Product` · `ROS2 Camera Helper` |
| 10 | Connect the wires | `Tick` → `Exec In`, `Exec Out` → `Exec In`, `Render Product Path` → `Render Product Path` |
| 11 | Create Render Product → Camera Prim → `Add Target...` | `Robot_Camera` |
| 12 | Camera Helper → Type · Topic Name · Frame Id | `rgb` · `rgb` · `sim_camera` |
| 13 | ▶ Play | |

## 4. Checking the Topics (New Terminal)

- Isaac Sim must be in ▶ Play.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list | grep -E 'scan_lidar|rgb'
ros2 topic hz /scan_lidar
ros2 topic echo /scan_lidar --once --no-arr
```

- Stop `ros2 topic hz` with `Ctrl` + `C`.

## 5. RViz2

```bash
source /opt/ros/jazzy/setup.bash
rviz2
```

| Step | Action | Value |
|---|---|---|
| 1 | Global Options → Fixed Frame (type it in) | `sim_lidar` |
| 2 | Add → By topic → `/scan_lidar` → LaserScan → OK, Size (m) | `0.05` |
| 3 | Add → By topic → `/rgb` → Image → OK | |

- You can also open everything at once with the config file in the repository.

```bash
rviz2 -d ~/nvidia-dli-lecture/07_ros2/rviz/simple_robot.rviz
```

## 6. The Same Thing in Code

- Close the Isaac Sim window first, then run this.

- Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 07_ros2/publish_ros2.py
```

```text
Publishing topics: /scan_lidar (frame_id sim_lidar), /rgb (frame_id sim_camera)
Press Ctrl+C to finish.
```

- Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic hz /scan_lidar
ros2 topic echo /scan_lidar --once --no-arr
rviz2 -d ~/nvidia-dli-lecture/07_ros2/rviz/simple_robot.rviz
```

```text
header:
  stamp:
    sec: 36
    nanosec: 700001914
  frame_id: sim_lidar
angle_min: -3.1415927410125732
angle_max: 3.134611129760742
angle_increment: 0.006981316953897476
time_increment: 5.555555617320351e-05
scan_time: 0.05000000074505806
range_min: 0.4000000059604645
range_max: 100.0
ranges: '<sequence type: float, length: 900>'
intensities: '<sequence type: float, length: 900>'
```

### Watching While Driving the Robot

```bash
source /opt/ros/jazzy/setup.bash
~/isaacsim/python.sh 07_ros2/publish_ros2.py --keyboard
```

- Click the viewport in the Isaac Sim window, then use W · A · S · D. The points and the image in RViz2 move along with the robot.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `ros2: command not found` | Run `source /opt/ros/jazzy/setup.bash` in this terminal |
| `No ROS 2 environment` (publish_ros2.py) | Run `source /opt/ros/jazzy/setup.bash` first in the same terminal |
| `source` gives an error that it cannot find `setup.sh` | The shell is zsh. Use `source /opt/ros/jazzy/setup.zsh` |
| `/scan_lidar` is missing from `ros2 topic list` | Check that Isaac Sim is in ▶ Play and that both terminals have the same `ROS_DOMAIN_ID` |
| No points show in RViz2 | Check that Fixed Frame is `sim_lidar` |
| Points form a circle right next to the robot | The lidar is seeing the wheels → raise Translate Z of the Lidar |

## All Options

| Option | Meaning |
|---|---|
| `--seconds S` | Finishes after this time (keeps running if not given) |
| `--keyboard` | Opens a window and drives with W A S D |
| `--gui` | Opens a window |
| `--save USD` | Saves the scene before Play to a file |

- Next: [8. Importing a URDF Robot](../08_urdf_import/README.md)
