# 17. Mapping Pink City: slam_toolbox — Command Sheet

- Drive Pinky Pro around Pink City, build a map with the lidar, and save it. It follows [16. Building Pink City](../16_pink_city/README.md).

- The roads are painted on the ground, so the lidar does not see them. The map in this lesson shows only walls, buildings and trees.

## 1. Setup (once)

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-teleop-twist-keyboard
```

- You need 5 terminals. In every terminal, run `source /opt/ros/jazzy/setup.bash` first. If other ROS 2 machines are on the same network, also set the same number in every terminal, for example `export ROS_DOMAIN_ID=83`.

## 2. Terminal 1: Pink City + Pinky Pro

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 16_pink_city/pink_city.py --ros2 --gui
```

## 3. Terminal 2: robot_state_publisher

```bash
source /opt/ros/jazzy/setup.bash
ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=true \
    -p robot_description:="$(cat ~/nvidia-dli-lecture/work/pinky_description/urdf/pinky.urdf)"
```

## 4. Terminal 3: slam_toolbox

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=$HOME/nvidia-dli-lecture/17_pinky_slam/mapper_params.yaml use_sim_time:=true
```

## 5. Terminal 4: RViz2

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
rviz2 -d ~/nvidia-dli-lecture/17_pinky_slam/rviz/slam.rviz --ros-args -p use_sim_time:=true
```

## 6. Terminal 5: Driving the Robot

- By hand:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

- Or one automatic tour (about 100 seconds):

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/nvidia-dli-lecture/17_pinky_slam/drive_city.py
```

```text
Passed point 1 / 21
...
Passed point 21 / 21
Arrived. The robot has been stopped.
```

## 7. Saving the Map

- In terminal 5 (leave slam_toolbox running):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/nvidia-dli-lecture/work/pink_city/pink_city_map \
    --ros-args -p use_sim_time:=true
```

```text
[INFO] [map_saver]: Map saved successfully
```

```bash
cat ~/nvidia-dli-lecture/work/pink_city/pink_city_map.yaml
```

```text
image: pink_city_map.pgm
mode: trinary
resolution: 0.020
origin: [-1.100, -2.599, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

- Two files are created: `pink_city_map.pgm` (the image) and `pink_city_map.yaml` (its description). The numbers in `origin` differ a little from drive to drive.

## Values Changed from the Official Settings

- `17_pinky_slam/mapper_params.yaml` starts from `pinky_navigation/params/mapper_params.yaml` in the [official repository](https://github.com/pinklab-art/pinky_pro) and was changed to fit the small city.

| Value | Official | This lesson | Reason |
|---|---|---|---|
| `resolution` | 0.05 | 0.02 | Size of one map cell [m]. The 0.4 m road width goes from 8 cells to 20 cells |
| `minimum_travel_distance` | 0.5 | 0.1 | A scan is added to the map every time the robot moves this far [m] |
| `minimum_travel_heading` | 0.5 | 0.1 | A scan is added every time the robot turns this much [rad] |
| `map_update_interval` | 5.0 | 1.0 | Interval at which the map is published [s] |
| `max_laser_range` | 10.0 | 6.0 | Maximum lidar distance used for the map [m] |

## Troubleshooting

| Symptom | Fix |
|---|---|
| No map appears in RViz2 | Check that the slam_toolbox terminal shows no errors and that you passed `use_sim_time:=true`. Check that the lidar is publishing with `ros2 topic hz /scan` |
| slam_toolbox keeps printing "Message Filter dropping message" | robot_state_publisher (terminal 2) is not running, or `use_sim_time` is missing |
| The map is drawn over itself, or walls are doubled | The robot turned too fast. Drive slowly. To start over, restart slam_toolbox |
| Maps or coordinates from other machines get mixed in | Use the same new `ROS_DOMAIN_ID` in every terminal |
| `drive_city.py` goes to the wrong place | Run it right after starting the simulator (while the robot is at its start position) |
