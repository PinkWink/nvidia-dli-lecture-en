# 22. Giving Commands by Place Name: Localization + Lane Following — Command Sheet

- Give place names, as in "from PinkLAB to the park", and Pinky Pro drives there, keeping to its lane and choosing a direction at each intersection. It combines the localization (AMCL) of Lesson 18 with the lane following of Lesson 21. It follows [21. Following the Lane with the Camera](../21_lane_follow/README.md).

## 1. Setup

- Required: the map from Lesson 17 (`work/pink_city/pink_city_map.yaml`) and the model from Lesson 20 (`work/road_model/road_seg.onnx`).

```bash
cd ~/nvidia-dli-lecture
git pull
ls work/pink_city/pink_city_map.yaml work/road_model/road_seg.onnx
```

- In every terminal, run `source /opt/ros/jazzy/setup.bash` first. If you share a network with other ROS 2 machines, then set the same number everywhere, for example `export ROS_DOMAIN_ID=83`.

## 2. Terminal 1: Pink City + Pinky Pro

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 16_pink_city/pink_city.py --ros2 --gui --hide-lidar
```

- This time `--start` is not given. Localization is right from the start only when the robot starts where it stood when the map was made.

## 3. Terminal 2: robot_state_publisher

```bash
source /opt/ros/jazzy/setup.bash
ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=true \
    -p robot_description:="$(cat ~/nvidia-dli-lecture/work/pinky_description/urdf/pinky.urdf)"
```

## 4. Terminal 3: Localization (Map Server + AMCL)

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup localization_launch.py \
    map:=$HOME/nvidia-dli-lecture/work/pink_city/pink_city_map.yaml \
    params_file:=$HOME/nvidia-dli-lecture/18_pinky_nav2/nav2_params.yaml use_sim_time:=True
```

- Only the localization part of Nav2 is started. Path planning and control are not started (our node does the driving).

## 5. Terminals 4 · 5: Views to Watch

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
rviz2 -d ~/nvidia-dli-lecture/22_city_mission/rviz/city.rviz --ros-args -p use_sim_time:=true
```

```bash
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view /lane/debug
```

- To put the three windows (simulator · RViz2 · rqt_image_view) side by side: close the `Displays` and `Navigation 2` panels of RViz2 with `X` and zoom the map out a little with the mouse wheel. In the simulator window, hide the panels with `F7`.

## 6. Terminal 6: The Command

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/nvidia-dli-lecture/22_city_mission/city_driver.py pinklab park
```

```text
[INFO] [city_driver]: Places to visit: pinklab → park. Waiting for the position (map → base_footprint) and the camera image.
[INFO] [city_driver]: Departing → pinklab: now on road 'south-west', intersections to pass west → center
[INFO] [city_driver]: Intersection 'west': right turn → center-west
[INFO] [city_driver]: Crossing intersection: position (-1.00, -0.32), goal pinklab
[INFO] [city_driver]: Lane following: position (-0.71, -0.11), goal pinklab
[INFO] [city_driver]: Intersection 'center': straight → center-east
[INFO] [city_driver]: Crossing intersection: position (-0.29, -0.09), goal pinklab
[INFO] [city_driver]: Crossing intersection: position (+0.12, -0.10), goal pinklab
[INFO] [city_driver]: Arrived: pinklab  (city coordinates +0.53, -0.09)
[INFO] [city_driver]: Departing → park: now on road 'center-east', intersections to pass east → south
[INFO] [city_driver]: Lane following: position (+0.62, -0.11), goal park
[INFO] [city_driver]: Intersection 'east': right turn → east-south
[INFO] [city_driver]: Crossing intersection: position (+0.90, -0.23), goal park
[INFO] [city_driver]: Lane following: position (+0.93, -0.50), goal park
[INFO] [city_driver]: Lane following: position (+0.80, -0.83), goal park
[INFO] [city_driver]: Lane following: position (+0.42, -0.91), goal park
[INFO] [city_driver]: Intersection 'south': right turn → center-south
[INFO] [city_driver]: Crossing intersection: position (+0.12, -0.79), goal park
[INFO] [city_driver]: Arrived: park  (city coordinates +0.09, -0.52)
[INFO] [city_driver]: Visited every place. Done.
```

- The `Crossing intersection` and `Lane following` lines report the current state and position (city coordinates) every 4 seconds, so the numbers differ a little on every run.
- If you give several places, the robot visits them in order.

```bash
python3 ~/nvidia-dli-lecture/22_city_mission/city_driver.py apartment academy pinklab park
python3 ~/nvidia-dli-lecture/22_city_mission/city_driver.py --list
```

- To run it again, close and restart terminals 1 and 3 (this puts the robot and the localization back at the start).

## Places

| Place name | Point on the road (city coordinates) | Which road |
|---|---|---|
| `pinklab` | (0.525, 0) | center ~ east (in front of the head office) |
| `academy` | (-0.655, 0) | center ~ west (in front of Pink Academy) |
| `park` | (0, -0.525) | center ~ south (beside the park) |
| `apartment` | (1.05, -0.55) | east ~ south ring road (beside the apartments) |

- To add a place, put one line with its name and a point on the road center line into `PLACES` in `city_driver.py`.

## Results on the Lesson PC

| Command | Result | Time taken | Distance driven | Intersections |
|---|---|---|---|---|
| `pinklab park` | Arrived at both places | 46 s | 4.0 m | 4 (3 right turns, 1 straight) |
| `apartment academy pinklab park` | Arrived at all four places | About 2 min | 10.5 m | 10 (6 right turns, 2 left turns, 2 straight) |

- The times were measured while recording the screen (from the first `Departing` to the last `Arrived`).

## Troubleshooting

| Symptom | Fix |
|---|---|
| Stuck at "Waiting for the position and the camera image" | Check that terminal 3 (localization) reached `Managed nodes are active` and that terminal 2 is running |
| Turns the wrong way at an intersection | The localization is off. In RViz2, check that the red lidar points overlap the walls of the map. Restart terminals 1 and 3 |
| "Unknown place" | Check the names with `--list` (`pinklab` · `academy` · `park` · `apartment`) |
| Terminal 1 was started with `--start` | The origin of the map and the place of the robot differ, so the position is wrong. Start it without `--start` |
| The names are hard to type | To change the names, edit the keys of `PLACES` |
