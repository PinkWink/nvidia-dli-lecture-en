# 18. Autonomous Driving in Pink City: AMCL · Nav2 — Command Sheet

- On the map saved in Lesson 17, estimate the position of Pinky Pro (AMCL) and let it drive by itself to a destination you give it (Nav2). It follows [17. Mapping Pink City](../17_pinky_slam/README.md).

- The robot in this lesson does not know about roads. The map has only walls, buildings and trees, so it cuts across the sidewalks and takes the shortest way.

## 1. Setup (once)

- You need the map from Lesson 17 (`work/pink_city/pink_city_map.yaml` · `.pgm`). Build the navigation package of the Pinky Pro [official repository](https://github.com/pinklab-art/pinky_pro) (the repository was cloned to `~/pinky_pro` in Lesson 11).

```bash
cd ~/pinky_pro
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pinky_navigation
```

```text
Summary: 1 package finished
```

- In every terminal, run `source /opt/ros/jazzy/setup.bash` first. If you share a network with other ROS 2 machines, also set the same number in every terminal, for example `export ROS_DOMAIN_ID=83`.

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

## 4. Terminal 3: Nav2 (Map Server · AMCL · Path Planning · Control)

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
ros2 launch pinky_navigation bringup_launch.xml \
    map:=$HOME/nvidia-dli-lecture/work/pink_city/pink_city_map.yaml \
    params_file:=$HOME/nvidia-dli-lecture/18_pinky_nav2/nav2_params.yaml use_sim_time:=True
```

- It is ready when `Managed nodes are active` appears twice (localization · navigation).

## 5. Terminal 4: RViz2

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
rviz2 -d ~/nvidia-dli-lecture/18_pinky_nav2/rviz/nav2.rviz --ros-args -p use_sim_time:=true
```

- The Navigation 2 panel on the left must show Navigation: active and Localization: active.

## 6. Giving a Destination

- Click `Nav2 Goal` at the top of RViz2, press on the place on the map you want to go to, drag in the direction the robot should face, and release.

- You can also give it with a command (terminal 5):

```bash
source /opt/ros/jazzy/setup.bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: -2.1}, orientation: {w: 1.0}}}}"
```

```text
Goal finished with status: SUCCEEDED
```

- Return to the starting point:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

- Map coordinates: the starting point is (0, 0), and the direction the robot first faced is +x. City coordinates (X, Y) become map coordinates (Y + 0.5, -X - 1.05).

## 7. When Localization Is Off

- Click `2D Pose Estimate` at the top of RViz2, press on the place on the map where the robot really is, drag in the direction the robot is facing, and release.

- You do not need it in this lesson. When the simulator is restarted, the robot starts at the same spot as when the map was made, and `initial_pose: [0, 0, 0]` in the settings is that spot.

## Values Changed from the Official Settings

- `18_pinky_nav2/nav2_params.yaml` changes only the values below from `pinky_navigation/params/nav2_params.yaml` in the official repository. The launch file (`bringup_launch.xml`) and the RViz2 config (only the view is zoomed in) are the official ones.

| Value | Official | This lesson | Meaning |
|---|---|---|---|
| costmap `resolution` | 0.05 | 0.02 | Size of one costmap cell [m]. Same as the map |
| local_costmap `width` · `height` | 3 | 2 | Size of the costmap that covers only the area around the robot [m] |
| `lookahead_dist` | 0.6 | 0.25 | How far ahead on the path the point to follow is [m] |
| `min` · `max_lookahead_dist` | 0.3 · 0.9 | 0.15 · 0.4 | Range of the value above |
| `curvature_lookahead_dist` | 0.6 | 0.25 | Distance to look ahead when checking how much the path bends [m] |
| `approach_velocity_scaling_dist` | 0.6 | 0.3 | Distance before the goal where slowing down starts [m] |
| `xy_goal_tolerance` | 0.25 | 0.08 | Distance that counts as arrived [m] |
| `required_movement_radius` | 0.5 | 0.2 | Moving less than this in 10 seconds counts as stuck [m] |
| planner `tolerance` | 0.5 | 0.1 | Distance allowed when no path can be found close to the goal [m] |
| `use_sim_time` | false | true | Use simulation time |

## Results on the Lesson PC

| Order | Goal (map coordinates) | How it was given | Result | Time taken |
|---|---|---|---|---|
| 1 | Middle of the upper road, about (1.55, -1.05) | `Nav2 Goal` in RViz2 | Arrived | 13 s |
| 2 | (1.0, -2.1) across from the headquarters | Command in terminal 5 | Arrived | 13 s |
| 3 | (0.0, 0.0) starting point | Command in terminal 5 | Arrived | 29 s |

- These are the three goals sent one after another in the video. The robot goes starting point → 1 → 2 → 3 without a break.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Package 'pinky_navigation' not found` | Do the build in section 1, then run `source ~/pinky_pro/install/setup.bash` in that terminal |
| No map appears · `map_server` error | Check that the file at the `map:=` path exists (saving the map in Lesson 17) |
| The Navigation panel stays inactive | Check that robot_state_publisher (terminal 2) and the simulator are running, and that you passed `use_sim_time:=True` |
| The robot does not move after a goal is given · "Failed to make progress" | The goal is inside a building or too close to a wall. Pick an empty spot |
| The lidar points and the walls of the map do not line up | Localization is off → tell it again with `2D Pose Estimate` |
| You want to start over from the beginning | Restart both terminal 3 (Nav2) and terminal 1 (the simulator) |
