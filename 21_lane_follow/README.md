# 21. Following the Lane with the Camera: Segmentation + Controller — Command Sheet

- This lesson turns the Lesson 20 model into a ROS 2 node, so that Pinky Pro follows the right lane of Pink City by looking only at the camera image. It follows [20. Training a Model That Recognizes the Road](../20_road_segmentation/README.md).

## 1. Setup

- `work/road_model/road_seg.onnx` must exist (Lesson 20).

```bash
sudo apt install ros-jazzy-rqt-image-view      # only once (skipped if already installed)
cd ~/nvidia-dli-lecture
git pull
ls work/road_model/road_seg.onnx
```

- In every terminal, run `source /opt/ros/jazzy/setup.bash` first. If you share a network with other ROS 2 machines, then set the same number everywhere, for example `export ROS_DOMAIN_ID=83`.

## 2. Terminal 1: Pink City + Pinky Pro

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 16_pink_city/pink_city.py --ros2 --gui --hide-lidar --start -1.15 0.5 -90
```

- `--start -1.15 0.5 -90` = start in the outer lane on the left side of the ring road, facing down (-Y).
- `--hide-lidar` = do not draw the lidar beams (beams that show up in the robot camera image disturb the recognition).
- Press `F7` in the simulator window to hide the panels and see only the scene, large. Press it again to bring them back.

## 3. Terminal 2: Viewing the Recognition Result

```bash
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view /lane/debug
```

- The view is empty until the node is started.

## 4. Terminal 3: The Lane Following Node

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/nvidia-dli-lecture/21_lane_follow/lane_follow.py
```

```text
[INFO] [lane_follow]: Model road_seg.onnx, speed 0.15 m/s, gain 1.6. Waiting for /camera/image_raw.
[INFO] [lane_follow]: Lane following: 42 images/s, offset -0.04
[INFO] [lane_follow]: Lane following: 42 images/s, offset +0.04
[INFO] [lane_follow]: Lane following: 41 images/s, offset -0.07
```

- When you end it with `Ctrl` + `C`, the node sends a stop command before it exits, so the robot stops.

## 5. Check

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /cmd_vel --once
```

```text
linear:
  x: 0.1406158312958435
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.10009779951100257
```

## 6. Trying Other Values

```bash
python3 ~/nvidia-dli-lecture/21_lane_follow/lane_follow.py --ros-args -p speed:=0.2 -p gain:=1.8
```

| Parameter | Default | Meaning |
|---|---|---|
| `speed` | 0.15 | Forward speed [m/s]. Reduced automatically when turning hard (minimum 35 %) |
| `gain` | 1.6 | Turning speed when the target is at the edge of the image [rad/s] |
| `model` | `work/road_model/road_seg.onnx` | The Lesson 20 model |

## 7. Seeing the Limit: Driving in the Inner Lane

- Close terminal 1 and start it again without `--start`, then run the node in terminal 3 again.

```bash
~/isaacsim/python.sh 16_pink_city/pink_city.py --ros2 --gui --hide-lidar
```

- In this direction the right lane is the inner one, so the entrance of the three-way intersection is open on the right. On the lesson PC the robot entered the side road at the three-way intersection, then drifted toward the park corner at the four-way intersection, and after about 20 seconds got caught on the tree at the corner and could not go further. All this time the node keeps printing `Lane following` (the road is visible, but it is not the way to go). The next lesson solves this by adding the position on the map.

## Results on the Lesson PC

| Item | Value |
|---|---|
| One lap (about 8 m) | 59 s |
| Continuous driving | 17.7 m in 129 s (more than two laps), 0.137 m/s on average |
| Difference from the middle of the lane on straight sections | 1 cm on average, 5 cm at most (always toward the inside) |
| Image processing | 35 ~ 48 images per second (CPU. Lower when something else such as screen recording runs at the same time) |

## Troubleshooting

| Symptom | Fix |
|---|---|
| "Model not found" | Run `train.py` of Lesson 20 first |
| The node is running but the robot does not move | Check that `ROS_DOMAIN_ID` is the same as in terminal 1, and that images arrive with `ros2 topic hz /camera/image_raw` |
| "Road lost, stopped" | The camera does not see the road (facing a wall, or on the sidewalk). Restart the simulator to return to the start position |
| Goes into a side road or stops at the four-way intersection | Without `--start` the robot starts in the inner lane and meets the forks. This lesson uses the outer lane (`--start -1.15 0.5 -90`) |
| Sways left and right | Lower `gain` (for example 1.2) |
| Pushed outward on curves | Lower `speed` or raise `gain` |
