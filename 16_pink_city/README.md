# 16. Building Pink City: A Small City for Pinky Pro — Command Sheet

- This lesson builds **City of Pink (Pink City)** in code, a small 3 × 3 m city for Pinky Pro to drive around. It is the stage for the next lessons (map building · autonomous driving). This follows [15. Publishing Pinky Pro's Sensors and Position over ROS 2](../15_pinky_ros2_topics/README.md).

## 1. Setup

- The setup of Lesson 11 (`bash 11_pinky_import/prepare_pinky.sh`) must be done. The robot URDF and the PinkLAB logo image (`pinklab_logo.png` from the [official repository](https://github.com/pinklab-art/pinky_pro)) come from there.

```bash
cd ~/nvidia-dli-lecture
git pull
```

## 2. Building the City

```bash
~/isaacsim/python.sh 16_pink_city/pink_city.py --save work/pink_city/pink_city.usd
```

```text
Pink City: 3.0 × 3.0 m, road width 0.4 m, block 0.65 m
Scene saved: /home/user/nvidia-dli-lecture/work/pink_city/pink_city.usd
Photo saved: /home/user/nvidia-dli-lecture/work/pink_city/pink_city_overview.png
Photo saved: /home/user/nvidia-dli-lecture/work/pink_city/pink_city_top.png
...
```

- The floor · sign images (`floor.png`, `sign_*.png` …), 7 photos and the scene file are created in `work/pink_city/`.

## 3. Viewing in a Window · Driving with the Keyboard

```bash
~/isaacsim/python.sh 16_pink_city/pink_city.py --gui            # city only
~/isaacsim/python.sh 16_pink_city/pink_city.py --robot --gui    # add Pinky Pro and drive with W A S D
```

- Click the viewport once, then W (forward) S (back) A (left) D (right). Close the window to exit.

## 4. Opening It Connected to ROS 2

```bash
source /opt/ros/jazzy/setup.bash
~/isaacsim/python.sh 16_pink_city/pink_city.py --ros2 --gui
```

- The graphs of Lessons 14 · 15 are attached: subscribing to `/cmd_vel`, publishing `/scan` · `/odom` · `/tf` · `/joint_states` · `/camera/image_raw` · `/imu` · `/clock`. From the next lesson on, we start with this command.

## City Dimensions

| Item | Value |
|---|---|
| Overall | 3 × 3 m, origin at the center |
| Outer wall | 0.35 m high, 0.04 m thick |
| Road width | 0.4 m (0.2 m per lane) |
| Ring road | Center line 1.05 m from the origin, corners are curves of radius 0.3 m |
| Cross road | One along the X axis · one along the Y axis |
| Intersections | 1 four-way in the middle + 4 three-way where the cross road meets the ring road |
| Blocks | Four of 0.65 × 0.65 m |
| Robot start position | (-1.05, -0.5), facing +Y (left side of the ring road) |

| Block | Contents | Height |
|---|---|---|
| Top right | PinkLAB headquarters (logo sign on the roof) | 0.55 m |
| Top left | Pink Academy (rooftop · entrance signs) + shop | 0.26 m · 0.38 m |
| Bottom right | L-shaped apartments | 0.44 m · 0.32 m |
| Bottom left | Park: 5 trees · pond · kiosk | Trees 0.20 ~ 0.26 m |

## Options

| Option | Meaning |
|---|---|
| `--gui` | Opens a window |
| `--robot` | Adds Pinky Pro (keyboard driving) |
| `--ros2` | Adds Pinky Pro and connects it to ROS 2 |
| `--seconds N` | Exits after N seconds when running `--ros2` without a window |
| `--start X Y YAW` | Start position [m] and heading [deg] of the robot. Default `-1.05 -0.5 90` (used in Lesson 21) |
| `--hide-lidar` | Does not draw the lidar beams in the window (used in Lesson 21) |
| `--sim-control` | Allows controlling the simulator through ROS 2 services. Together with `--ros2` (used in Lesson 36) |
| `--save file.usd` | Saves the scene |
| `--photo folder` | Folder to save the photos in (default `work/pink_city`) |

## Troubleshooting

| Symptom | Fix |
|---|---|
| "PinkLAB logo image not found, so only the text was used" | Run `bash 11_pinky_import/prepare_pinky.sh` first |
| `--robot` says the URDF is missing | Same as above |
| `--ros2` says "ROS 2 environment not found" | Run `source /opt/ros/jazzy/setup.bash` in the same terminal |
| The sign text looks small and blocky | The DejaVu font is missing. `sudo apt install fonts-dejavu-core` |
