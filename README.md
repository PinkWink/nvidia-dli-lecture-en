# nvidia-dli-lecture-en

Example code for the PinkLAB Isaac Sim course on YouTube ([@pinklab_en](https://www.youtube.com/@pinklab_en)). This is the English edition; folders are added as the lessons are published.

- Korean edition: [PinkWink/nvidia-dli-lecture](https://github.com/PinkWink/nvidia-dli-lecture)

## Reference Environment

| Item | Version |
|---|---|
| Operating system | Ubuntu 24.04 |
| Isaac Sim | 5.1.0 (installed in `~/isaacsim`) |
| NVIDIA driver | 580 or later |
| GPU | RTX series, 16 GB VRAM recommended |

All code was run and checked in this environment.

## Getting the Code

```bash
cd ~
git clone https://github.com/PinkWink/nvidia-dli-lecture-en.git nvidia-dli-lecture
cd ~/nvidia-dli-lecture
```

- The clone goes into a folder named `nvidia-dli-lecture`, so every command in the lessons uses `~/nvidia-dli-lecture`.
- Get the code for new lessons with `git pull`.

## Command Sheets

The terminal commands typed in each video are collected, in order, in the documents below. Copy and paste them while you watch.

| Lesson | Command sheet | Code |
|---|---|---|
| 1. Installing Isaac Sim 5.1 | [01_install/README.md](01_install/README.md) | `check_env.sh` checks the PC, `install_isaacsim.sh` downloads and installs, `verify_install.sh` verifies the installation |
| 2. Launching Isaac Sim and the Screen Layout | [02_launch/README.md](02_launch/README.md) | `hello_isaacsim.py` starts Isaac Sim from Python |
| 3. First Scene: Physics Basics with a Falling Cube | [03_first_scene/README.md](03_first_scene/README.md) | `falling_cube.py` rigid body, collider and ground in code |
| 4. Building a Robot: Body · Wheels · Revolute Joints · Drive | [04_build_robot/README.md](04_build_robot/README.md) | `build_robot.py` body, wheels, joints and drive in code |
| 5. Driving the Robot: Articulation Root · Differential Controller · Keyboard | [05_control/README.md](05_control/README.md) | `drive_robot.py` velocity commands and a keyboard control graph |
| 6. Adding Sensors: Camera · 2D Lidar | [06_sensors/README.md](06_sensors/README.md) | `add_sensors.py` camera image and lidar distances |
| 7. Sending Data over ROS 2: LaserScan · Camera · RViz2 | [07_ros2/README.md](07_ros2/README.md) | `publish_ros2.py` publishes the lidar and camera as ROS 2 topics |
| 8. Importing a URDF Robot: Reading carter.urdf · URDF Importer | [08_urdf_import/README.md](08_urdf_import/README.md) | `import_carter.py` reads the URDF and imports it with the URDF Importer |
| 9. Driving the Imported Robot: Ground · Joints · Differential Controller · Speed Limit | [09_carter_drive/README.md](09_carter_drive/README.md) | `drive_carter.py` wheel velocities, differential controller and speed limit for the imported Carter |
| 10. Adding Sensors to the Imported Robot · The Ready-Made Robot Nova Carter | [10_carter_sensors/README.md](10_carter_sensors/README.md) | `carter_sensors.py` camera and lidar on the imported Carter, `nova_carter.py` lists the sensors and joints of Nova Carter |
| 11. Importing Your Own Robot: Pinky Pro (Building the URDF · Import · Motors) | [11_pinky_import/README.md](11_pinky_import/README.md) | `prepare_pinky.sh` builds the Pinky Pro URDF and face images, `import_pinky.py` reads the URDF, imports Pinky Pro and drives it, `make_faces.py` saves one PNG per face |
| 12. Pinky Pro Sensors: Lidar · Camera · Ultrasonic · IMU | [12_pinky_sensors/README.md](12_pinky_sensors/README.md) | `pinky_sensors.py` adds a lidar, camera, ultrasonic sensor and IMU and reads their values |
| 13. Pinky Pro Screen (LCD) and LED Bar | [13_pinky_lcd_led/README.md](13_pinky_lcd_led/README.md) | `pinky_face_led.py` shows a face on the LCD and lights the LED bar |
| 14. Driving Pinky Pro over ROS 2: cmd_vel Subscriber · teleop | [14_pinky_ros2/README.md](14_pinky_ros2/README.md) | `pinky_ros2.py` subscribes to `/cmd_vel` and publishes odometry, tf, joint states and sensors |
| 15. Publishing Pinky Pro's Sensors and Position over ROS 2 · RViz2 | [15_pinky_ros2_topics/README.md](15_pinky_ros2_topics/README.md) | `rviz/pinky.rviz` RViz2 config (the graphs are built by `14_pinky_ros2/pinky_ros2.py`) |
| 16. Building Pink City: A Small City for Pinky Pro | [16_pink_city/README.md](16_pink_city/README.md) | `pink_city.py` builds the 3 × 3 m Pink City, optionally with Pinky Pro and ROS 2 |
| 17. Mapping Pink City: slam_toolbox | [17_pinky_slam/README.md](17_pinky_slam/README.md) | `mapper_params.yaml` slam_toolbox settings, `drive_city.py` drives one tour of the city while mapping |
| 18. Autonomous Driving in Pink City: AMCL · Nav2 | [18_pinky_nav2/README.md](18_pinky_nav2/README.md) | `nav2_params.yaml` Nav2 settings for the small city, `rviz/nav2.rviz` RViz2 config |
| 19. Collecting Road Recognition Data: Camera Images and Ground-Truth Masks | [19_road_dataset/README.md](19_road_dataset/README.md) | `collect_dataset.py` collects camera images and ground-truth masks all over Pink City |
| 20. Training a Model That Recognizes the Road: Segmentation | [20_road_segmentation/README.md](20_road_segmentation/README.md) | `train.py` trains a small U-Net and exports ONNX, `check_onnx.py` runs the ONNX model with OpenCV |
