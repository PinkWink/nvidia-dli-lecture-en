# nvidia-dli-lecture-en

Example code for the PinkLAB Isaac Sim course on YouTube ([@pinklab_en](https://www.youtube.com/@pinklab_en)). This is the English edition; the folders cover lessons 1 to 55; videos are published in order.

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
| 21. Following the Lane with the Camera: Segmentation + Controller | [21_lane_follow/README.md](21_lane_follow/README.md) | `lane_follow.py` |
| 22. Giving Commands by Place Name: Localization + Lane Following | [22_city_mission/README.md](22_city_mission/README.md) | `city_driver.py`, `rviz/city.rviz` |
| 23. SIL · HIL and the Script Editor: Working with a Scene from Code | [23_script_editor/README.md](23_script_editor/README.md) | `01_usd_api.py`, `02_core_api.py`, `03_drive_pinky.py` |
| 24. Getting Ready for Isaac ROS: Running Person Segmentation in a Container | [24_isaac_ros/README.md](24_isaac_ros/README.md) | `download_assets.sh` |
| 25. Isaac ROS Person Segmentation with an Isaac Sim Camera: SIL | [25_isaac_ros_sim/README.md](25_isaac_ros_sim/README.md) | `person_watch.py` |
| 26. Imitating HIL: Watching and Limiting the Robot Computer's Resources | [26_hil/README.md](26_hil/README.md) | `computer_monitor.py` |
| 27. Making Synthetic Data: A Warehouse Pallet Jack Dataset with Replicator | [27_palletjack_sdg/README.md](27_palletjack_sdg/README.md) | `make_dataset.py` |
| 28. Training YOLO with Synthetic Data: Finding Pallet Jacks in Real Warehouse Photos | [28_palletjack_detect/README.md](28_palletjack_detect/README.md) | `to_yolo.py` |
| 29. Getting Started with Isaac Lab: The Idea of Reinforcement Learning, Installation, a Tour | [29_isaac_lab/README.md](29_isaac_lab/README.md) | Commands only |
| 30. First Reinforcement Learning: Creating a Cartpole Project and Training It | [30_cartpole_train/README.md](30_cartpole_train/README.md) | Commands only |
| 31. A Closer Look at Cartpole: Playback, Training Curves, Task Code | [31_cartpole_code/README.md](31_cartpole_code/README.md) | Commands only |
| 32. PinkLAB Rotary Inverted Pendulum: Standing It Up with a Reward You Design | [32_pinklab_pendulum/README.md](32_pinklab_pendulum/README.md) | `pendulum_env.py`, `play.py`, `ppo_cfg.py`, `train.py`, `model/model_v3_nodisc.usd` |
| 33. PinkLAB Rotary Inverted Pendulum 2: Retraining with Delay · Friction · Sensor Noise | [33_pendulum_real/README.md](33_pendulum_real/README.md) | Commands only |
| 34. Making a Quadruped Robot Walk: ANYmal Locomotion Training | [34_quadruped/README.md](34_quadruped/README.md) | Commands only |
| 35. Two Pinky Pros in Pink City: Namespaces and Simultaneous Autonomous Driving | [35_two_pinkys/README.md](35_two_pinkys/README.md) | `start_nav2.py`, `two_pinky_nav2.launch.py`, `two_pinkys.py`, `rviz/nav2_namespaced.rviz` |
| 36. Controlling the Simulator with ROS 2: Automated Autonomous Driving Tests | [36_auto_test/README.md](36_auto_test/README.md) | `nav_test.py` |
| 37. Importing PL-2M: A Mobile Dual-Arm Robot into Isaac Sim | [37_pl2m_import/README.md](37_pl2m_import/README.md) | `import_pl2m.py`, `prepare_pl2m.sh` |
| 38. Building the PinkLAB Booth: Moving a MuJoCo Scene into Isaac Sim | [38_pl2m_booth/README.md](38_pl2m_booth/README.md) | `make_booth.py` |
| 39. Moving PL-2M: Drive Values for the Wheels, Arms and Grippers | [39_pl2m_drive/README.md](39_pl2m_drive/README.md) | `pl2m_drive.py` |
| 40. Gravity on the PL-2M Arms: Effects and Compensation | [40_pl2m_gravity/README.md](40_pl2m_gravity/README.md) | `pl2m_gravity.py` |
| 41. Connecting PL-2M to ROS 2: Trajectories from ROS 2, Gravity Compensation Inside the Robot | [41_pl2m_ros2/README.md](41_pl2m_ros2/README.md) | `check_ripple.py`, `pl2m_ros2.py`, `send_pose.py`, `trajectory_server.py` |
| 42. Planning Arm Paths with MoveIt: Give Only a Goal and It Finds a Collision-Free Path | [42_pl2m_moveit/README.md](42_pl2m_moveit/README.md) | `add_obstacle.py`, `move_arm.py`, `moveit.launch.py`, `obstacle.py`, `pl2m_moveit.py`, `prepare_moveit.sh` |
| 43. Picking Up a Cup: Grip with the Gripper, Lift, and Report the Weight in the Hand | [43_pl2m_pick/README.md](43_pl2m_pick/README.md) | `pick_cup.py`, `pl2m_pick.py`, `scene.py` |
| 44. Moving Around the Booth with Nav2: Lidar · Wheel Odometry · Arrival Error | [44_pl2m_nav/README.md](44_pl2m_nav/README.md) | `booth.py`, `go_to.py`, `make_map.py`, `nav2.launch.py`, `nav2_params.yaml`, `pl2m_nav.py`, `rviz/nav2.rviz` |
| 45. Docking with ArUco Markers: Switching Between Nav2 Mode and Docking Mode | [45_pl2m_dock/README.md](45_pl2m_dock/README.md) | `aruco_node.py`, `dock.launch.py`, `dock.py`, `markers.py`, `pl2m_dock.py` |
| 46. Picking Up and Carrying a Cup: Linking Nav2 · Docking · the Arm with Modes | [46_pl2m_mission/README.md](46_pl2m_mission/README.md) | `layout.py`, `mission.py`, `pl2m_mission.py` |
| 47. Finding Cups with the Head Camera: Getting the Cup Position with YOLO and Depth Images | [47_pl2m_vision/README.md](47_pl2m_vision/README.md) | `check_cups.py`, `cup_detector.py`, `locate.py`, `make_dataset.py`, `pl2m_vision.py` |
| 48. Picking the Found Cup: Picking and Carrying from the Position Seen by the Camera, Without a Coordinate Table | [48_pl2m_find_pick/README.md](48_pl2m_find_pick/README.md) | `find_pick.py`, `reach_map.py` |
| 49. Running a Model Fast with TensorRT: Does the Speedup Carry Over to the Robot? | [49_tensorrt/README.md](49_tensorrt/README.md) | `export_compare.py` |
| 50. A USD Scene in Several Files: References · Payloads · Variants · Layers | [50_usd_layers/README.md](50_usd_layers/README.md) | `make_layers.py`, `show_layers.py` |
| 51. Building an Extension: A Window That Rearranges the Cups with Buttons | [51_extension/README.md](51_extension/README.md) | `open_with_extension.py`, `exts/pinklab.cup_tools/config/extension.toml`, `exts/pinklab.cup_tools/pinklab/cup_tools/extension.py` |
| 52. Training an Arm to Reach a Goal: OpenArm Reach and the Left Arm of PL-2M | [52_openarm_reach/README.md](52_openarm_reach/README.md) | `pl2m_reach_env.py`, `play.py`, `reach_samples.py`, `train.py` |
| 53. A Digital Twin of the Booth: Do Newly Placed Boxes Block the Robot's Path | [53_booth_twin/README.md](53_booth_twin/README.md) | `review.py`, `twin.py`, `paths/pl2m_paths.json` |
| 54. Attaching AI Models to the Robot's Eyes: Find by Name, Ask in Words, Measure Distance from a Single Photo | [54_pl2m_models/README.md](54_pl2m_models/README.md) | `find_go.py`, `models.py`, `try_models.py` |
| 55. Making Driving Data with MobilityGen: Register Pinky Pro, Record, and Replay to Render Images | [55_pinky_mobilitygen/README.md](55_pinky_mobilitygen/README.md) | `open_ui.py`, `pinky_robot.py`, `prepare.py`, `read_data.py`, `record.py`, `replay.py` |
