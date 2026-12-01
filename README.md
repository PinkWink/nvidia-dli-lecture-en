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
