# 26. Imitating HIL: Watching and Limiting the Robot Computer's Resources — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [25. Isaac ROS Person Segmentation with an Isaac Sim Camera](../25_isaac_ros_sim/README.md).

| File | Contents |
|---|---|
| [computer_monitor.py](computer_monitor.py) | A ROS 2 node that prints the GPU (utilization · memory · temperature) and the CPU usage · allowance of the container every second and sends them to `/diagnostics`. Run it inside the container |

## 2. Setup: Recreating the State of Lesson 25

### Terminal 1 (Container): Packages

```bash
isaac-ros activate
sudo apt-get update
sudo apt-get install -y ros-jazzy-isaac-ros-unet ros-jazzy-isaac-ros-peoplesemseg-models-install \
                        ros-jazzy-isaac-ros-examples ros-jazzy-rqt-image-view ros-jazzy-rqt-runtime-monitor
```

- One package, `ros-jazzy-rqt-runtime-monitor`, is added to the packages of Lesson 25.

### Terminal 2 (Outside the Container): Isaac Sim and the Example Scene

```bash
source /opt/ros/jazzy/setup.bash
cd ~/isaacsim
./isaac-sim.sh
```

- `Window > Examples > Robotics Examples` → `ROS2` → `ISAAC ROS` → `Sample Scene` → `Load Sample Scene` → `Play` (sections 2 ~ 3 of Lesson 25).

### Terminal 1: Image Segmentation

```bash
ros2 launch isaac_ros_unet isaac_ros_unet_tensor_rt_isaac_sim.launch.py \
    engine_file_path:=${ISAAC_ROS_WS}/isaac_ros_assets/models/peoplesemsegnet/deployable_quantized_vanilla_unet_onnx_v2.0/1/model.plan \
    input_binding_names:=['input_1:0']
```

### Copy the Nodes of This Lesson to the Workspace Folder (Outside the Container)

```bash
cp ~/nvidia-dli-lecture/25_isaac_ros_sim/person_watch.py ~/nvidia-dli-lecture/26_hil/computer_monitor.py ~/isaac_ros-dev/
```

## 3. Watching the Resource Usage

### Run computer_monitor.py (Terminal 3, Inside the Container)

```bash
isaac-ros activate
python3 computer_monitor.py
```

```text
[INFO] [1796047968.083192002] [computer_monitor]: GPU  98 %   6011 / 16311 MB  66 C  |  CPU  0.50 / 16 cores  [busy]
[INFO] [1796047969.082729710] [computer_monitor]: GPU  97 %   6011 / 16311 MB  67 C  |  CPU  0.50 / 16 cores  [busy]
[INFO] [1796047970.083526342] [computer_monitor]: GPU  99 %   6011 / 16311 MB  66 C  |  CPU  0.50 / 16 cores  [busy]
```

- The long number in the second pair of brackets is the time. The line is long, so in the terminal the final `16 cores  [busy]` wraps to the next line.

- **GPU 98 %**: Isaac Sim and the image segmentation share one GPU. Together they use 6.0 GB of memory.
- **CPU 0.50 / 16 cores**: the whole container uses about half a core of CPU, because the image segmentation runs on the GPU.
- The node marks `[busy]` when the GPU utilization is over 90 % or the CPU is over 90 % of the allowance.

### Where the Values Are Read

| Value | Where it is read |
|---|---|
| GPU utilization · memory · temperature | `nvidia-smi --query-gpu=...` |
| CPU time used by the container | `usage_usec` in `/sys/fs/cgroup/cpu.stat` |
| Number of cores allowed | `/sys/fs/cgroup/cpu.max` |

- Nothing extra is installed. It uses only what is in the container.

### It Also Goes Out on the Standard Diagnostics Topic

```bash
ros2 topic echo --once /diagnostics
```

```text
status:
- level: "\x01"
  name: computer_monitor
  message: busy
  hardware_id: NVIDIA GeForce RTX 5060 Ti
  values:
  - key: gpu_util_percent
    value: '99.0'
  - key: gpu_memory_used_mb
    value: '6011.0'
  - key: gpu_memory_total_mb
    value: '16311.0'
  - key: gpu_temperature_c
    value: '68.0'
  - key: cpu_cores_used
    value: '1.57'
  - key: cpu_cores_allowed
    value: '16.0'
```

- `diagnostic_msgs/DiagnosticArray` is the standard ROS 2 message for reporting device status. `\x01` in `level` is a warning (WARN).
- The CPU came out high here, at 1.57, because just before this a new terminal was attaching to the container and `ros2 topic echo` was starting.
- If it says the topic does not exist yet, run it once more.

### Viewing with rqt_runtime_monitor (Terminal 4, Inside the Container)

```bash
isaac-ros activate
ros2 run rqt_runtime_monitor rqt_runtime_monitor --force-discover
```

- There is one warning.
- `--force-discover` makes rqt look for newly installed plugins again. On the lesson PC, running without it ended with the error `found no plugin matching`.

### Click the Triangle Left of Warnings to Expand It, Then Click the Item

- The values sent by `computer_monitor.py` appear as a table on the right. They change every second.
- The list is also redrawn every second, so if the clicked row is not selected, click once more.

## 4. Measuring the Processing Speed

### person_watch.py (Terminal 5, Inside the Container)

```bash
isaac-ros activate
python3 person_watch.py
```

```text
[INFO] [1796048087.911110583] [person_watch]: Person   1.7 %  (columns 546 ~ 607, image 960 x 544)  22 images in 1 s
[INFO] [1796048088.911053363] [person_watch]: Person   1.7 %  (columns 546 ~ 607, image 960 x 544)  22 images in 1 s
```

- This is the node of Lesson 25. The final "N images in 1 s" is the processing speed. 21 ~ 22 images with no limit.

## 5. Limiting the CPU

### Limit the Container to 2 CPU Cores (Terminal Outside the Container)

```bash
docker update --cpus 2 isaac_ros_dev_container
```

```text
isaac_ros_dev_container
```

- It applies to the running container right away. The output of `computer_monitor.py` changes to `CPU 0.55 / 2 cores`.

### Trying 1, 0.5 and 0.25 Cores

```bash
docker update --cpus 1 isaac_ros_dev_container
docker update --cpus 0.5 isaac_ros_dev_container
docker update --cpus 0.25 isaac_ros_dev_container
```

### At 0.5 Cores

```text
[INFO] [person_watch]: Person   1.7 %  (columns 547 ~ 608, image 960 x 544)  16 images in 1 s
[INFO] [computer_monitor]: GPU  98 %   6011 / 16311 MB  69 C  |  CPU  0.42 / 0.5 cores  [busy]
```

### At 0.25 Cores

```text
[INFO] [person_watch]: Person   1.7 %  (columns 545 ~ 609, image 960 x 544)  3 images in 1 s
[INFO] [computer_monitor]: GPU  98 %   6027 / 16311 MB  68 C  |  CPU  0.25 / 0.25 cores  [busy]
```

- The two blocks above are written without the time.

### Results (Lesson PC, 12 s per Setting)

| CPU allowed | Images processed per second | CPU used by the container |
|---|---|---|
| 16 cores (no limit) | 22 | 0.47 ~ 0.53 cores |
| 2 cores | 21 ~ 22 | 0.54 ~ 0.56 cores |
| 1 core | 21 ~ 22 | 0.54 ~ 0.57 cores |
| 0.5 cores | 12 ~ 20 | 0.40 ~ 0.48 cores |
| 0.25 cores | 1 ~ 5 | 0.25 cores (all used) |
| Back to 16 cores | 21 ~ 22 | 0.53 ~ 0.59 cores |

- **Down to 1 core nothing changes.** The whole image segmentation uses only about half a core.
- **From 0.5 cores it slows down.** It was given less than it needs (about 0.55 cores).
- In this way you can find out "how much CPU does this program need" before putting it on real hardware.
- The two measuring nodes also run in the same container and get the same limit. Their effect is included in the numbers of the table.

### Restoring

```bash
docker update --cpus 16 isaac_ros_dev_container
```

- Use the number of cores of your PC (check with `nproc`). The lesson PC has 16.
