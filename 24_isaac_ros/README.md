# 24. Getting Ready for Isaac ROS: Running Person Segmentation in a Container — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [23. SIL · HIL and the Script Editor](../23_script_editor/README.md).

| File | Contents |
|---|---|
| [download_assets.sh](download_assets.sh) | Downloads the isaac_ros_unet example assets (the recording `quickstart.bag`). Run it inside the container |

- You need: at least 80 GB of free disk space (Isaac ROS image: 24.2 GB to download, 63.7 GB on disk), `sudo` rights, and an NVIDIA GPU.

- The install commands of sections 2 and 3 were run on the lesson PC on October 25, 2026. From section 4 on, everything was run again in a new workspace folder while making this lesson (Docker 29.9.3, NVIDIA Container Toolkit 1.20.1, Isaac ROS CLI 1.0.2, Isaac ROS 4.0).

## 2. Installing Docker and the NVIDIA Container Toolkit


### Installing Docker

```bash
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo "$VERSION_CODENAME") stable" \
    | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo usermod -aG docker $USER
```

- The last line puts your account into the `docker` group so that `docker` works without `sudo`. It takes effect after a reboot.

### Installing the NVIDIA Container Toolkit

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --batch --yes --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
    | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

- This is the tool that lets a container use the GPU.

### Check after the Reboot

```bash
sudo reboot
```

```bash
docker run --rm --gpus all ubuntu nvidia-smi
```

- It passes if a table with the GPU name appears.
- On the lesson PC the `docker` group did not take effect with only a logout and login, so the PC was rebooted.

## 3. Installing the Isaac ROS CLI

### Workspace Folder and Environment Variable

```bash
mkdir -p ~/isaac_ros-dev/src
echo '[ -f /.dockerenv ] || export ISAAC_ROS_WS="${HOME}/isaac_ros-dev/"' >> ~/.bashrc
source ~/.bashrc
```

- `ISAAC_ROS_WS` is the name by which Isaac ROS finds the workspace folder.
- `[ -f /.dockerenv ] ||` means "skip this line inside a container". The container reads your `~/.bashrc` as it is, so without this the variable would point to a path that does not exist inside the container.

### Installing the CLI

```bash
k="/usr/share/keyrings/nvidia-isaac-ros.gpg"
curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key | sudo gpg --batch --yes --dearmor -o $k
f="/etc/apt/sources.list.d/nvidia-isaac-ros.list"
s="deb [signed-by=$k] https://isaac.download.nvidia.com/isaac-ros/release-4.0 noble main"
sudo touch $f && (grep -qxF "$s" $f || echo "$s" | sudo tee -a $f)
sudo apt-get update
pip install termcolor --break-system-packages
sudo apt-get install -y isaac-ros-cli
sudo isaac-ros init docker
```

## 4. Entering the Container

### isaac-ros activate

```bash
isaac-ros activate
```

```text
Using image: nvcr.io/nvidia/isaac/ros:noble-ros2_jazzy_...-amd64
Running isaac_ros_dev_container
Creating non-root container 'admin' for host user uid=1000:gid=984
cp: cannot create regular file '/home/admin/.bashrc': Read-only file system
udev: unrecognized service
admin@mypc:/workspaces/isaac_ros-dev$
```

- The first run downloads the image (24.2 GB). This takes long, depending on your internet speed.
- When the prompt changes to `admin@...:/workspaces/isaac_ros-dev$`, you are **inside the container**.
- The `cp: cannot create ...` and `udev: unrecognized service` lines also appear on the lesson PC. Ignore them.
- Closing this terminal removes the container. Keep it open.

### Opening More Terminals

- Running `isaac-ros activate` again in a new terminal attaches to the same running container.

## 5. Downloading the Example Assets (Once Outside the Container, Once Inside)

### Copy the Download Script to the Workspace Folder (New Terminal, Outside the Container)

```bash
cp ~/nvidia-dli-lecture/24_isaac_ros/download_assets.sh ~/isaac_ros-dev/
```

### Run It inside the Container

```bash
bash download_assets.sh
```

```text
Asset version: 4.0.0
Downloaded:
quickstart.bag
quickstart_interface_specs.json
zed2_quickstart_interface_specs.json
zedx_quickstart_interface_specs.json
```

- `quickstart.bag` is a recording (rosbag) of people walking on a street. It is 3.5 MB, so it downloads in a few seconds.
- The downloaded assets are in `~/isaac_ros-dev/isaac_ros_assets`, so they remain after the container is closed.

## 6. Installing the Packages (Inside the Container, Every Time You Enter)

```bash
sudo apt-get update
sudo apt-get install -y ros-jazzy-isaac-ros-unet ros-jazzy-isaac-ros-peoplesemseg-models-install \
                        ros-jazzy-isaac-ros-examples ros-jazzy-rqt-image-view
```

```text
Setting up ros-jazzy-isaac-ros-dnn-image-encoder (4.0.0-0noble...) ...
Setting up ros-jazzy-isaac-ros-unet (4.0.0-0noble...) ...
Setting up ros-jazzy-isaac-ros-peoplesemseg-models-install (4.0.0-0noble...) ...
```

- Inside the container `sudo` works without a password. 46 s on the lesson PC.
- When the container is closed, the installed packages are gone too. Do this step again when you enter again.

## 7. Downloading the Model and Building the TensorRT Engine (Inside the Container, Only the First Time)

```bash
ros2 run isaac_ros_peoplesemseg_models_install install_peoplesemsegnet_vanilla.sh --eula
```

```text
Do you accept? [y/n]
...
&&&& PASSED TensorRT.trtexec [TensorRT v101302] ... --saveEngine=.../deployable_quantized_vanilla_unet_onnx_v2.0/1/model.plan --fp16 --skipInference
```

- Type `y` at `Do you accept? [y/n]` (accepting the model's terms of use).
- After the model (ONNX) is downloaded, this builds `model.plan` (61 MB), an executable form fitted to the GPU of this PC. `&&&& PASSED` means success.
- Lesson PC (RTX 5060 Ti 16 GB): 60 s.
- `model.plan` also remains in `~/isaac_ros-dev`, so this is needed only once.

## 8. Person Segmentation on the Recording

- Three terminals are used. All of them are inside the container.

### Terminal 1: Run the Image Segmentation Nodes

```bash
ros2 launch isaac_ros_examples isaac_ros_examples.launch.py launch_fragments:=unet \
    interface_specs_file:=${ISAAC_ROS_WS}/isaac_ros_assets/isaac_ros_unet/quickstart_interface_specs.json \
    engine_file_path:=${ISAAC_ROS_WS}/isaac_ros_assets/models/peoplesemsegnet/\
deployable_quantized_vanilla_unet_onnx_v2.0/1/model.plan \
    input_binding_names:=['input_1:0']
```

```text
[component_container_mt-1] [INFO] [unet_encoder.resize_node]: [NitrosNode] Node was started
[component_container_mt-1] [INFO] [unet_encoder.image_format_converter_node]: [NitrosNode] Node was started
[component_container_mt-1] [INFO] [unet_decoder]: [NitrosNode] Node was started
[component_container_mt-1] [INFO] [unet_inference]: [NitrosNode] Node was started
```

- When `Node was started` has appeared six times, it is ready. No images are coming in yet, so it does nothing.
- `interface_specs_file` is a file that states the size of the incoming images (1200 × 632), and `engine_file_path` is the `model.plan` built in section 7.

### Terminal 2: Play the Recording

```bash
isaac-ros activate
ros2 bag play -l ${ISAAC_ROS_WS}/isaac_ros_assets/isaac_ros_unet/quickstart.bag
```

```text
[INFO] [rosbag2_player]: Set rate to 1
[INFO] [rosbag2_player]: Press SPACE for Pause/Resume
```

- `-l` means play again from the beginning when it ends. This recording has only 3 images, so the same scene repeats.

### Terminal 3: View the Result

```bash
isaac-ros activate
ros2 run rqt_image_view rqt_image_view /unet/colored_segmentation_mask
```

- Switch topics in the box at the top left of the window. If the list shows only one topic, first press the refresh button (two arrows) to the right of the box. The three pictures below are one image of each topic saved on the lesson PC.

- Input: `/image_rect`
- Segmentation result: `/unet/colored_segmentation_mask`
- Overlay: `/segmentation_image_overlay`

### Processing Speed (Any Container Terminal)

```bash
ros2 topic hz /unet/colored_segmentation_mask
```

```text
average rate: 4.050
	min: 0.078s max: 0.755s std dev: 0.18552s window: 28
```

- On the lesson PC about 4 images per second came out (4 ~ 7 depending on the measurement). This value is tied to the playback speed of the recording (3 images repeated, with a short pause at every repeat), so it is not the fastest speed the model can reach.

### Checking the Flow through the Topics

```bash
ros2 topic list | grep -E "image_rect|unet|overlay" | grep -v nitros
```

```text
/image_rect
/segmentation_image_overlay
/unet/colored_segmentation_mask
/unet/raw_segmentation_mask
/unet_encoder/converted/image
/unet_encoder/crop/camera_info
/unet_encoder/crop/image
/unet_encoder/image_tensor
/unet_encoder/normalized_tensor
/unet_encoder/resize/camera_info
/unet_encoder/resize/image
```

- The first `ros2 topic list` in the container sometimes shows fewer topics. Run it once more and all of them appear.
- It is exactly the order of the picture in section 1: `/image_rect` → encoder (`/unet_encoder/...`) → inference → decoder (`/unet/...`).

### Finishing

- `Ctrl` + `C` in the order terminal 3, 2, 1. The container of terminal 1 is used in the next lesson.
