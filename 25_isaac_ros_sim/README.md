# 25. Isaac ROS Person Segmentation with an Isaac Sim Camera: SIL — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [24. Getting Ready for Isaac ROS](../24_isaac_ros/README.md).

| File | Contents |
|---|---|
| [person_watch.py](person_watch.py) | A ROS 2 node that reads the segmentation result (`/unet/raw_segmentation_mask`) and prints the share of person pixels · their horizontal range · the number processed per second. Run it inside the container |

## 1. Setup

### Container (Terminal 1)

```bash
isaac-ros activate
```

- If you closed the container after Lesson 24, install the packages again (section 6 of Lesson 24). `model.plan` is still there.

```bash
sudo apt-get update
sudo apt-get install -y ros-jazzy-isaac-ros-unet ros-jazzy-isaac-ros-peoplesemseg-models-install \
                        ros-jazzy-isaac-ros-examples ros-jazzy-rqt-image-view
```

### Isaac Sim (Terminal 2, Outside the Container)

```bash
source /opt/ros/jazzy/setup.bash
cd ~/isaacsim
./isaac-sim.sh
```

- The same way as in Lesson 7. Isaac Sim publishes topics only if ROS 2 is `source`d before it is started.

## 2. Opening the Example Scene

### Window > Examples > Robotics Examples

### In the Window Below, Click the + Left of ROS2 to Expand It

### ISAAC ROS

### Sample Scene

### Load Sample Scene

- The first time, it takes long because the warehouse assets are downloaded from the internet. Wait until the progress in the status bar at the bottom stops.

### Warehouse, Forklift, Two Workers, Robot

- The Stage has `Worker` and `Worker_2` (people) and `Nova_Carter_ROS` (robot).
- This robot already contains the graphs that publish the cameras · lidar · IMU over ROS 2. They are the same kind as the ones made by hand for Pinky Pro in Lesson 15.

## 3. Play and Checking the Topics

### Before Play (Terminal 1, Inside the Container)

```bash
ros2 topic list
```

```text
/parameter_events
/rosout
```

### Play

### After Play

```bash
ros2 topic list
```

```text
/back_stereo_imu/imu
/chassis/imu
/chassis/odom
/clock
/cmd_vel
/front_3d_lidar/lidar_points
/front_stereo_camera/left/camera_info
/front_stereo_camera/left/image_rect_color
/front_stereo_camera/right/camera_info
/front_stereo_camera/right/image_rect_color
/front_stereo_imu/imu
/left_stereo_imu/imu
/parameter_events
/right_stereo_imu/imu
/rosout
/tf
```

- The topics of Isaac Sim are visible inside the container, because the container uses the network of your PC as it is.
- The topic to feed into the image segmentation is `/front_stereo_camera/left/image_rect_color`. It is the left image of the front camera, and its size is 1920 × 1200.

## 4. Running the Image Segmentation (Terminal 1)

```bash
ros2 launch isaac_ros_unet isaac_ros_unet_tensor_rt_isaac_sim.launch.py \
    engine_file_path:=${ISAAC_ROS_WS}/isaac_ros_assets/models/peoplesemsegnet/deployable_quantized_vanilla_unet_onnx_v2.0/1/model.plan \
    input_binding_names:=['input_1:0']
```

- The same `model.plan` as in Lesson 24. This launch file is set up to receive the camera topic above.

### Running Nodes (In a New Terminal, after isaac-ros activate)

```bash
ros2 node list
```

```text
/dnn_image_encoder/crop_node
/dnn_image_encoder/image_format_converter_node
/dnn_image_encoder/image_to_tensor
/dnn_image_encoder/interleaved_to_planar_node
/dnn_image_encoder/normalize_node
/dnn_image_encoder/resize_node
/launch_ros_2714
/unet_container
/unet_decoder_node
/unet_inference
```

- Encoder, inference, decoder, exactly as in the picture of Lesson 24.

## 5. Viewing the Result (Terminal 3, Inside the Container)

```bash
isaac-ros activate
ros2 run rqt_image_view rqt_image_view /front_stereo_camera/left/image_rect_color
```

### Robot Camera Image

- The two workers stand overlapping each other.

### Set the Top Left Box to /unet/colored_segmentation_mask

- If the topic is not in the list, first press the refresh button (two arrows) to the right of the box.
- Red is people. The two people overlap and come out as one blob. The forklift and the boxes are not painted.

## 6. Running a Node That Reads the Result

### Copy the Node to the Workspace Folder (Outside the Container)

```bash
cp ~/nvidia-dli-lecture/25_isaac_ros_sim/person_watch.py ~/isaac_ros-dev/
```

### Run (Inside the Container)

```bash
python3 person_watch.py
```

```text
[INFO] [1796047482.955331307] [person_watch]: Person   1.6 %  (columns 548 ~ 608, image 960 x 544)  22 images in 1 s
[INFO] [1796047483.955149484] [person_watch]: Person   1.7 %  (columns 548 ~ 608, image 960 x 544)  22 images in 1 s
[INFO] [1796047484.954947670] [person_watch]: Person   1.7 %  (columns 545 ~ 608, image 960 x 544)  23 images in 1 s
```

- The long number in the second pair of brackets is the time. The line is long, so in the terminal the final `22 images in 1 s` wraps to the next line.

- It reads `/unet/raw_segmentation_mask`. This is an image holding a class number for every pixel (0 = other, 1 = person).
- People take up 1.6 ~ 1.7 % of the image and lie between columns 545 ~ 608. This is where the red blob is in the picture above.
- **22 ~ 23 images per second** are processed (lesson PC, RTX 5060 Ti. The GPU is shared with Isaac Sim).
- A robot would decide with these numbers. Example: stop if people take up more than a certain share in the middle of the image.

### The Core of person_watch.py

```python
PERSON = 1          # class number of a person in PeopleSemSegNet

mask = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
person = mask == PERSON
ratio = 100.0 * person.mean()
columns = np.flatnonzero(person.any(axis=0))
```

- In the same way as `lane_follow.py` of Lesson 21, the image message is turned into a numpy array and counted.

## 7. Moving a Person

### Click Worker in the Stage, Press W in the Viewport (Move Tool)

### Drag the Green (Y) Arrow Sideways by about 1.1 m

- Move it during Play.
- In the video the arrow was dragged to the right and Y went from 0.82 to 1.96 (second field of the bottom row of Transform in Property).

### Camera Image: The Two People Are Apart

### Segmentation Result: Two Blobs

### The Output of person_watch Changes Too

```text
[INFO] [1796047585.955332519] [person_watch]: Person   1.9 %  (columns 560 ~ 680, image 960 x 544)  20 images in 1 s
```

| | Before the move | After the move |
|---|---|---|
| Share of people | 1.6 ~ 1.7 % | 1.9 % |
| Horizontal range | columns 545 ~ 608 | columns 558 ~ 681 |

- The horizontal range widened to the right. The moved person is near 680.
- The person who was hidden by the overlap is now fully visible, so the share grew too.

### When You Press Stop

- The camera topics stop coming, so the segmentation stops too. On the lesson PC, after Stop the end of the `person_watch.py` output changed to `0 images in 1 s` (the numbers before it are the last result received). It continues when you press Play again.
