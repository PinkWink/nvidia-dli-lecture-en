# 47. Finding Cups with the Head Camera: Getting the Cup Position with YOLO and Depth Images — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [46. Picking Up and Carrying a Cup](../46_pl2m_mission/README.md).

| File |
|---|
| [check_cups.py](check_cups.py) |
| [cup_detector.py](cup_detector.py) |
| [locate.py](locate.py) |
| [make_dataset.py](make_dataset.py) |
| [pl2m_vision.py](pl2m_vision.py) |

## 1. The Robot Sees Where the Cups Are by Itself

### The result of this lesson

- Three cups are placed anywhere on the drink station. While the robot approaches, it finds the cups in the head camera image and outputs where they are relative to the robot, as numbers.
- In the right-hand picture, the text above a box is the cup name and score, and the text below is the position relative to the robot (forward, left).

### What Lesson 46 left open

```python
CUPS = {                                      # cups on the drink station: center (x, y, z)
    "cup_pink":   (7.50, -1.72, 0.795),
    "cup_blue":   (7.65, -1.72, 0.795),
    "cup_yellow": (7.80, -1.72, 0.795),
}
```

- The mission of Lesson 46 read the cup positions from this table. If someone moves a cup just 5 cm sideways, the robot comes back empty-handed.
- This lesson prepares to replace the table with the camera. It goes as far as finding the cups and outputting their positions. Picking at those positions is done in the next lesson.

### In the NVIDIA course

| Step | NVIDIA course (Isaac for Manipulation) | This lesson |
|---|---|---|
| Finding the object | RT-DETR (SyntheticaDETR) | YOLO11n |
| Object position | FoundationPose: position and orientation | Box + depth image: position only |
| Grasp pose | A file made with the Grasp Editor | The values of Lesson 43 (gripping from the side) |
| Arm path | cuMotion | MoveIt (Lesson 42) |

- Both find objects with a model trained on synthetic data. The NVIDIA side uses large models that need the GPU at every step, so the setup document of that course requires 25 GB or more of GPU memory for the simulator side alone.
- A cup is an upright cylinder, so its orientation does not need to be known. Only the position is needed, so a box and a depth image are enough.
- This is the method the original PL-2M repository uses (`warehouse_lecture/vision/yolo_detector.py`).

### What we build

| File | Where it runs | What it does |
|---|---|---|
| `pl2m_vision.py` | Isaac Sim | The Lesson 46 scene + head camera (color · depth) |
| `make_dataset.py` | Isaac Sim | 400 training images |
| `locate.py` | ROS 2 | Box + depth → position relative to the robot (calculation only) |
| `cup_detector.py` | ROS 2 | Finds cups in the image and publishes their positions |
| `check_cups.py` | ROS 2 | Compares the positions with the ground truth |

- The order is: mount the camera → make the data → train → find → get the position → score.

## 2. The Head Camera

### Terminal 1: Isaac Sim

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked
```

```text
Ready: start position drinks (docked position) (7.650, -2.235, 90.0°), head camera 640 × 480. Press Ctrl+C to quit
Cups: cup_pink (7.500, -1.720),  cup_blue (7.650, -1.720),  cup_yellow (7.800, -1.720)
```

- This is the Lesson 46 scene with a head camera added. `--docked` starts at the position where docking at the drink station is finished.
- Add `--gui` to see it in a window.

### Where the cameras are mounted

| | Front camera (Lesson 45) | Head camera |
|---|---|---|
| Mounted on | Front face of the base, 0.21 m above the ground | Top of the torso, 1.10 m above the ground |
| Looks | Straight ahead | Tilted 14.3° down |
| Sees | The marker on the front of the table | The top of the table |
| Publishes | Color | Color + depth |

- Both have their position in the URDF (`base_camera_link`, `head_camera_link`). The values are those of the original `cameras.yaml`, unchanged.
- The front camera is too low to see the top of the table. The cups are seen with the head camera.

### Code: publishing color and depth together

```python
helpers = {"ColorHelper": ("isaacsim.ros2.bridge.ROS2CameraHelper", "head_camera/image_raw"),
           "DepthHelper": ("isaacsim.ros2.bridge.ROS2CameraHelper", "head_camera/depth"),
           "InfoHelper": ("isaacsim.ros2.bridge.ROS2CameraInfoHelper", "head_camera/camera_info")}
...
("ColorHelper.inputs:type", "rgb"), ("DepthHelper.inputs:type", "depth")
```

- One more `ROS2CameraHelper` was added to the camera graph of Lesson 45, with `type` set to `depth`.
- The three topics come from the same frame, so their stamps (`header.stamp`) are the same.

### Terminal 2: checking the topics

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list | grep -E 'head|cups'
ros2 topic echo --once /head_camera/depth --no-arr | grep -E 'height|width|encoding'
```

```text
/cups/truth
/head_camera/camera_info
/head_camera/depth
/head_camera/image_raw
height: 480
width: 640
encoding: 32FC1
```

- The depth image has one 32-bit float per pixel (`32FC1`). The value is the distance measured forward from the camera [m].
- `/cups/truth` is the ground truth of the cups. It is used only for scoring.

### Color image and depth image

- Left is color, right is depth. Depth is drawn more yellow the closer it is.
- The distance read from the middle part of the white box is 0.49 m. It is the distance to the visible surface of the cup.
- The pink cup stands on a pink top. In this scene it is hard to pick out the cups by color alone.

## 3. Making the Training Data

### Terminal: 400 images

```bash
~/isaacsim/python.sh 47_pl2m_vision/make_dataset.py
```

```text
Making 400 images in the booth → /home/myname/nvidia-dli-lecture/work/cup_yolo
Saved: 400 images (train 360, val 40), 53 s
Boxes: cup_pink 279,  cup_blue 278,  cup_yellow 288,  images with no cup 12
```

- Close the Isaac Sim of terminal 1 before running this. It takes 400 images in the booth while changing the positions of the cups and the camera.
- The output is in the format YOLO reads directly. No conversion like `to_yolo.py` of Lesson 28 is needed.

### The data

- The cups are placed on the drink station and on the two consultation tables. The tables are included so that the next lesson can also see cups placed on a consultation table.
- The camera has the same lens as the head camera. It is placed at a height of 1.0 ~ 1.2 m, 0.3 ~ 1.25 m back from the table edge.
- The light brightness changes for every image, by a factor of 0.5 ~ 1.6.

### A different method from Lesson 27

| | Lesson 27 | This lesson |
|---|---|---|
| Random rules | The Replicator graph (`rep.trigger.on_frame`) | Directly in a Python loop |
| Taking one image | `rep.orchestrator.run_until_complete` | `rep.orchestrator.step` |
| Saving the labels | `KittiWriter` | Read from the Annotator and written directly |

- The graph method is short, but a condition such as "on the top, without overlapping each other" is hard to write.
- The loop method writes the condition as plain Python. Change the scene and call `step`, and one image is taken.

### Code: taking one image and writing the labels

```python
rep.orchestrator.step(rt_subframes=4)
found = boxes_out.get_data()
names = {int(key): value["class"] for key, value in found["info"]["idToLabels"].items()}
for box in found["data"]:
    name = names.get(int(box["semanticId"]))
    width, height = float(box["x_max"] - box["x_min"]), float(box["y_max"] - box["y_min"])
    lines.append(f"{CLASSES.index(name)} {(box['x_min'] + box['x_max']) / 2 / SIZE[0]:.6f} ...")
```

- `boxes_out` is the `bounding_box_2d_tight` Annotator. It gives a box around only the visible part.
- The name attached to each cup (`add_labels`) comes back in `idToLabels`. The number of that name and the box are written as one line in YOLO format.

## 4. Training

### Terminal: YOLO11n, 40 epochs

```bash
~/yolo_venv/bin/yolo detect train data=work/cup_yolo/data.yaml model=yolo11n.pt epochs=40 imgsz=640 \
    project=$PWD/work/cup_train name=cups
```

```text
40 epochs completed in 0.015 hours.
                 Class     Images  Instances      Box(P          R      mAP50  mAP50-95)
                   all         40         85      0.974      0.988      0.986      0.911
              cup_pink         29         29      0.966          1      0.998      0.923
              cup_blue         27         27      0.962      0.963       0.96      0.879
            cup_yellow         29         29      0.996          1          1       0.93
```

- The virtual environment made in Lesson 28 is used as it is. It took 54 seconds on the lesson PC (RTX 5060 Ti).
- mAP50 is 0.986 on the 40 validation images. The numbers change a little each time the model is trained. The model is saved in `work/cup_train/cups/weights/best.pt`.
- This score was measured on images made the same way. Whether it works on the robot's camera is checked in section 5.

## 5. Finding the Cups

### Terminals 1 · 2: the simulator and the camera position

```bash
# Terminal 1
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked
# Terminal 2
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
ros2 launch 45_pl2m_dock/dock.launch.py
```

- Terminal 2 is the launch file of Lesson 45. `robot_state_publisher` reads the URDF and publishes where the camera is mounted on `/tf`.

### Terminal 3: the cup detector node

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
~/yolo_venv/bin/pip install pyyaml lark
~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py --print
```

```text
[    56.3s] 10 images, 18 ms per image:  cup_blue 0.93 forward 0.512 · left +0.001 · height 0.797 m,  cup_pink 0.93 forward 0.512 · left +0.151 · height 0.796 m,  cup_yellow 0.93 forward 0.512 · left -0.150 · height 0.796 m
```

- Run it with the Python of the virtual environment that has YOLO. If ROS 2 is sourced with `source` in that terminal, it can be used together.
- The `pip install` line is needed only once. The Python part of ROS 2 (`rclpy`) uses `yaml` and `lark`, and the virtual environment of Lesson 28 does not have them. Without them the node stops with `ModuleNotFoundError: No module named 'yaml'`.
- The three cups were found with scores of 0.93 ~ 0.94. It takes 18 ms per image.
- The positions are relative to the robot. It says the blue cup is 0.51 m straight ahead, the pink cup 15 cm to the left, and the yellow cup 15 cm to the right.

### The cups found

- This is the image saved with `cup_detector.py --save cups.png`. Add `--window` to keep watching in a window.
- The same image is also published on the `/vision/cups_image` topic. It can be viewed with `rqt_image_view`.

### Code: pairing color and depth

```python
def pair(self, stamp, **part):
    self.waiting.setdefault(stamp, {}).update(part)
    for old in sorted(self.waiting)[:-5]:
        del self.waiting[old]
    if len(self.waiting[stamp]) == 2:
        both = self.waiting.pop(stamp)
        self.detect(both["color"], both["depth"])
```

- Color and depth arrive separately on different topics. They are processed once the two with the same stamp are both here.
- Which one arrives first is not fixed. The first version assumed that depth arrives first, and only 3 images were processed in 35 seconds.

### Code: publishing what was found

```python
result = self.model.predict(picture, conf=self.confidence, device=self.device, verbose=False)[0]
for box, number, score in zip(result.boxes.xyxy.cpu().numpy(), result.boxes.cls.int().tolist(), result.boxes.conf.tolist()):
    item = Detection3D(label=self.model.names[number], score=float(score), track_id=-1, camera="head_camera")
    item.bbox_xyxy = [float(v) for v in box]
    center = cup_center(box, depth, self.matrix, self.base_from_camera, self.push)
```

- What YOLO gives is a box (pixels), a name and a score. The position from `cup_center` is attached to these and published on `/vision/detections`.
- The message type is `warehouse_interfaces/Detection3DArray` of the original repository. Other programs of the original repository can receive and use the same topic.

## 6. Getting the Position from the Box and the Depth

### From a pixel to a point

- The first line is the formula that gets a point in the camera frame from one pixel and its depth. fx · fy · cx · cy are the lens values in `camera_info` (for this camera fx = fy = 415.7, cx = 320, cy = 240).
- The third line moves that point to the robot frame. Where the camera is mounted is read from `/tf` only once. The camera is fixed to the torso, so it does not change.

### Depth goes only to the visible surface

- The blue dots are the pixels inside the box, each turned into a point. The front and top of the cup and the table top behind it are visible.
- The line going out through the center pixel of the box stops at the front of the cup (orange dot). The cup center is farther in from there.
- The green dot is the point sent farther along the same line by the cup radius (2.5 cm). It is 3.4 mm away from the ground truth (+).

### Code

```python
x1, y1, x2, y2 = box
w, h = x2 - x1, y2 - y1
patch = depth[int(y1 + h / 4):int(y2 - h / 4) + 1, int(x1 + w / 4):int(x2 - w / 4) + 1]
patch = patch[np.isfinite(patch) & (patch > 0.05)]
point = back_project(np.array((x1 + x2) / 2.0), np.array((y1 + y2) / 2.0), np.array(float(np.median(patch))), matrix)
point = point * (1.0 + push / np.linalg.norm(point))
return to_base(point, base_from_camera)
```

- For the depth, the median of the middle part of the box is used. The edges of the box mix in the background behind the cup.
- `push` is the cup radius. The original repository keeps this value in a table per object (`HALF_DEPTH`).

## 7. How Accurate Is It?

### Terminal 4: comparing with the ground truth

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
python3 47_pl2m_vision/check_cups.py
```

```text
20 images.  error = position from the camera - ground truth [mm] (robot frame: forward · left · height)
cup              found    score  true fwd     left    err fwd    left  height    horiz.
cup_blue            20     0.93     0.515   +0.000       -3.3    +0.5    +2.1       3.4
cup_pink            20     0.93     0.515   +0.150       -2.8    +0.9    +0.5       3.0
cup_yellow          20     0.93     0.515   -0.150       -2.7    -0.5    +0.9       2.8
```

- 20 images were collected at the docked position and averaged. All three are within 3.4 mm of the ground truth.
- The ground truth is read from `/cups/truth` and `/ground_truth`, which the simulator publishes. The cup detector node does not use these two.

### With the cups placed anywhere

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked --shuffle 3
```

```text
Cups: cup_pink (7.514, -1.586),  cup_blue (7.715, -1.739),  cup_yellow (7.397, -1.492)
```

```text
cup_blue            20     0.93     0.496   -0.065       -3.3    +0.3    +1.0       3.3
cup_pink            20     0.92     0.649   +0.136       -1.4    +0.6    -0.1       1.5
cup_yellow          20     0.93     0.743   +0.253       -0.7    +1.3    +0.3       1.5
```

- This is the result after starting terminal 1 again with `--shuffle 3`. The number is the random seed, and the same number puts the cups in the same positions.
- The positions can also be given directly, as in `--cups cup_pink=7.60,-1.60`.

### Twelve cases

| Where the robot stands | Cup positions | Distance to the cups | Error (horizontal distance) |
|---|---|---|---|
| Docked position | Original positions + six random cases | 0.50 ~ 0.81 m | 0.6 ~ 3.3 mm |
| Nav2 goal | Original positions + three random cases | 1.08 ~ 1.38 m | 0.4 ~ 3.0 mm |
| 10 cm sideways · 8° turned from the goal | One random case | 1.09 ~ 1.40 m | 0.7 ~ 2.1 mm |

- All 36 cups were found. The mean is 1.9 mm and the largest is 3.3 mm.
- This table was measured with the model of an earlier training run. The outputs above are from the model trained for the video, and there the largest was 3.4 mm.
- The error did not grow even at the goal, more than 1 m away. This is because the simulator's depth image has no noise.

### Without going in by the radius

- `cup_detector.py --surface` publishes the point on the visible surface as it is. In the same twelve cases it is off by 23.7 mm on average.
- The clearance between the fingers is 1.9 cm on each side of the cup (Lesson 45). 2.4 cm is outside that.
- The direction it is off is always toward the camera. So it can be corrected if the cup size is known.

### When a cup is hidden behind another cup

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked --cups cup_blue=7.65,-1.72 cup_pink=7.65,-1.66
```

| Cup | Score | Horizontal distance | Height |
|---|---|---|---|
| Blue cup (front) | 0.93 | 3.4 mm | +2.1 mm |
| Pink cup (6 cm behind) | 0.54 | 16.1 mm | +34.2 mm |

- Only the upper part of the cup behind is visible. The box covers only that part, so the center of the box comes out 3.4 cm higher than the center of the cup.
- The score also drops to 0.54, close to the limit of 0.5. In this run it was found in only 12 of the 20 images. A cup with a low score may be hidden, so the cup in front should be removed first, or the cup should be viewed from another side.

## 8. Things to Try

### Change it yourself

- Change the number of `--shuffle` and watch the error with `check_cups.py`.
- Raise it with `cup_detector.py --confidence 0.8` and see which cup drops out at the Nav2 goal (`--start drinks`).
- Train with data made by `make_dataset.py --count 100` and compare the score and the error.
- See the time per image with `cup_detector.py --device cpu`.

## 9. Summary

### What to remember

- The head camera publishes color and depth with the same stamp. The receiver pairs the two with the same stamp.
- YOLO gives a box in the image. The center pixel of the box and the depth give a point in the camera frame, and `/tf` turns it into the robot frame.
- Depth is the distance to the visible surface. The center of the object is farther in by half its size.
- The positions are checked as numbers against the ground truth. With the settings of this lesson the mean was 1.9 mm.

### Limits

- Only the position is found. An object that needs an orientation, such as a cup lying down, cannot be picked with this method.
- A cup hidden behind another cup comes out 3.4 cm wrong in height.
- The simulator's depth image has no noise. With a real depth camera the error is larger than this. How much larger was not measured.
- The model knows only the three cups of this booth. For cups of a different shape or color, the data must be made again and the model trained again.
- It was not tested with real photos.
