# 49. Running a Model Fast with TensorRT: Does the Speedup Carry Over to the Robot? — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [48. Picking the Found Cup](../48_pl2m_find_pick/README.md).

| File |
|---|
| [export_compare.py](export_compare.py) |

## 1. The Same Model, Faster

### The Result of This Lesson

- The cup-finding model trained in Lesson 47 was converted to a TensorRT engine. Inference on one image dropped from 2.53 ms to 0.50 ms. The accuracy (mAP50) is the same.
- But in the robot's cup-finding node, one image went from 18 ms to 17 ms. This lesson measures where that difference comes from.

### What TensorRT Does

| | PyTorch model (`.pt`) | TensorRT engine (`.engine`) |
|---|---|---|
| What it holds | The structure of the layers and the weights | A computation order worked out in advance for this GPU |
| Running | Calls the layers one by one | Merges layers and picks the implementation that fits the GPU |
| Numbers | 32-bit floating point | 32-bit (FP32) or 16-bit (FP16) |
| Moving it | To any PC | Only on the GPU and TensorRT version it was built with |

- Training is done in PyTorch, and the model is converted to an engine only for running. On the way it passes through an intermediate format called ONNX.
- An engine is not moved to another PC. The file to move is the ONNX file, and the engine is built on the PC that will use it.

### In the NVIDIA Course

| | NVIDIA course | This lesson |
|---|---|---|
| Model | YOLO that finds pallet jacks | YOLO that finds cups (Lesson 47) |
| Where the engine runs | The TensorRT node of Isaac ROS (container) | `cup_detector.py` from Lesson 47 |
| What is measured | Accuracy and speed per format | That + the time per stage in the robot's node |

- Moving to the Isaac ROS node was not done. Only the engine file is swapped into the Python node that already runs.

### What We Make

| File | What it does |
|---|---|
| `export_compare.py` | Converts the model to ONNX · FP32 · FP16 and compares them on the same test images |

- To measure on the robot, `--timing` was added to `cup_detector.py` from Lesson 47.

## 2. Setup

### Terminal: 200 Test Images

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 47_pl2m_vision/make_dataset.py --count 200 --seed 1 --out work/cup_yolo_test
```

```text
Saved: 200 images (train 180, val 20), 28 s
Boxes: cup_pink 131,  cup_blue 138,  cup_yellow 141,  images with no cup 6
```

- The seed differs from the data of Lesson 47, so these images were not used for training. Accuracy is measured with these 200 images.
- The "train 180, val 20" in the output is only how the folders are split. This lesson uses all 200 images for testing.

### The TensorRT Package

```bash
~/yolo_venv/bin/pip install tensorrt "nvidia-modelopt[onnx]>=0.44" nvidia-curand
~/yolo_venv/bin/python -c "import tensorrt; print(tensorrt.__version__)"
```

```text
11.5.0.63
```

- `pip install tensorrt` installed version 11.5.0.63 here (about 8 minutes the first time; the download is large). With TensorRT 11 the FP16 engine also needs `nvidia-modelopt`. ultralytics tries to install it by itself, but on the lesson PC that failed (`No matching distribution found for torch==2.15.0+cu132`) and the export stopped with `No module named 'modelopt'`. Installing it by hand as above works.
- `nvidia-curand` is for ONNX Runtime. Without it, `onnxruntime-gpu` 1.30 (installed by ultralytics the first time ONNX is used) cannot load `libcurand.so.10` in a freshly created environment, silently falls back to `CPUExecutionProvider`, and the ONNX rows of section 3 come out several times slower. Check for `with CUDAExecutionProvider` in the output. The video was recorded in an environment where the library was already present, so the command on screen does not show the extra package.

## 3. Converting and Comparing

### Terminal: Four Formats

```bash
~/yolo_venv/bin/python 49_tensorrt/export_compare.py
```

```text
Format            File                  Size [MB]     Build [s]    mAP50  mAP50-95 Infer [ms] Total [ms]
PyTorch           best.pt                     5.5             0    0.996     0.909       2.53       3.27
ONNX Runtime      best.onnx                  10.7             1    0.996     0.908       2.42       3.20
TensorRT FP32     best_fp32.engine           11.6            10    0.996     0.908       1.00       1.72
TensorRT FP16     best_fp16.engine            7.2            12    0.996     0.908       0.50       1.25
```

- The results appear in `work/cup_engines/cups/`. Building one engine took 10 to 12 seconds.
- Inference is 2.5 times faster with the FP32 engine and 5.1 times faster with the FP16 engine. mAP50 is 0.996 for all four.
- "Total" adds preprocessing and postprocessing. Those two stay the same when the format changes, so the total is 2.6 times faster.

### Code: Exporting

```python
if kind == "onnx":
    return YOLO(source).export(format="onnx", imgsz=SIZE, simplify=True), time.time() - started
made = YOLO(source).export(format="engine", imgsz=SIZE, device=0, half=(kind == "fp16"))     # to a TensorRT engine by way of ONNX
```

- `format="engine"` is the TensorRT engine. With `half=True` it is built as FP16.
- The input size (640 × 640) is fixed when the engine is built. To use another size, build it again.

### Code: Measuring Under the Same Conditions

```python
result = YOLO(file, task="detect").val(data=test_data(), imgsz=SIZE, batch=1, rect=False, device=0, verbose=False, plots=False, ...)
speed = result.speed                                                       # time taken per image [ms]: preprocess · inference · postprocess
```

- Images go in one at a time (`batch=1`). That is because the robot's camera gives one image at a time.
- `rect=False` means feeding every format the same size. ultralytics uses an input fitted to the image ratio only for `.pt`, so they are made the same.

### What FP16 Loses

| | FP32 | FP16 |
|---|---|---|
| One number | 32 bits | 16 bits |
| Engine size | 11.6 MB | 7.2 MB |
| mAP50 | 0.996 | 0.996 |
| mAP50-95 | 0.908 | 0.908 |

- The numbers were cut to half the bits, yet mAP50 and mAP50-95 stay the same to three digits in this run. An earlier run with TensorRT 10.16 lost 0.005 in mAP50-95.
- The cup positions on the robot are compared again in section 4.

## 4. Measuring on the Robot

### Terminals 1 · 2: The Simulator and the Camera Position

```bash
# Terminal 1
source /opt/ros/jazzy/setup.bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked --shuffle 3
# Terminal 2
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
ros2 launch 45_pl2m_dock/dock.launch.py
```

- This is the same as section 5 of Lesson 47.

### Terminal 3: Finding Cups with the Engine

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py --timing --weights work/cup_engines/cups/best_fp16.engine
```

```text
[    87.8s] 9 images, 17 ms per image:  cup_blue 0.93 forward 0.493 · left -0.065 · height 0.796 m,  cup_pink 0.92 forward 0.648 · left +0.137 · height 0.795 m, ...
            image conversion 0.9 ms · YOLO 13.3 ms (preprocess 1.7 · inference 3.9 · postprocess 7.4 · other 0.3) · position and publishing 2.5 ms
```

- Just give the engine file to `--weights`. The code of the node is not changed. ultralytics looks at the format of the file and runs it accordingly.
- `--timing` splits the time to process one image into stages and prints it every second.

### The Same Thing with the PyTorch Model

```bash
~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py --timing --weights work/cup_engines/cups/best.pt
```

```text
            image conversion 1.1 ms · YOLO 16.1 ms (preprocess 1.3 · inference 8.7 · postprocess 5.7 · other 0.4) · position and publishing 1.3 ms
```

- Inference dropped from 8.7 ms to 3.9 ms. The whole image goes from 18 ms to 17 ms.

### Where the Time Goes

| | Inference | Not inference | Whole image |
|---|---|---|---|
| Small model · PyTorch | 8.7 ms | 9.8 ms | 18.4 ms |
| Small model · FP16 | 3.8 ms | 12.9 ms | 16.7 ms |

- Inference was cut by 4.9 ms, but the total was cut by only 1.7 ms. After switching to the engine, postprocessing grew from 5.8 ms to 7.9 ms. The reason was not checked.
- More than half of the time the node spends is not inference. Making only the model faster does not make the node that much faster.
- The table is the average of four one-second readings (about 40 images).

### Why It Differs from Measuring Alone

| | Section 3 (model only) | Section 4 (the robot's node) |
|---|---|---|
| What uses the GPU | This model alone | This model + Isaac Sim |
| PyTorch inference | 2.53 ms | 8.7 ms |
| FP16 inference | 0.50 ms | 3.8 ms |

- Section 3 was measured with the GPU to itself, and section 4 was measured while Isaac Sim was rendering the scene on the same GPU.
- A real robot has no simulator, so it should be closer to section 3. It was not measured on the robot's computer.

### Are the Cup Positions the Same?

| | Blue cup | Pink cup | Yellow cup |
|---|---|---|---|
| PyTorch | 3.3 mm | 1.6 mm | 1.5 mm |
| TensorRT FP16 | 3.3 mm | 1.6 mm | 1.4 mm |

- This is the distance from the ground truth, measured with `check_cups.py` from Lesson 47 (average of 50 images). They agree within 0.1 mm.
- Even after switching to the engine, the accuracy is good enough for the mission of Lesson 48.

## 5. When the Model Is Large

### Terminal: Training with a Large Model

```bash
~/yolo_venv/bin/yolo detect train data=work/cup_yolo/data.yaml model=yolo11m.pt epochs=40 imgsz=640 project=$PWD/work/cup_train name=cups_m
```

```text
40 epochs completed in 0.054 hours.
YOLO11m summary (fused): 125 layers, 20,032,345 parameters, 0 gradients, 67.8 GFLOPs
                   all         40         85      0.974      0.988      0.984      0.926
```

- `yolo11m` was trained instead of `yolo11n` on the same data as Lesson 47. The weights grow from 2.6 million to 20 million. It took about 3 minutes 20 seconds.

### Terminal: Converting and Comparing

```bash
~/yolo_venv/bin/python 49_tensorrt/export_compare.py --model cups_m
```

```text
Format            File                  Size [MB]     Build [s]    mAP50  mAP50-95 Infer [ms] Total [ms]
PyTorch           best.pt                    40.5             0    0.997     0.925       9.31      10.13
ONNX Runtime      best.onnx                  80.4             1    0.997     0.925       7.86       8.68
TensorRT FP32     best_fp32.engine           84.1            14    0.997     0.925       4.96       5.69
TensorRT FP16     best_fp16.engine           42.5            15    0.997     0.922       1.73       2.45
```

- Inference gets 5.4 times faster, from 9.31 ms to 1.73 ms. The large model run as FP16 is faster than the small model run in PyTorch (2.53 ms).

### On the Robot

| | Inference | Whole image |
|---|---|---|
| Large model · PyTorch | 19.6 ms | 25.8 ms |
| Large model · FP16 | 5.1 ms | 17.9 ms |
| (Small model · FP16) | 3.8 ms | 16.7 ms |

- With the large model, inference is most of the time for one image, so switching to the engine cuts the total by 7.9 ms.
- With the FP16 engine, the difference between the large and the small model is 1.2 ms. Switching to an engine lets you use a larger model in the same time.
- For these three cups, the small model already gives an mAP50 of 0.996, so the large model is not needed. This is headroom to use on tasks with many objects that are hard.

## 6. Is It As Much As We Need?

### The Camera Gives 10 Images per Second

| | Value |
|---|---|
| Interval at which the head camera gives images | 100 ms |
| Time the node takes to process one image (small model · PyTorch) | 18.4 ms |
| Time spent looking at cups in the mission (Lesson 48) | 2.6 seconds for three looks, 1.4 % of the whole mission |

- The current node finishes one image in a fifth of the interval at which images arrive. Getting faster does not make the mission faster.
- Speed up the places that measuring shows to be short. In this mission the time goes to the sideways moves and the arm motion (the timetable of Lesson 48).

### When the Gain Is Large

- When the model is large. That is when inference is most of the time for one image, as in section 5.
- When the camera is fast or there are several. With four cameras that give 30 images per second, one image must finish within 8 ms.
- When the GPU is small. The computer mounted on a robot is slower than the lesson PC. It was not measured on such a computer.

## 7. Things to Try

### Change It Yourself

- Use `cup_detector.py --timing --device cpu` to see the time it takes without a GPU.
- Run `export_compare.py --only fp16` twice and see how much the inference time changes from one measurement to the next.
- Start the simulator with `--gui` and see how the inference time of `--timing` changes.
- Convert the pallet jack model of Lesson 28 to an engine in the same way.

## 8. Summary

### What to Remember

- A TensorRT engine is a computation worked out in advance for that GPU. The trained model is converted to an engine by way of ONNX.
- The FP16 engine was 5.1 to 5.4 times faster at inference, with almost the same accuracy.
- In the robot's node, inference is only part of the total. Measuring stage by stage shows where to cut.
- Whether the speedup is useful is judged against the speed of the camera and the time of the mission.

### Limits

- INT8 was not covered. Exporting with `int8=True` in ultralytics failed while building the engine on the lesson PC (RTX 5060 Ti, TensorRT 10.16.1) with `Error Code 10: Internal Error (Could not find any implementation for node ...)`. It was not tried again with TensorRT 11.5.
- The reason postprocessing time grows after switching to the engine was not checked.
- It was not measured on a computer mounted on a robot (such as a Jetson). The speed numbers are the values of one lesson PC.
- The TensorRT node of Isaac ROS was not used.
