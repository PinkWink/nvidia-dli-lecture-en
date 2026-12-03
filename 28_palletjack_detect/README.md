# 28. Training YOLO with Synthetic Data: Finding Pallet Jacks in Real Warehouse Photos — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [27. Making Synthetic Data](../27_palletjack_sdg/README.md).

| File |
|---|
| [to_yolo.py](to_yolo.py) |

## 1. Setup: A Virtual Environment for YOLO

### Creating the virtual environment (once)

```bash
sudo apt install python3-venv
python3 -m venv ~/yolo_venv
~/yolo_venv/bin/pip install ultralytics
~/yolo_venv/bin/python -c \
    "import torch, ultralytics; print(torch.__version__, torch.cuda.is_available(), ultralytics.__version__)"
```

```text
2.15.0+cu132 True 8.4.224
```

- `python3-venv` is the Ubuntu package that lets Python make virtual environments. It is needed only once (skipped if already installed).
- A **virtual environment** is a folder that holds Python packages separately. YOLO (ultralytics) installs its own version of PyTorch, so it is kept apart from the Python of Isaac Sim.
- The `True` in the middle means the GPU can be used.
- If ROS 2 is installed, `pip` may end with red `ERROR: pip's dependency resolver ...` lines that name ROS packages. They are about packages outside the virtual environment and can be ignored.
- The download is several GB (the folder is 6.0 GB on the lesson PC). The output above shows the versions installed for this lesson. Installing later gives newer versions.

### Differences from the NVIDIA example

| | NVIDIA example | This lesson |
|---|---|---|
| Model | DetectNet_v2 | YOLO11n |
| Tool | TAO Toolkit (Docker) | Python package `ultralytics` |
| Data | 5,000 images | 600 images |
| Real photo test | Pallet jack photos from LOCO | Same |

- The flow "retrain a pretrained model with my data → check the score → test with real photos" is the same. Only the tool was replaced with one that is easy to install.

## 2. Converting the Data to YOLO Format

### All 600 images

```bash
cd ~/nvidia-dli-lecture
git pull
~/yolo_venv/bin/python 28_palletjack_detect/to_yolo.py work/palletjack_dataset/warehouse \
    work/palletjack_dataset/plain
```

```text
Images: 600 (train 540, val 60), pallet jack boxes: 1659, images without a pallet jack: 69
Saved: /home/myname/nvidia-dli-lecture/work/palletjack_yolo/data.yaml
```

- 10 %, 60 images, are set aside for **validation**. They are not used for training, only for scoring.
- Lesson 27 counted 1,663 boxes (1,373 + 290). Four boxes narrower or shorter than 8 pixels are dropped, which leaves 1,659. An image whose only boxes were dropped counts as an image without a pallet jack.

### Only the 100 images without distractors (for comparison)

```bash
~/yolo_venv/bin/python 28_palletjack_detect/to_yolo.py work/palletjack_dataset/plain --out work/palletjack_yolo_plain
```

```text
Images: 100 (train 90, val 10), pallet jack boxes: 290, images without a pallet jack: 7
Saved: /home/myname/nvidia-dli-lecture/work/palletjack_yolo_plain/data.yaml
```

### What changes

| | KITTI (result of Lesson 27) | YOLO |
|---|---|---|
| One line | `palletjack 0.00 0 0.00 x1 y1 x2 y2 ...` | `0 x_center y_center width height` |
| Unit | Pixels | 0 to 1, divided by the image size |
| Object name | Text | Number (0 = palletjack) |

```text
0 0.430729 0.207721 0.136458 0.209559
```

- Lines with other names such as `pillar` and `wall` are dropped.

### data.yaml

```bash
cat work/palletjack_yolo/data.yaml
```

```text
path: /home/myname/nvidia-dli-lecture/work/palletjack_yolo
train: images/train
val: images/val
names:
  0: palletjack
```

- This file tells YOLO where the data is and what the object classes are.

## 3. Training

### The 600-image model

```bash
cd ~/nvidia-dli-lecture/work
~/yolo_venv/bin/yolo detect train model=yolo11n.pt data=$PWD/palletjack_yolo/data.yaml \
    epochs=40 imgsz=640 batch=16 project=$PWD/palletjack_runs name=all
```

```text
YOLO11n summary (fused): 101 layers, 2,597,051 parameters, 0 gradients, 6.4 GFLOPs
                 Class     Images  Instances      Box(P          R      mAP50  mAP50-95)
                   all         60        150      0.901      0.833      0.922      0.794
Speed: 0.1ms preprocess, 2.6ms inference, 0.0ms loss, 0.2ms postprocess per image
Results saved to /home/myname/nvidia-dli-lecture/work/palletjack_runs/all
```

- `yolo11n.pt` is the smallest YOLO, pretrained on 80 everyday object classes. It is downloaded automatically on the first run. It is trained again for the single class pallet jack (fine-tuning).
- `epochs=40` means going over the 540 images 40 times.
- `project` is given as a full path by adding `$PWD`. Only then are the results saved in `work/palletjack_runs`.
- Lesson PC: 1 minute 27 seconds. The resulting model is `palletjack_runs/all/weights/best.pt` (5.5 MB).

### The 100-image model

```bash
~/yolo_venv/bin/yolo detect train model=yolo11n.pt data=$PWD/palletjack_yolo_plain/data.yaml \
    epochs=40 imgsz=640 batch=16 project=$PWD/palletjack_runs name=plain
```

- Lesson PC: 28 seconds. The resulting model is `palletjack_runs/plain/weights/best.pt`.

### Training curves (600-image model)

- This is `palletjack_runs/all/results.png`. The top row is the training loss, the bottom row is the validation loss, and the four panels on the right are the scores. The loss goes down and the scores go up.

## 4. Scores: Comparing the Two Models on the Same Validation Images

### Validation commands

```bash
~/yolo_venv/bin/yolo detect val model=palletjack_runs/plain/weights/best.pt \
    data=$PWD/palletjack_yolo/data.yaml project=$PWD/palletjack_runs name=val_plain
~/yolo_venv/bin/yolo detect val model=palletjack_runs/all/weights/best.pt \
    data=$PWD/palletjack_yolo/data.yaml project=$PWD/palletjack_runs name=val_all
```

```text
                   all         60        150      0.736      0.473       0.62      0.444
```

```text
                   all         60        150      0.908      0.833      0.923      0.796
```

- Both models are scored on the **60 validation images of the 600-image set** (150 pallet jacks). Scenes with distractors are mixed in.

### Reading the scores

| Training data | P (precision) | R (recall) | mAP50 | mAP50-95 |
|---|---|---|---|---|
| 100 images without distractors | 0.736 | 0.473 | 0.620 | 0.444 |
| All 600 images | 0.908 | 0.833 | 0.923 | 0.796 |

- **P (precision)**: of the answers "pallet jack", the fraction that are real pallet jacks.
- **R (recall)**: of the real pallet jacks, the fraction that were found.
- **mAP50**: the overall score when a box counts as correct if it overlaps the ground truth by half or more. **mAP50-95** requires a more exact overlap to count as correct.
- The 100-image model finds fewer than half of the pallet jacks (R 0.473). The two models differ in both the number of images (100 / 600) and the presence of distractors. So this experiment alone cannot tell whether the difference comes from the distractors or from the number of images.

### Predictions drawn on validation images (600-image model)

- This is `palletjack_runs/all/val_batch0_pred.jpg`. The number next to a box is the confidence (0 to 1).

## 5. Testing with Real Warehouse Photos

### Getting the photos

```bash
git clone --depth 1 https://github.com/NVIDIA-AI-IOT/synthetic_data_generation_training_workflow.git sdg_workflow
ls sdg_workflow/images/loco_palletjacks | wc -l
```

```text
42
```

- The NVIDIA example repository contains 42 photos of real logistics warehouses. They are photos with pallet jacks picked from the public dataset LOCO. The download is 46 MB.

### Detecting with the two models

```bash
~/yolo_venv/bin/yolo detect predict model=palletjack_runs/plain/weights/best.pt \
    source=sdg_workflow/images/loco_palletjacks conf=0.4 project=$PWD/palletjack_runs name=loco_plain
~/yolo_venv/bin/yolo detect predict model=palletjack_runs/all/weights/best.pt \
    source=sdg_workflow/images/loco_palletjacks conf=0.4 project=$PWD/palletjack_runs name=loco_all
```

- `conf=0.4` means only boxes with a confidence of 0.4 or higher are drawn.
- The photos with boxes drawn are saved in `palletjack_runs/loco_plain` and `palletjack_runs/loco_all`.

### Results

| Training data | Photos with at least one box, out of 42 | Number of boxes |
|---|---|---|
| 100 images without distractors | 29 | 51 |
| All 600 images | 33 | 53 |

- These photos have no ground-truth boxes. So no score can be computed, and they are checked by eye. **More boxes does not mean better.** Wrong boxes are counted too.

### Good detections

- The top row is the 100-image model, the bottom row is the 600-image model.
- The 600-image model finds the pallet jacks in the three photos with 0.78 · 0.86 · 0.89. A model trained only on synthetic images also works on real photos.
- The 100-image model calls a stack of cardboard a pallet jack in the first photo (0.56), finds nothing in the second photo, and in the third photo puts a box on a forklift at the edge of the image (0.52).
- On these 42 photos the two models put boxes on a similar number of photos (29 and 33). The difference is in where the boxes are.

### Wrong detections (600-image model)

- It draws one large box (0.70) over a rack and the three pallet jacks parked in front of it, calls an office corner with a chair a pallet jack (0.85), and calls a person's legs a pallet jack (0.71).
- The synthetic scenes had no racks full of loads, no chairs, and no people. The model answered an object it had never seen with the most similar thing. This kind of difference between simulation and reality is called the **domain gap**.

### How to make it better

- Increase the data. The NVIDIA example uses 5,000 images.
- Add the wrongly detected objects (loaded racks, chairs, people) as distractors.
- Also change the materials of the floor and walls for every image.
- These three were not tried in this lesson. They have to be checked by repeating: generate again → train → look at real photos.

## 6. Summary

- **Fine-tuning**: A pretrained YOLO was trained again on 540 synthetic images for 1 minute 27 seconds.
- **Synthetic validation score**: mAP50 0.923 for the 600-image model, 0.620 for the 100-image model without distractors.
- **Real photos**: A model trained without a single real photo finds real pallet jacks. At the same time it also mistakes racks · chairs · people for pallet jacks.
- Even when the score on synthetic data is high, check separately with real photos.

### Next lesson

- Install the robot learning tool **Isaac Lab** and start reinforcement learning.
