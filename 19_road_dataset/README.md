# 19. Collecting Road Recognition Data: Camera Images and Ground-Truth Masks — Command Sheet

- Before Pinky Pro can recognize the road with its camera, it needs training data. This lesson automatically collects camera images all over Pink City together with the ground truth of "where the road is". It follows [18. Autonomous Driving in Pink City](../18_pinky_nav2/README.md).

## 1. Setup

- The setup of Lesson 11 (`bash 11_pinky_import/prepare_pinky.sh`) must be done. ROS 2 is not used.

```bash
cd ~/nvidia-dli-lecture
git pull
```

## 2. A Trial Run of 20 Images

```bash
~/isaacsim/python.sh 19_road_dataset/collect_dataset.py --count 20 --out work/road_dataset_test
```

- Open the pictures in `work/road_dataset_test/preview/` and check that the images and the ground truth match.

## 3. Collecting 400 Images

```bash
~/isaacsim/python.sh 19_road_dataset/collect_dataset.py
```

```text
Collecting 400 images in Pink City → /home/user/nvidia-dli-lecture/work/road_dataset
  50 / 400
  ...
  400 / 400
Saved: 400 images, 360 for training · 40 for validation
Pixel share per class:
  0 other (buildings · walls · sky)   41.1 %
  1 sidewalk · park                   13.9 %
  2 road                              42.8 %
  3 center line                        0.9 %
  4 crosswalk · stop line              1.3 %
```

- About 1 minute on the lesson PC (RTX 5060 Ti). The folder is about 51 MB.

## What Gets Created (`work/road_dataset`)

| File | Contents |
|---|---|
| `images/000000.png` … | Camera images (640 × 360, same position and field of view as the Pinky Pro camera) |
| `masks/000000.png` … | Ground-truth masks: each pixel value is a class number 0 ~ 4 (looks almost black if you just open it) |
| `preview/000000.jpg` … | For checking: the image, the ground truth in color, and the two overlaid (first 24 images) |
| `poses.csv` | Position · heading · situation (lane / edge / any) of the robot for each image |
| `train.txt` · `val.txt` | Numbers of the 360 training images · 40 validation images |

## Class Numbers

| Number | Class | Color in the preview |
|---|---|---|
| 0 | Other (buildings · walls · trees · sky) | Black |
| 1 | Sidewalk · park | Pink |
| 2 | Road | Gray |
| 3 | Center line | Yellow |
| 4 | Crosswalk · stop line | White |

## Where the Camera Is Placed

| Situation | Share | Position | Heading |
|---|---|---|---|
| lane (normal driving) | About 60 % | Within 0.15 m to either side of the road centerline | Road direction ± about 15° |
| edge (about to leave the road) | About 25 % | Up to 0.26 m to either side (sidewalk included) | Road direction ± 45° |
| any (looking anywhere) | About 15 % | Up to 0.26 m to either side | Any direction |

- The direction and brightness of the sun also change for each image.

## Options

| Option | Meaning |
|---|---|
| `--count N` | Number of images to collect (default 400) |
| `--out FOLDER` | Folder to save to (default `work/road_dataset`) |
| `--seed N` | Random seed. The same value picks the same places (default 0) |
| `--gui` | Opens a window so you can watch the collection (slower) |

## Troubleshooting

| Symptom | Fix |
|---|---|
| It says the URDF is missing | Run `bash 11_pinky_import/prepare_pinky.sh` first |
| The pictures in masks look all black | This is normal. The pixel values are 0 ~ 4. Check with the pictures in `preview/` |
| You want to collect more | `--count 1000`. For different places, use `--seed 1` |
