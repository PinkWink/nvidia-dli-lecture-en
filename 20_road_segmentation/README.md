# 20. Training a Model That Recognizes the Road: Segmentation — Command Sheet

- With the 400 images collected in Lesson 19, this lesson trains a model that predicts "road · center line · sidewalk …" for every pixel of the camera image. It uses the PyTorch bundled with Isaac Sim, and installs only the `onnx` package, used to save the model, once. It follows [19. Collecting Road Recognition Data](../19_road_dataset/README.md).

## 1. Setup

- `work/road_dataset` must exist (Lesson 19).

```bash
cd ~/nvidia-dli-lecture
git pull
ls work/road_dataset
```

```text
images  masks  poses.csv  preview  train.txt  val.txt
```

## 2. Checking the PyTorch in Isaac Sim · Installing onnx

```bash
~/isaacsim/python.sh -c "import torch; print(torch.__version__, torch.cuda.is_available())"
```

```text
2.7.0+cu128 True
```

- `True` = training can run on the GPU. With `False`, training still works on the CPU but takes much longer.

- The `onnx` package is used when the trained model is saved in ONNX format. Install it only once.

```bash
~/isaacsim/python.sh -m pip install --user onnx
```

- If it is already installed, pip skips it with `Requirement already satisfied`. If you leave this step out, training runs to the end but the final save fails with the error `Module onnx is not installed!`.

## 3. Training

```bash
~/isaacsim/python.sh 20_road_segmentation/train.py
```

```text
Device cuda (NVIDIA GeForce RTX 5060 Ti), PyTorch 2.7.0+cu128
Training 360 images · validation 40 images, input 320 × 180, model parameters 488,069
Pixel share per class → weight: other 41.0% → 0.31, sidewalk 14.0% → 0.53, road 42.9% → 0.30, center line 0.9% → 2.12, crosswalk 1.3% → 1.74
Epoch TrainLoss   ValLoss Mean IoU   other  sidewalk  road  center line  crosswalk
    1    1.2461    1.3885    0.131   0.173  0.000  0.483  0.000  0.000 ← saved
    5    0.7438    0.5894    0.665   0.835  0.612  0.934  0.740  0.203 ← saved
   10    0.3319    0.2503    0.786   0.887  0.674  0.979  0.794  0.596 ← saved
   20    0.1392    0.1011    0.867   0.933  0.798  0.987  0.871  0.743
   30    0.0728    0.0613    0.904   0.965  0.878  0.991  0.880  0.808
   36    0.0597    0.0517    0.927   0.975  0.913  0.990  0.875  0.881 ← saved
   40    0.0610    0.0507    0.924   0.976  0.913  0.991  0.876  0.864
Training time 56 s. Best mean IoU 0.927
Per-class IoU of the saved model (validation):
  other        0.975
  sidewalk     0.913
  road         0.990
  center line  0.875
  crosswalk    0.881
Saved: .../work/road_model/road_seg.pt, road_seg.onnx (2.0 MB), training.png, predictions.png
```

- About 1 minute on the lesson PC (RTX 5060 Ti). No simulator window opens (`python.sh` is used only as a Python launcher). The numbers can differ a little from PC to PC.

## 4. Running the ONNX Model Outside Isaac Sim

```bash
python3 20_road_segmentation/check_onnx.py
```

```text
OpenCV 4.6.0: inference on 40 images, 12 ms per image (CPU)
  other        IoU 0.976
  sidewalk     IoU 0.915
  road         IoU 0.991
  center line  IoU 0.875
  crosswalk    IoU 0.882
Mean IoU 0.927
Comparison image saved: .../work/road_model/onnx_check.png
```

- If the system Python (the Python that ROS 2 uses) and OpenCV alone give the same accuracy, the model is ready for the ROS 2 node of the next lesson.

## What Gets Created (`work/road_model`)

| File | Contents |
|---|---|
| `road_seg.pt` | The model at its best point (PyTorch) |
| `road_seg.onnx` | The same model in a format other programs can use (2.0 MB). The ROS 2 node of the next lesson reads it |
| `history.csv` · `training.png` | Loss · IoU for each epoch |
| `predictions.png` | 6 validation images: image, ground truth, model answer |
| `onnx_check.png` | The comparison image made by `check_onnx.py` |

## Options (`train.py`)

| Option | Meaning |
|---|---|
| `--epochs N` | How many times to go through the whole dataset (default 40) |
| `--batch N` | Number of images fed at a time (default 16) |
| `--lr X` | Learning rate (default 0.002) |
| `--data FOLDER` · `--out FOLDER` | Data · output folders |

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Module onnx is not installed!` at the end of training | Run `~/isaacsim/python.sh -m pip install --user onnx` from section 2 and train again |
| "No data found" | Run `collect_dataset.py` of Lesson 19 first |
| `CUDA out of memory` | `--batch 8` |
| Center line IoU is below 0.5 | `--epochs 60`, or increase the data to 1000 images (`collect_dataset.py --count 1000`) |
| `No module named 'cv2'` in `check_onnx.py` | `sudo apt install python3-opencv` |
