"""Lesson 20: Run the exported ONNX model outside Isaac Sim (system Python + OpenCV).

    python3 20_road_segmentation/check_onnx.py

The ROS 2 node of the next lesson runs on the system Python. There is no PyTorch there, so it reads the ONNX file with OpenCV.
Needs: python3-opencv, python3-numpy (already there if you installed ROS 2).
"""
import argparse
import os
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
NAMES = ["other", "sidewalk", "road", "center line", "crosswalk"]
PALETTE = np.array([(40, 40, 48), (232, 150, 190), (90, 96, 110), (250, 204, 60), (255, 255, 255)], dtype=np.uint8)   # RGB
WIDTH, HEIGHT, MEAN, STD = 320, 180, 0.5, 0.25           # must be the same values as in train.py


def segment(net, bgr):
    """One OpenCV image (BGR) → class number image (180 × 320)."""
    rgb = cv2.cvtColor(cv2.resize(bgr, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    x = ((rgb.astype(np.float32) / 255.0 - MEAN) / STD).transpose(2, 0, 1)[None]      # (1, 3, H, W)
    net.setInput(x)
    return net.forward()[0].argmax(0).astype(np.uint8)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default=os.path.join(REPO, "work", "road_model", "road_seg.onnx"))
    parser.add_argument("--data", default=os.path.join(REPO, "work", "road_dataset"))
    parser.add_argument("--image", default=os.path.join(REPO, "work", "road_model", "onnx_check.png"), help="where to save the comparison image")
    args = parser.parse_args()
    net = cv2.dnn.readNetFromONNX(args.model)
    with open(os.path.join(args.data, "val.txt")) as f:
        ids = f.read().split()
    inter, union, seconds, rows = np.zeros(len(NAMES)), np.zeros(len(NAMES)), 0.0, []
    for k, name in enumerate(ids):
        bgr = cv2.imread(os.path.join(args.data, "images", name + ".png"))
        truth = cv2.imread(os.path.join(args.data, "masks", name + ".png"), cv2.IMREAD_GRAYSCALE)[1::2, 1::2]     # half size (picks the same pixels as train.py)
        start = time.time()
        answer = segment(net, bgr)
        seconds += time.time() - start
        for c in range(len(NAMES)):
            inter[c] += ((answer == c) & (truth == c)).sum()
            union[c] += ((answer == c) | (truth == c)).sum()
        if k < 4:
            small = cv2.resize(bgr, (WIDTH, HEIGHT))
            rows.append(np.concatenate([small, PALETTE[truth][:, :, ::-1], PALETTE[answer][:, :, ::-1]], axis=1))
    cv2.imwrite(args.image, np.concatenate(rows, axis=0))
    iou = inter / np.maximum(union, 1)
    print(f"OpenCV {cv2.__version__}: inference on {len(ids)} images, {seconds / len(ids) * 1000:.0f} ms per image (CPU)")
    for name, v in zip(NAMES, iou):
        print(f"  {name:<12} IoU {v:.3f}")
    print(f"Mean IoU {iou.mean():.3f}")
    print("Comparison image saved:", args.image)
