"""Lesson 49: convert the cup-finding model (Lesson 47) to ONNX and TensorRT engines, and compare accuracy, speed and file size on the same test images.

    ~/yolo_venv/bin/python 49_tensorrt/export_compare.py                  # PyTorch · ONNX · TensorRT FP32 · FP16 (building the engines takes a few minutes)
    ~/yolo_venv/bin/python 49_tensorrt/export_compare.py --only fp16      # just one
    ~/yolo_venv/bin/python 49_tensorrt/export_compare.py --model cups_m   # another model: work/cup_train/cups_m (trained with the large model yolo11m)
    ~/yolo_venv/bin/python 49_tensorrt/export_compare.py --json compare.json

Make the test images separately, so that they are not ones used for training:
    ~/isaacsim/python.sh 47_pl2m_vision/make_dataset.py --count 200 --seed 1 --out work/cup_yolo_test

Result: best.pt · best.onnx · best_fp32.engine · best_fp16.engine in work/cup_engines/<model name>/
"""
import argparse
import json
import os
import shutil
import time

from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.path.join(HERE, "..", "work"))
TEST = os.path.join(WORK, "cup_yolo_test")                                    # 200 test images (make_dataset.py --seed 1)
SOURCE = OUT = None                                                            # trained model file, folder for the results (set in main)
SIZE = 640                                                                     # one side of the image fed to the model [pixels]
NAMES = {"pt": "PyTorch", "onnx": "ONNX Runtime", "fp32": "TensorRT FP32", "fp16": "TensorRT FP16"}


def export(kind):
    """Convert the model to that format and put it in OUT. (file, time taken [s])"""
    source = shutil.copy(SOURCE, os.path.join(OUT, "best.pt"))                 # the exported file appears next to the .pt
    if kind == "pt":
        return source, 0.0
    started = time.time()
    if kind == "onnx":
        return YOLO(source).export(format="onnx", imgsz=SIZE, simplify=True), time.time() - started
    made = YOLO(source).export(format="engine", imgsz=SIZE, device=0, half=(kind == "fp16"))     # to a TensorRT engine by way of ONNX
    return shutil.move(made, os.path.join(OUT, f"best_{kind}.engine")), time.time() - started


def test_data():
    """Write a config file that uses all 200 test images. make_dataset.py splits them into two folders, train and val, so join the two."""
    names = open(os.path.join(TEST, "data.yaml")).read().split("names:")[1]
    path = os.path.join(OUT, "test.yaml")
    with open(path, "w") as file:
        file.write(f"path: {TEST}\ntrain: images/train\nval: [images/train, images/val]\nnames:{names}")
    return path


def measure(file):
    """Measure accuracy and speed on the test images. Images go in one at a time (the way the robot uses it).

    rect=False: feed every format the same size (640 × 640, the rest filled with gray). ultralytics uses an input fitted to the image ratio only for .pt, so make them the same.
    """
    result = YOLO(file, task="detect").val(data=test_data(), imgsz=SIZE, batch=1, rect=False, device=0, verbose=False, plots=False,
                                           project=os.path.join(OUT, "val"), name=os.path.basename(file), exist_ok=True)
    speed = result.speed                                                       # time taken per image [ms]: preprocess · inference · postprocess
    return {"mAP50": result.box.map50, "mAP50_95": result.box.map, "inference_ms": speed["inference"],
            "total_ms": speed["preprocess"] + speed["inference"] + speed["postprocess"]}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--only", choices=list(NAMES), help="do just one")
    parser.add_argument("--json", metavar="FILE", help="save the results to this file")
    parser.add_argument("--model", default="cups", help="name of the training result under work/cup_train (default: cups from Lesson 47)")
    args = parser.parse_args()
    global SOURCE, OUT
    SOURCE, OUT = os.path.join(WORK, "cup_train", args.model, "weights", "best.pt"), os.path.join(WORK, "cup_engines", args.model)
    os.makedirs(OUT, exist_ok=True)
    rows = []
    for kind in [args.only] if args.only else list(NAMES):
        file, seconds = export(kind)
        row = {"kind": kind, "file": os.path.basename(file), "size_MB": os.path.getsize(file) / 1e6, "export_s": seconds}
        row.update(measure(file))
        rows.append(row)
    print(f"\n{'Format':<18}{'File':<22}{'Size [MB]':>9}{'Build [s]':>14}{'mAP50':>9}{'mAP50-95':>10}{'Infer [ms]':>11}{'Total [ms]':>11}")
    for row in rows:
        print(f"{NAMES[row['kind']]:<18}{row['file']:<22}{row['size_MB']:>9.1f}{row['export_s']:>14.0f}{row['mAP50']:>9.3f}{row['mAP50_95']:>10.3f}"
              f"{row['inference_ms']:>11.2f}{row['total_ms']:>11.2f}")
    if args.json:
        with open(args.json, "w") as file:
            json.dump(rows, file, indent=1)
        print("Saved:", args.json)


if __name__ == "__main__":
    main()
