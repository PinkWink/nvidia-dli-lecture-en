"""Lesson 28: converts the data of Lesson 27 (KITTI format) to the YOLO training format.

    ~/yolo_venv/bin/python 28_palletjack_detect/to_yolo.py work/palletjack_dataset/warehouse work/palletjack_dataset/plain
    ~/yolo_venv/bin/python 28_palletjack_detect/to_yolo.py work/palletjack_dataset/plain --out work/palletjack_yolo_plain

One KITTI line:  name truncated occluded angle  x1 y1 x2 y2 ...   (pixels. top-left · bottom-right)
One YOLO line:   number x_center y_center width height            (0 to 1, divided by the image size)

Result: <out>/images/{train,val}, <out>/labels/{train,val}, <out>/data.yaml. Images are linked, not copied.
"""
import argparse
import random
from pathlib import Path

from PIL import Image

parser = argparse.ArgumentParser()
parser.add_argument("datasets", nargs="+", help="folders made by make_dataset.py (several allowed)")
parser.add_argument("--out", default="work/palletjack_yolo", help="folder to save to")
parser.add_argument("--val", type=float, default=0.1, help="fraction to set aside for validation")
parser.add_argument("--min-pixels", type=int, default=8, help="drop boxes narrower or shorter than this")
args = parser.parse_args()

out = Path(args.out).expanduser().resolve()        # absolute path, because YOLO reads relative paths from its own folder
for split in ("train", "val"):
    (out / "images" / split).mkdir(parents=True, exist_ok=True)
    (out / "labels" / split).mkdir(parents=True, exist_ok=True)

items = []
for dataset in args.datasets:
    dataset = Path(dataset).expanduser().resolve()
    for image in sorted((dataset / "Camera" / "rgb").glob("*.png")):
        items.append((dataset.name, image, dataset / "Camera" / "object_detection" / f"{image.stem}.txt"))
random.Random(0).shuffle(items)
val_count = int(len(items) * args.val)

boxes = empty = 0
for index, (tag, image, label) in enumerate(items):
    split = "val" if index < val_count else "train"
    width, height = Image.open(image).size
    lines = []
    for row in label.read_text().splitlines() if label.exists() else []:
        field = row.split()
        if field[0] != "palletjack":               # drop the names the warehouse already had (floor, wall ...)
            continue
        x1, y1, x2, y2 = map(float, field[4:8])
        if x2 - x1 < args.min_pixels or y2 - y1 < args.min_pixels:
            continue
        lines.append(f"0 {(x1 + x2) / 2 / width:.6f} {(y1 + y2) / 2 / height:.6f} "
                     f"{(x2 - x1) / width:.6f} {(y2 - y1) / height:.6f}")
    boxes += len(lines)
    empty += not lines
    name = f"{tag}_{image.stem}"
    (out / "labels" / split / f"{name}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
    link = out / "images" / split / f"{name}.png"
    if not link.exists():
        link.symlink_to(image)

(out / "data.yaml").write_text(f"path: {out}\ntrain: images/train\nval: images/val\nnames:\n  0: palletjack\n")
print(f"Images: {len(items)} (train {len(items) - val_count}, val {val_count}), pallet jack boxes: {boxes}, images without a pallet jack: {empty}")
print(f"Saved: {out / 'data.yaml'}")
