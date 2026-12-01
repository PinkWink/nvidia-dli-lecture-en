"""Lesson 47: Makes the training data for a model that finds the cups on the booth tables. The output is in the format YOLO training uses directly.

    ~/isaacsim/python.sh 47_pl2m_vision/make_dataset.py                    # 400 images → work/cup_yolo
    ~/isaacsim/python.sh 47_pl2m_vision/make_dataset.py --count 12 --out work/cup_yolo_test
    ~/isaacsim/python.sh 47_pl2m_vision/make_dataset.py --count 12 --gui   # show in a window (slower)

Output
    <out>/images/{train,val}/N.png     images (640 × 480, same lens as the head camera)
    <out>/labels/{train,val}/N.txt     box labels (YOLO format: number x-center y-center width height)
    <out>/data.yaml                    training settings (0 cup_pink · 1 cup_blue · 2 cup_yellow)

Differences from Lesson 27
    Lesson 27     Writes the random rules in the Replicator graph (rep.trigger.on_frame) and leaves saving to KittiWriter
    This lesson   Changes the scene directly in a Python loop and takes one image at a time (rep.orchestrator.step). Reads the labels from the Annotator and writes them itself
"""
import argparse
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
CLASSES = ["cup_pink", "cup_blue", "cup_yellow"]
SIZE, FOVY = (640, 480), 60.0                     # same size · vertical field of view as the head camera
# Tops the cups are placed on: (center x, y, height, shape, size). A box has (x length, y length), a disc has (radius,)
TOPS = {"drinks": (7.65, -1.60, 0.75, "box", (0.62, 0.42)),
        "consult_1": (6.28, -1.90, 0.72, "disc", (0.30,)),
        "consult_2": (6.38, -4.43, 0.72, "disc", (0.30,))}

parser = argparse.ArgumentParser()
parser.add_argument("--count", type=int, default=400, help="number of images to make")
parser.add_argument("--out", default="work/cup_yolo", help="folder to save into")
parser.add_argument("--seed", type=int, default=0, help="random seed. The same value gives the same data")
parser.add_argument("--gui", action="store_true", help="open a window")
args = parser.parse_args()
OUT = os.path.abspath(os.path.expanduser(args.out))

from isaacsim import SimulationApp
app = SimulationApp({"headless": not args.gui, "renderer": "RayTracedLighting"})

import numpy as np
import omni.replicator.core as rep
from isaacsim.core.utils.semantics import add_labels
from PIL import Image
from pxr import Gf, UsdGeom, UsdLux

sys.path.insert(0, REPO)
for folder in ("38_pl2m_booth", "44_pl2m_nav"):
    sys.path.insert(0, os.path.join(REPO, folder))
import make_booth
from booth import STATIONS
from common.sim import new_scene, set_pose

started = time.time()
rng = random.Random(args.seed)
rep.settings.carb_settings("/omni/replicator/RTSubframes", 4)          # reduces the ghosting left after moving objects

# 1. Scene: booth + lights + cups (Lesson 38). The robot is not added
stage = new_scene()
mjcf = make_booth.read_mjcf(make_booth.build_mjcf())
make_booth.add_booth(stage, mjcf)
make_booth.add_lights(stage, mjcf)
make_booth.add_cups(stage)
cups = {name: stage.GetPrimAtPath(f"/World/Cups/{name}") for name in CLASSES}
colors = {name: color for name, _, color in make_booth.CUPS}
for name, prim in cups.items():
    add_labels(prim, labels=[name], instance_name="class")            # the name written in the labels
lights = [(UsdLux.LightAPI(prim).GetIntensityAttr(), UsdLux.LightAPI(prim).GetIntensityAttr().Get())
          for prim in stage.Traverse() if prim.HasAPI(UsdLux.LightAPI) and "/Booth/Lights" in str(prim.GetPath())]

# 2. Camera: same lens as the head camera. Its position changes for every image
camera = UsdGeom.Camera.Define(stage, "/World/DatasetCamera")
aperture = 20.955
camera.CreateHorizontalApertureAttr(aperture)
camera.CreateVerticalApertureAttr(aperture * SIZE[1] / SIZE[0])
camera.CreateFocalLengthAttr(aperture * SIZE[1] / SIZE[0] / 2.0 / math.tan(math.radians(FOVY / 2.0)))
camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 50.0))
view = UsdGeom.Xformable(camera.GetPrim()).AddTransformOp()
product = rep.create.render_product("/World/DatasetCamera", SIZE)
color_out = rep.AnnotatorRegistry.get_annotator("rgb")
boxes_out = rep.AnnotatorRegistry.get_annotator("bounding_box_2d_tight")     # a box around only the visible part
color_out.attach(product)
boxes_out.attach(product)


def look_from(eye, target):
    """Puts the camera at eye, looking at target. A USD camera looks along -Z, with +Y up."""
    view.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse())


def spot_on(top, taken, gap=0.07, margin=0.04):
    """One free spot on a top. More than gap away from the other cups and more than margin from the edge."""
    cx, cy, _, shape, size = TOPS[top]
    while True:
        if shape == "box":
            x, y = rng.uniform(-size[0] / 2 + margin, size[0] / 2 - margin), rng.uniform(-size[1] / 2 + margin, size[1] / 2 - margin)
        else:
            radius, angle = (size[0] - margin) * math.sqrt(rng.random()), rng.uniform(0.0, 2.0 * math.pi)
            x, y = radius * math.cos(angle), radius * math.sin(angle)
        if all(math.hypot(cx + x - px, cy + y - py) >= gap for px, py in taken):
            return cx + x, cy + y


for split in ("train", "val"):
    for kind in ("images", "labels"):
        os.makedirs(os.path.join(OUT, kind, split), exist_ok=True)
print(f"Making {args.count} images in the booth → {OUT}", flush=True)
counts, empty = dict.fromkeys(CLASSES, 0), 0
for index in range(args.count):
    # 3. Changed for every image: the table in view, the cup positions and colors, the camera position, the light brightness
    station = rng.choice(["drinks", "drinks", "consult_1", "consult_2"])
    taken = []
    for name, prim in cups.items():
        where = rng.choice([station, station, station, rng.choice(list(TOPS)), None])       # None = put away (not visible)
        if where is None:
            set_pose(prim, translate=(0.0, 0.0, -5.0))
            continue
        x, y = spot_on(where, taken)
        taken.append((x, y))
        set_pose(prim, translate=(x, y, TOPS[where][2] + make_booth.CUP_SIZE[1] / 2.0))
        UsdGeom.Gprim(prim).GetDisplayColorAttr().Set([Gf.Vec3f(*[min(1.0, max(0.0, c + rng.uniform(-0.06, 0.06))) for c in colors[name]])])
    (gx, gy, yaw), (ex, ey) = STATIONS[station]["goal"], STATIONS[station]["edge"]
    back, side = rng.uniform(0.30, 1.25), rng.uniform(-0.25, 0.25)                         # back · sideways from the table edge [m]
    eye = (ex - back * math.cos(yaw) - side * math.sin(yaw), ey - back * math.sin(yaw) + side * math.cos(yaw), rng.uniform(1.00, 1.20))
    ahead = rng.uniform(0.00, 0.30)                                                        # look this far inward from the edge
    look_from(eye, (ex + ahead * math.cos(yaw) + rng.uniform(-0.15, 0.15), ey + ahead * math.sin(yaw) + rng.uniform(-0.15, 0.15), TOPS[station][2] + rng.uniform(-0.10, 0.15)))
    scale = rng.uniform(0.5, 1.6)
    for attribute, base in lights:
        attribute.Set(base * scale)

    # 4. Take one image and write the labels in YOLO format
    rep.orchestrator.step(rt_subframes=4)
    found = boxes_out.get_data()
    names = {int(key): value["class"] for key, value in found["info"]["idToLabels"].items()}
    lines = []
    for box in found["data"]:
        name = names.get(int(box["semanticId"]))
        width, height = float(box["x_max"] - box["x_min"]), float(box["y_max"] - box["y_min"])
        if name not in CLASSES or width < 6 or height < 6:                                 # drop the ones that look too small
            continue
        lines.append(f"{CLASSES.index(name)} {(box['x_min'] + box['x_max']) / 2 / SIZE[0]:.6f} {(box['y_min'] + box['y_max']) / 2 / SIZE[1]:.6f} "
                     f"{width / SIZE[0]:.6f} {height / SIZE[1]:.6f}")
        counts[name] += 1
    empty += not lines
    split = "val" if index % 10 == 9 else "train"                                          # one image in ten is for validation
    Image.fromarray(color_out.get_data()[..., :3]).save(os.path.join(OUT, "images", split, f"{index:04d}.png"))
    with open(os.path.join(OUT, "labels", split, f"{index:04d}.txt"), "w") as file:
        file.write("\n".join(lines) + ("\n" if lines else ""))

with open(os.path.join(OUT, "data.yaml"), "w") as file:
    file.write(f"path: {OUT}\ntrain: images/train\nval: images/val\nnames:\n" + "".join(f"  {k}: {name}\n" for k, name in enumerate(CLASSES)))
print(f"Saved: {args.count} images (train {args.count - args.count // 10}, val {args.count // 10}), {time.time() - started:.0f} s", flush=True)
print("Boxes: " + ",  ".join(f"{name} {count}" for name, count in counts.items()) + f",  images with no cup {empty}", flush=True)
app.close()
