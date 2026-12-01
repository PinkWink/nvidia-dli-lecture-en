"""Lesson 19: Collect training data for road recognition (segmentation) in Pink City - camera images + ground-truth masks.

    ~/isaacsim/python.sh 19_road_dataset/collect_dataset.py                 # 400 images (work/road_dataset)
    ~/isaacsim/python.sh 19_road_dataset/collect_dataset.py --count 1000    # change the number of images
    ~/isaacsim/python.sh 19_road_dataset/collect_dataset.py --count 20 --out work/road_dataset_test

What it makes (work/road_dataset)
    images/000000.png …    Images from the same position and field of view as the Pinky Pro camera (640 × 360)
    masks/000000.png …     Ground truth: a class number per pixel (0 other, 1 sidewalk · park, 2 road, 3 center line, 4 crosswalk · stop line)
    preview/000000.jpg …   Pictures to check by eye (image | ground truth in color | overlay) - first 24 only
    poses.csv              Position and heading of the robot that carries the camera, for each image
    train.txt · val.txt    Training and validation lists (9 : 1)

How the ground truth is made
    Isaac Sim gives the distance (depth) of every pixel along with the image. From the distance and the camera pose we compute the point each pixel sees.
    If the point is on the ground (z ≈ 0), we read its class from the "ground label map" (floor_labels.png) made by pink_city.py.
    If it is not on the ground (building · wall · tree · sky), it is class 0. Nobody has to paint anything by hand.
"""
import argparse
import math
import os
import sys

from isaacsim import SimulationApp

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--count", type=int, default=400, help="number of images to collect")
    parser.add_argument("--out", default=os.path.join(REPO, "work", "road_dataset"), help="folder to save to")
    parser.add_argument("--seed", type=int, default=0, help="random seed (same value gives the same data)")
    parser.add_argument("--gui", action="store_true", help="open a window (slower)")
    args = parser.parse_args()
    app = SimulationApp({"headless": not args.gui})

import numpy as np
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from PIL import Image
from pxr import Gf, UsdGeom, UsdLux

for folder in ("", "11_pinky_import", "12_pinky_sensors", "16_pink_city"):
    sys.path.insert(0, os.path.join(REPO, folder))
import pink_city
from common.sim import new_scene
from import_pinky import DEFAULT_URDF, ROBOT, find_urdf, import_pinky
from pinky_sensors import CAMERA, add_camera

SIZE = (640, 360)                      # image size (same as /camera/image_raw in Lesson 15)
FREE_CAMERA = "/World/DatasetCamera"
ROAD, RING, CORNER = pink_city.ROAD, pink_city.RING, pink_city.RING_CORNER
# Colors used to show the ground truth in color (in class number order)
PALETTE = np.array([(40, 40, 48), (232, 150, 190), (90, 96, 110), (250, 204, 60), (255, 255, 255)], dtype=np.uint8)


def road_centerlines(step=0.01):
    """Points on the road centerlines: an array of (x, y, heading[rad]). Ring road (rounded corners) + cross roads."""
    points = []
    s = RING - CORNER
    corners = [(s, s, 0.0), (-s, s, 90.0), (-s, -s, 180.0), (s, -s, 270.0)]      # center and start angle of each corner arc (counterclockwise)
    for k, (cx, cy, start) in enumerate(corners):
        for a in np.arange(start, start + 90.0, math.degrees(step / CORNER)):   # the curve of the corner
            r = math.radians(a)
            points.append((cx + CORNER * math.cos(r), cy + CORNER * math.sin(r), r + math.pi / 2))
        ex, ey = cx + CORNER * math.cos(math.radians(start + 90)), cy + CORNER * math.sin(math.radians(start + 90))
        nx, ny, _ = corners[(k + 1) % 4]
        tx, ty = nx + CORNER * math.cos(math.radians(start + 90)), ny + CORNER * math.sin(math.radians(start + 90))
        heading = math.atan2(ty - ey, tx - ex)
        for d in np.arange(0.0, math.hypot(tx - ex, ty - ey), step):            # the straight part up to the next corner
            points.append((ex + d * math.cos(heading), ey + d * math.sin(heading), heading))
    inner = RING - ROAD / 2
    for d in np.arange(-inner, inner, step):                                     # cross roads
        points.append((d, 0.0, 0.0))
        points.append((0.0, d, math.pi / 2))
    return np.array(points)


def sample_pose(rng, lines):
    """Pick one place to put the robot → (x, y, yaw[rad], kind)."""
    x, y, heading = lines[rng.integers(len(lines))]
    if rng.random() < 0.5:
        heading += math.pi                                   # drive in the opposite direction too
    kind = rng.random()
    if kind < 0.6:           # normal driving in the lane: within 0.15 m of the centerline, heading error ±15°
        offset, yaw, name = rng.uniform(-0.15, 0.15), heading + math.radians(rng.normal(0.0, 15.0)), "lane"
    elif kind < 0.85:        # about to leave the road: up to 0.26 m to either side (sidewalk included), heading error ±45°
        offset, yaw, name = rng.uniform(-0.26, 0.26), heading + math.radians(rng.uniform(-45.0, 45.0)), "edge"
    else:                    # looking in any direction
        offset, yaw, name = rng.uniform(-0.26, 0.26), rng.uniform(-math.pi, math.pi), "any"
    return x - offset * math.sin(heading), y + offset * math.cos(heading), yaw, name


def camera_mount(stage):
    """Put Pinky Pro in briefly to read the "camera pose relative to the robot" and the lens values, then make a free camera with the same values."""
    import_pinky(stage, find_urdf(DEFAULT_URDF), height=0.0)
    robot_camera = UsdGeom.Camera(add_camera(stage))
    for _ in range(5):
        app.update()
    robot_to_world = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(ROBOT))
    mount = omni.usd.get_world_transform_matrix(robot_camera.GetPrim()) * robot_to_world.GetInverse()
    camera = UsdGeom.Camera.Define(stage, FREE_CAMERA)
    for name in ("HorizontalAperture", "VerticalAperture", "FocalLength", "ClippingRange"):
        getattr(camera, f"Create{name}Attr")(getattr(robot_camera, f"Get{name}Attr")().Get())
    op = camera.AddTransformOp()
    stage.RemovePrim(ROBOT)                                  # remove the robot (only the camera teleports around and shoots)
    return camera, op, mount


def pixel_rays(camera):
    """Per pixel, "(x, y) in camera coordinates at distance 1" - multiply by the distance (depth) to get the point the pixel sees."""
    width, height = SIZE
    fx = width * camera.GetFocalLengthAttr().Get() / camera.GetHorizontalApertureAttr().Get()      # focal length [pixels]
    u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    return (u - width / 2) / fx, -(v - height / 2) / fx                                            # USD camera: +X right, +Y up, -Z forward


def make_mask(depth, rays, camera_to_world, labels):
    """Depth image → ground-truth mask. Pixels that see the ground read their class from the ground label map; the rest are 0."""
    d = np.where(np.isfinite(depth), depth, 0.0)
    points = np.stack([rays[0] * d, rays[1] * d, -d, np.ones_like(d)], axis=-1)       # points in camera coordinates
    world = points @ np.array(camera_to_world)                                       # world coordinates (USD uses row vector × matrix)
    x, y, z = world[..., 0], world[..., 1], world[..., 2]
    n = labels.shape[0]
    col = np.clip(((x + pink_city.HALF) * pink_city.PX_PER_M).astype(int), 0, n - 1)
    row = np.clip(((pink_city.HALF - y) * pink_city.PX_PER_M).astype(int), 0, n - 1)
    ground = np.isfinite(depth) & (np.abs(z) < 0.01) & (np.abs(x) < pink_city.HALF) & (np.abs(y) < pink_city.HALF)
    return np.where(ground, labels[row, col], pink_city.LABEL_OTHER).astype(np.uint8)


def preview(image, mask):
    """A picture with image | ground truth (color) | overlay side by side."""
    color = PALETTE[mask]
    blend = (image.astype(np.float32) * 0.45 + color.astype(np.float32) * 0.55).astype(np.uint8)
    return Image.fromarray(np.concatenate([image, color, blend], axis=1))


if __name__ == "__main__":
    rng = np.random.default_rng(args.seed)
    textures = pink_city.make_textures()
    labels = np.asarray(Image.open(textures["labels"]))
    stage = new_scene()
    pink_city.add_city(stage, textures)
    camera, camera_op, mount = camera_mount(stage)
    rays = pixel_rays(camera)
    light = UsdLux.DistantLight(stage.GetPrimAtPath("/World/Light"))
    light_rotate = light.GetPrim().GetAttribute("xformOp:rotateXYZ")

    render_product = rep.create.render_product(FREE_CAMERA, SIZE)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    distance = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")     # per pixel, distance in front of the camera [m]
    rgb.attach([render_product])
    distance.attach([render_product])
    omni.timeline.get_timeline_interface().play()
    for _ in range(60):
        app.update()

    out = os.path.abspath(os.path.expanduser(args.out))
    for name in ("images", "masks", "preview"):
        os.makedirs(os.path.join(out, name), exist_ok=True)
    lines = road_centerlines()
    rows, counts, saved = [], np.zeros(len(PALETTE), dtype=np.int64), 0
    print(f"Collecting {args.count} images in Pink City → {out}", flush=True)
    while saved < args.count:
        x, y, yaw, kind = sample_pose(rng, lines)
        robot = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw))) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(x, y, 0.0))
        camera_to_world = mount * robot
        camera_op.Set(camera_to_world)
        sun = (rng.uniform(15.0, 60.0), rng.uniform(-40.0, 40.0), rng.uniform(0.0, 360.0))     # change the sun direction and brightness for each image
        light_rotate.Set(Gf.Vec3f(sun[0], sun[1], 0.0))
        light.GetIntensityAttr().Set(float(rng.uniform(900.0, 2200.0)))
        for _ in range(12):                                  # wait a few frames until the picture at the new place is sharp
            app.update()
        image, depth = np.asarray(rgb.get_data()), np.asarray(distance.get_data())
        if image.ndim != 3 or depth.ndim != 2:
            continue
        if (depth < 0.03).mean() > 0.02:                     # discard places where the camera is inside an object
            continue
        image = image[:, :, :3]
        mask = make_mask(depth, rays, camera_to_world, labels)
        name = f"{saved:06d}"
        Image.fromarray(image).save(os.path.join(out, "images", name + ".png"))
        Image.fromarray(mask).save(os.path.join(out, "masks", name + ".png"))
        if saved < 24:
            preview(image, mask).save(os.path.join(out, "preview", name + ".jpg"), quality=90)
        rows.append(f"{name},{x:.3f},{y:.3f},{(math.degrees(yaw) + 180.0) % 360.0 - 180.0:.1f},{kind}")
        counts += np.bincount(mask.ravel(), minlength=len(PALETTE))
        saved += 1
        if saved % 50 == 0 or saved == args.count:
            print(f"  {saved} / {args.count}", flush=True)

    with open(os.path.join(out, "poses.csv"), "w") as f:
        f.write("name,x,y,yaw_deg,kind\n" + "\n".join(rows) + "\n")
    order = rng.permutation(saved)
    n_val = max(1, saved // 10)
    for filename, indices in (("val.txt", order[:n_val]), ("train.txt", order[n_val:])):
        with open(os.path.join(out, filename), "w") as f:
            f.write("\n".join(f"{i:06d}" for i in sorted(indices)) + "\n")
    print(f"Saved: {saved} images, {saved - n_val} for training · {n_val} for validation", flush=True)
    print("Pixel share per class:", flush=True)
    for k, share in enumerate(counts / counts.sum()):
        print(f"  {k} {pink_city.LABEL_NAMES[k]:<32} {share * 100:5.1f} %", flush=True)
    omni.timeline.get_timeline_interface().stop()
    app.close()
