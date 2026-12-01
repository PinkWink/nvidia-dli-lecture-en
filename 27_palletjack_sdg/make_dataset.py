"""Lesson 27: makes training data with Replicator for a model that finds pallet jacks in a warehouse.

    ~/isaacsim/python.sh 27_palletjack_sdg/make_dataset.py                       # 500 images of the warehouse with distractors
    ~/isaacsim/python.sh 27_palletjack_sdg/make_dataset.py --count 100 --plain --seed 1 --out work/palletjack_dataset/plain
    ~/isaacsim/python.sh 27_palletjack_sdg/make_dataset.py --count 24 --gui --out work/palletjack_dataset/test

Output
    <out>/Camera/rgb/N.png                 images
    <out>/Camera/object_detection/N.txt    box labels (KITTI format)

The same setup as the public NVIDIA example standalone_palletjack_sdg.py (synthetic_data_generation_training_workflow)
(warehouse · 3 pallet jack models · distractors · randomized every frame · KITTI), rewritten briefly for Isaac Sim 5.1.
"""
import argparse
import os
import time
from collections import Counter
from pathlib import Path

from isaacsim import SimulationApp

REPO = Path(__file__).resolve().parent.parent

parser = argparse.ArgumentParser()
parser.add_argument("--count", type=int, default=500, help="number of images to make")
parser.add_argument("--out", default="work/palletjack_dataset/warehouse", help="output folder")
parser.add_argument("--plain", action="store_true", help="do not place distractors")
parser.add_argument("--seed", type=int, default=0, help="random seed. The same value gives the same data")
parser.add_argument("--width", type=int, default=960)
parser.add_argument("--height", type=int, default=544)
parser.add_argument("--gui", action="store_true", help="open a window (slower)")
args = parser.parse_args()
OUT = Path(args.out).expanduser()
OUT = OUT if OUT.is_absolute() else Path(os.getcwd()) / OUT

app = SimulationApp({"headless": not args.gui, "renderer": "RayTracedLighting", "width": args.width, "height": args.height})

import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402

ASSETS = get_assets_root_path()
WAREHOUSE = ASSETS + "/Isaac/Environments/Simple_Warehouse/warehouse.usd"
TRUCKS = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/DigitalTwin/Assets/Warehouse/Equipment/Pallet_Trucks"
PALLETJACKS = [f"{TRUCKS}/Scale_A/PalletTruckScale_A01_PR_NVD_01.usd",
               f"{TRUCKS}/Heavy_Duty_A/HeavyDutyPalletTruck_A01_PR_NVD_01.usd",
               f"{TRUCKS}/Low_Profile_A/LowProfilePalletTruck_A01_PR_NVD_01.usd"]
PROPS = ASSETS + "/Isaac/Environments/Simple_Warehouse/Props/"
DISTRACTORS = [PROPS + name for name in (
    "S_TrafficCone.usd", "S_WetFloorSign.usd", "SM_BarelPlastic_A_01.usd", "SM_BarelPlastic_B_01.usd",
    "SM_CardBoxB_01_1262.usd", "SM_CardBoxD_01_1454.usd", "SM_CratePlastic_A_04.usd",
    "SM_PushcartA_02.usd", "SM_RackPile_04.usd", "SM_BucketPlastic_B.usd")]
AREA_LOW, AREA_HIGH = (-6, -6, 0), (6, 12, 0)        # ground area where objects are placed [m]

started = time.time()
rep.set_global_seed(args.seed)
rep.settings.carb_settings("/omni/replicator/RTSubframes", 4)      # reduces the ghosting left after objects are moved

# 1. Scene: warehouse
omni.usd.get_context().open_stage(WAREHOUSE)
while omni.usd.get_context().get_stage_loading_status()[2] > 0:
    app.update()
for _ in range(50):
    app.update()

# 2. Objects: 3 pallet jack models x 2 each (label name palletjack), 10 distractor models x 2 each (no label), camera
jacks = rep.create.group([rep.create.from_usd(path, semantics=[("class", "palletjack")], count=2) for path in PALLETJACKS])
props = None if args.plain else rep.create.group([rep.create.from_usd(path, count=2) for path in DISTRACTORS])
camera = rep.create.camera(clipping_range=(0.1, 1000000))

# 3. What to randomize every frame
with rep.trigger.on_frame(num_frames=args.count):
    with camera:                                        # camera position. Always looks at the middle of the warehouse
        rep.modify.pose(position=rep.distribution.uniform((-9.0, -11.0, 0.5), (7.0, 15.0, 4.0)), look_at=(0, 0, 0))
    with jacks:                                         # pallet jack position and direction. The models are in cm, so scale by 0.01
        rep.modify.pose(position=rep.distribution.uniform(AREA_LOW, AREA_HIGH),
                        rotation=rep.distribution.uniform((0, 0, 0), (0, 0, 360)), scale=0.01)
    with rep.get.prims(path_pattern="SteerAxles"):      # pallet jack body color
        rep.randomizer.color(colors=rep.distribution.uniform((0, 0, 0), (1, 1, 1)))
    if props is not None:
        with props:                                     # distractor position · direction · size
            rep.modify.pose(position=rep.distribution.uniform(AREA_LOW, AREA_HIGH),
                            rotation=rep.distribution.uniform((0, 0, 0), (0, 0, 360)),
                            scale=rep.distribution.uniform(1.0, 1.5))
    with rep.get.prims(path_pattern="RectLight"):       # ceiling light color · brightness. One in three is turned off
        rep.modify.attribute("color", rep.distribution.uniform((0.3, 0.3, 0.3), (1, 1, 1)))
        rep.modify.attribute("intensity", rep.distribution.uniform(3000.0, 25000.0))
        rep.modify.visibility(rep.distribution.choice([True, True, False]))

# 4. Saving: images + box labels (KITTI format)
writer = rep.WriterRegistry.get("KittiWriter")
writer.initialize(output_dir=str(OUT), omit_semantic_type=True)
writer.attach(rep.create.render_product(camera, (args.width, args.height)))
print(f"Making {args.count} images in the warehouse → {OUT}", flush=True)
rep.orchestrator.run_until_complete(num_frames=args.count)
rep.BackendDispatch.wait_until_done()

# 5. Counting what was made
labels = sorted((OUT / "Camera" / "object_detection").glob("*.txt"))
per_image = Counter()
for label in labels:
    per_image[sum(line.startswith("palletjack ") for line in label.read_text().splitlines())] += 1
boxes = sum(count * images for count, images in per_image.items())
print(f"Saved: {len(labels)} images, {boxes} pallet jack boxes, {time.time() - started:.0f} s", flush=True)
for count in sorted(per_image):
    print(f"  Images showing {count} pallet jacks: {per_image[count]}", flush=True)
app.close()
