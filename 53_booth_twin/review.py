"""Lesson 53: Reviews in the digital twin whether a new stack of boxes can be placed in the booth. Does it block the paths the robot took, and does the stack fall over?

    ~/isaacsim/python.sh 50_usd_layers/make_layers.py                                    # first: the scene of Lesson 50
    ~/isaacsim/python.sh 53_booth_twin/review.py                                         # the booth now: distance between the robot's paths and the furniture
    ~/isaacsim/python.sh 53_booth_twin/review.py --at 6.9 -2.9 --layers 3                # does a 3-layer stack of boxes at that spot block a path
    ~/isaacsim/python.sh 53_booth_twin/review.py --at 8.5 -3.4 --layers 5 --drop 3       # run physics for 3 seconds to see whether it falls over
    ~/isaacsim/python.sh 53_booth_twin/review.py --at 8.5 -3.4 --layers 5 --jitter 0.10 --drop 3     # when each layer is shifted by up to 10 cm
    ~/isaacsim/python.sh 53_booth_twin/review.py --at 8.5 -3.4 --layers 3 --save goods   # keep this proposal as work/booth_layers/goods.usda
    Options: --photo file (photo from above)  --gui (view in a window)  --clear 0.40 (keep this much clear of the paths [m])

The proposal is not written to the original scene (layout.usda) but to a separate layer (Lesson 50). Without --save it is kept nowhere.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
LAYERS = os.path.join(REPO, "work", "booth_layers")
BOOTH = "/World/Site/Booth"                                        # where the booth sits in the scene of Lesson 50

parser = argparse.ArgumentParser()
parser.add_argument("--at", type=float, nargs=2, metavar=("X", "Y"), help="where to put the stack of boxes (booth coordinates [m])")
parser.add_argument("--layers", type=int, default=3, help="number of layers to stack")
parser.add_argument("--jitter", type=float, default=0.0, help="how far each layer is shifted sideways [m] (also turned by up to ±15°)")
parser.add_argument("--seed", type=int, default=0, help="random seed of the shift")
parser.add_argument("--clear", type=float, default=0.40, help="keep this much clear of the robot's paths [m]: half the robot width 0.32 + margin 0.08")
parser.add_argument("--drop", type=float, metavar="SECONDS", help="run physics for this long and check whether the boxes are still in place")
parser.add_argument("--save", metavar="NAME", help="save the proposal as work/booth_layers/NAME.usda")
parser.add_argument("--photo", metavar="PNG", help="save a photo from above")
parser.add_argument("--gui", action="store_true", help="open a window")
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({"headless": not args.gui})

import numpy as np
import omni.timeline
import omni.usd
from pxr import Sdf, Usd, UsdGeom

sys.path.insert(0, HERE)
import twin

context = omni.usd.get_context()
context.open_stage(os.path.join(LAYERS, "layout.usda"))
while context.get_stage_loading_status()[2] > 0:
    app.update()
stage = context.get_stage()
stage.Unload("/World/pl2m")                                        # the robot is not loaded (payload). What we look at here is the paths the robot took

# 1. The paths the robot took
paths = twin.load_paths()
twin.draw_paths(stage, paths)
print("Robot paths: " + ",  ".join(f"{name} {float(np.hypot(*np.diff(points, axis=0).T).sum()):.1f} m" for name, points in paths.items()), flush=True)

# 2. The booth now: the furniture closest to the paths
shapes = twin.footprints(stage, BOOTH)
groups = {}
for name, (distance, path) in twin.clearance(paths, shapes).items():
    group = "/".join(name.split("/")[:2])                          # e.g. People/staff_5, Parts/drink_stand
    if group not in groups or distance < groups[group][0]:
        groups[group] = (distance, path)
print(f"\nThe booth now: {len(shapes)} colliders. The five closest to the path center lines", flush=True)
for group, (distance, path) in sorted(groups.items(), key=lambda item: item[1][0])[:5]:
    print(f"  {group:<28}{distance:5.2f} m   ({path})", flush=True)

# 3. The proposal: a stack of boxes. Written to a separate layer
if args.at:
    proposal = Sdf.Layer.CreateAnonymous("proposal.usda")
    stage.GetRootLayer().subLayerPaths.insert(0, proposal.identifier)                 # put on top of the original scene. Only while open; layout.usda is not saved
                                                                                      # (when put on the session layer, physics did not run for the rigid bodies in it)
    with Usd.EditContext(stage, proposal):
        twin.add_stack(stage, args.at[0], args.at[1], args.layers, args.jitter, args.seed)
    distance, path = min(twin.clearance(paths, twin.footprints(stage, twin.STACK.rsplit("/", 1)[0])).values())
    verdict = "blocked" if distance < args.clear else "OK"
    print(f"\nProposal: at ({args.at[0]:.2f}, {args.at[1]:.2f}), boxes stacked {args.layers} high (height {twin.BOX[2] * args.layers:.2f} m)" + (f", each layer shifted by up to {args.jitter * 100:.0f} cm" if args.jitter else ""), flush=True)
    print(f"  Closest distance to a path {distance:.2f} m ({path})  →  {verdict} (clearance {args.clear:.2f} m)", flush=True)
    gap, neighbor = twin.nearest_shape(twin.footprints(stage, twin.STACK.rsplit("/", 1)[0]), shapes)
    print(f"  Nearest furniture {gap:.2f} m ({'/'.join(neighbor.split('/')[:2])})" + ("  →  overlaps" if gap <= 0.0 else ""), flush=True)
    if args.save:
        file = os.path.join(LAYERS, f"{args.save}.usda")
        proposal.Export(file)
        print(f"  Saved: {file}", flush=True)

timeline = omni.timeline.get_timeline_interface()
if args.drop or args.photo:
    timeline.play()
if args.at and args.drop:
    for _ in range(5):
        app.update()
    before = twin.box_states(stage)
    for _ in range(int(args.drop * 60)):
        app.update()
    moved = twin.fallen(before, twin.box_states(stage))
    print(f"  After {args.drop:g} s: " + ("all in place" if not moved else f"{len(moved)} moved away: " + ",  ".join(
        f"{name} height {z0:.2f} → {z1:.2f} m · sideways {side * 100:.0f} cm" for name, z0, z1, side in moved)), flush=True)
if args.photo:
    import omni.replicator.core as rep
    from isaacsim.core.utils.viewports import set_camera_view
    from PIL import Image
    camera = UsdGeom.Camera.Define(stage, "/PhotoCamera")
    camera.CreateFocalLengthAttr(18.0)
    center = args.at or (6.4, -3.0)
    set_camera_view(eye=[center[0] - 0.6, center[1] - 3.4, 6.0], target=[center[0], center[1], 0.3], camera_prim_path="/PhotoCamera")
    product = rep.create.render_product("/PhotoCamera", (1280, 720))
    picture = rep.AnnotatorRegistry.get_annotator("rgb")
    picture.attach([product])
    data = np.zeros(0)
    for count in range(400):
        app.update()
        data = np.asarray(picture.get_data())
        if data.ndim == 3 and count > 120:
            break
    Image.fromarray(data[:, :, :3]).save(args.photo)
    print("Photo saved:", args.photo, flush=True)
timeline.stop()
if args.gui:
    from isaacsim.core.utils.viewports import set_camera_view
    center = args.at or (6.4, -3.0)
    set_camera_view(eye=[center[0] - 0.6, center[1] - 3.4, 6.0], target=[center[0], center[1], 0.3])
    while app.is_running():
        app.update()
app.close()
