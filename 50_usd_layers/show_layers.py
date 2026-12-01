"""Lesson 50: Opens the split scene (scene.usda) in Isaac Sim and shows which file each value came from. You can mute a layer or switch a Variant.

    ~/isaacsim/python.sh 50_usd_layers/show_layers.py                          # open and print the three cups' color · position and the files that gave those values
    ~/isaacsim/python.sh 50_usd_layers/show_layers.py --mute rearrange.usda    # mute the alternative → the original layout
    ~/isaacsim/python.sh 50_usd_layers/show_layers.py --color cup_blue=pink    # switch a Variant while the scene is open (not written to the file)
    ~/isaacsim/python.sh 50_usd_layers/show_layers.py --no-payload             # open without loading the payloads (booth · robot) (a scene with only the cups)
    ~/isaacsim/python.sh 50_usd_layers/show_layers.py --photo scene.png        # save one photo looking at the drink stand
    ~/isaacsim/python.sh 50_usd_layers/show_layers.py --play 3                 # run physics for 3 seconds to see whether the cups stay standing
    ~/isaacsim/python.sh 50_usd_layers/show_layers.py --gui                    # view in a window (you can change things yourself in the Layer window · Variants in Property)
"""
import argparse
import os
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(REPO, "work", "booth_layers")
VIEWS = {"stand": ((7.95, -4.05, 2.05), (7.80, -1.70, 0.80)),      # a spot showing the drink stand and the person next to it: (camera, look-at point)
         "booth": ((3.6, -6.2, 3.0), (6.4, -2.6, 0.6))}            # a spot showing the robot and the drink stand together

parser = argparse.ArgumentParser()
parser.add_argument("--file", default="scene.usda", help="file to open (inside work/booth_layers)")
parser.add_argument("--mute", nargs="+", metavar="LAYER", default=[], help="file names of the layers to mute")
parser.add_argument("--color", nargs="+", metavar="CUP=COLOR", default=[], help="switch a cup's color Variant. Example: cup_blue=pink")
parser.add_argument("--no-payload", action="store_true", help="do not load the payloads (booth · robot)")
parser.add_argument("--photo", metavar="PNG", help="save one photo looking at the drink stand")
parser.add_argument("--view", choices=list(VIEWS), default="stand", help="viewpoint of the photo · window: stand = close to the drink stand, booth = robot and drink stand together")
parser.add_argument("--play", type=float, metavar="SECONDS", help="run physics for this long")
parser.add_argument("--gui", action="store_true", help="open a window")
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({"headless": not args.gui})

import numpy as np
import omni.timeline
import omni.usd
from pxr import Usd, UsdGeom


def short(layer):
    return os.path.basename(layer.identifier)


def describe(stage):
    """For each cup: the selected color, the position, and the files that gave those values (strongest first)."""
    cups = stage.GetPrimAtPath("/World/Cups")
    for cup in cups.GetChildren() if cups else []:
        color = cup.GetVariantSets().GetVariantSet("color").GetVariantSelection()
        place = cup.GetAttribute("xformOp:translate")
        x, y, z = place.Get()
        opinions = " > ".join(short(spec.layer) for spec in place.GetPropertyStack(Usd.TimeCode.Default()))       # the files that wrote this value. The first one wins
        print(f"  {cup.GetName():<11} color {color:<7} position ({x:.2f}, {y:.2f}, {z:.3f})   position written in: {opinions}", flush=True)
    person = stage.GetPrimAtPath("/World/Site/Booth/People/staff_5")
    if person:
        print(f"  Person next to the drink stand (staff_5): {'present' if person.IsActive() else 'off (active = false)'}", flush=True)


started = time.time()
path = os.path.join(OUT, args.file)
context = omni.usd.get_context()
context.open_stage(path, load_set=omni.usd.UsdContextInitialLoadSet.LOAD_NONE if args.no_payload else omni.usd.UsdContextInitialLoadSet.LOAD_ALL)
while context.get_stage_loading_status()[2] > 0:                    # until no file is still loading
    app.update()
stage = context.get_stage()
print(f"Opened: {args.file}  ({time.time() - started:.2f} s)", flush=True)
print("Layers (strongest first): " + " > ".join(short(layer) for layer in stage.GetLayerStack()[1:]), flush=True)       # the session layer at the front is left out
print(f"Prims: {len(list(stage.Traverse()))}" + (" (payloads not loaded)" if args.no_payload else ""), flush=True)
describe(stage)

for name in args.mute:
    stage.MuteLayer(next(layer.identifier for layer in stage.GetLayerStack() if short(layer) == name))     # mute: the file stays as it is and is treated as absent in this scene only
if args.mute:
    print(f"\nMuted layers: {', '.join(args.mute)}", flush=True)
    describe(stage)
for item in args.color:
    name, color = item.split("=")
    stage.GetPrimAtPath(f"/World/Cups/{name}").GetVariantSets().GetVariantSet("color").SetVariantSelection(color)
if args.color:
    print(f"\nVariant switched: {', '.join(args.color)}  (only in the open scene. Unless you save, the file stays the same)", flush=True)
    describe(stage)

timeline = omni.timeline.get_timeline_interface()
if args.play or args.photo:
    timeline.play()                                                 # both physics and the photo work during Play (Lesson 38). Turn it on once, without stopping and restarting
if args.play:
    for _ in range(int(args.play * 60)):
        app.update()
    print(f"\nCup heights after {args.play:g} s: " + ",  ".join(
        f"{cup.GetName()} {UsdGeom.Xformable(cup).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()[2]:.3f} m"
        for cup in stage.GetPrimAtPath("/World/Cups").GetChildren()), flush=True)
if args.photo:
    import omni.replicator.core as rep
    from PIL import Image
    camera = UsdGeom.Camera.Define(stage, "/PhotoCamera")           # created in the session layer: not written to the file
    camera.CreateFocalLengthAttr(18.0 if args.view == "booth" else 50.0)          # a short focal length for the wide view
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=list(VIEWS[args.view][0]), target=list(VIEWS[args.view][1]), camera_prim_path="/PhotoCamera")
    product = rep.create.render_product("/PhotoCamera", (1280, 720))
    picture = rep.AnnotatorRegistry.get_annotator("rgb")
    picture.attach([product])
    data = np.zeros(0)
    for count in range(400):                                        # at first the picture comes late because the images (textures) are being read
        app.update()
        data = np.asarray(picture.get_data())
        if data.ndim == 3 and count > 120:
            break
    Image.fromarray(data[:, :, :3]).save(args.photo)
    print("Photo saved:", args.photo, flush=True)
timeline.stop()
if args.gui:
    from isaacsim.core.utils.viewports import set_camera_view
    import omni.ui
    from isaacsim.core.utils.extensions import enable_extension
    set_camera_view(eye=list(VIEWS[args.view][0]), target=list(VIEWS[args.view][1]))
    enable_extension("omni.kit.widget.layers")                      # the Layer window. It is not on by default in an Isaac Sim started from a script
    for _ in range(120):
        app.update()
    layers, tree = omni.ui.Workspace.get_window("Layer"), omni.ui.Workspace.get_window("Stage")
    if layers and tree:
        layers.dock_in(tree, omni.ui.DockPosition.SAME)             # docks it as a tab next to the Stage window
    print("\nWindow opened. In the Layer tab next to the Stage window, click a layer's eye icon to turn it on and off. Closing the window ends the script", flush=True)
    while app.is_running():
        app.update()
app.close()
