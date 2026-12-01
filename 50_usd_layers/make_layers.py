"""Lesson 50: Builds the booth scene as several USD files. The files are joined by references, payloads and sublayers.

    ~/isaacsim/python.sh 38_pl2m_booth/make_booth.py --no-photo          # first: save the booth to work/booth/booth.usd (Lesson 38)
    ~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --save work/pl2m/pl2m_scene.usd --seconds 1     # first: save the robot as USD (Lesson 37)
    ~/isaacsim/python.sh 50_usd_layers/make_layers.py                    # creates four files in work/booth_layers/
    ~/isaacsim/python.sh 50_usd_layers/make_layers.py --show cup.usda    # print the contents of a created file (text USD)

Files created (work/booth_layers/)
    cup.usda          One cup. A component holding shape, physics and a color Variant (pink · blue · yellow)
    layout.usda       Layout: booth · robot (loaded as payloads) + three cups (reference cup.usda, set only color and position)
    rearrange.usda    The alternative: overrides the cups' color and position and the person next to the drink stand. The original files are not touched
    scene.usda        The file you open: stacks the two above as sublayers (rearrange is on top = stronger)
"""
import argparse
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
BOOTH = os.path.join(REPO, "work", "booth", "booth.usd")           # the booth saved by Lesson 38
ROBOT = os.path.join(REPO, "work", "pl2m", "pl2m_scene.usd")       # the scene saved by Lesson 37. Only the robot (/World/pl2m) is taken from it
SPAWN = (5.3, -3.2, 0.05)                                           # where the robot is placed (Lesson 38)
OUT = os.path.join(REPO, "work", "booth_layers")
COLORS = {"pink": (0.87, 0.42, 0.65), "blue": (0.28, 0.39, 0.68), "yellow": (0.95, 0.77, 0.23)}       # colors as seen on screen (same as the cups in Lesson 38)
CUPS = {"cup_pink": ("pink", (7.50, -1.72, 0.795)), "cup_blue": ("blue", (7.65, -1.72, 0.795)), "cup_yellow": ("yellow", (7.80, -1.72, 0.795))}
# The alternative: gather the cups on the right of the drink stand and make the middle cup yellow
MOVED = {"cup_pink": ("pink", (7.74, -1.72, 0.795)), "cup_blue": ("yellow", (7.82, -1.72, 0.795)), "cup_yellow": ("yellow", (7.90, -1.72, 0.795))}
REMOVED = "/World/Site/Booth/People/staff_5"                             # the person model removed in the alternative (the person standing to the right of the drink stand)

parser = argparse.ArgumentParser()
parser.add_argument("--show", metavar="FILE", help="print the contents of that file after creating it")
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdPhysics


def new_stage(name):
    """Creates an empty file in meters with Z up."""
    path = os.path.join(OUT, name)
    if os.path.exists(path):
        os.remove(path)
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    return stage


def make_cup():
    """cup.usda: one cup. Other files reference it."""
    stage = new_stage("cup.usda")
    cup = UsdGeom.Xform.Define(stage, "/Cup")
    stage.SetDefaultPrim(cup.GetPrim())                             # when a reference names no Prim, this Prim is taken
    Usd.ModelAPI(cup.GetPrim()).SetKind(Kind.Tokens.component)      # marks it as a component that is not split further
    UsdPhysics.RigidBodyAPI.Apply(cup.GetPrim())
    UsdPhysics.MassAPI.Apply(cup.GetPrim()).CreateMassAttr(0.2)
    body = UsdGeom.Cylinder.Define(stage, "/Cup/body")
    body.CreateAxisAttr("Z")
    body.CreateRadiusAttr(0.025)
    body.CreateHeightAttr(0.09)
    UsdPhysics.CollisionAPI.Apply(body.GetPrim())
    colors = cup.GetPrim().GetVariantSets().AddVariantSet("color")  # Variant: several looks inside one component. The file that uses it picks one
    for name, color in COLORS.items():
        colors.AddVariant(name)
        colors.SetVariantSelection(name)
        with colors.GetVariantEditContext():                        # what is written inside here shows only when that Variant is selected
            body.CreateDisplayColorAttr([Gf.Vec3f(*[c ** 2.2 for c in color])])              # screen color (sRGB) → the value the renderer uses
    colors.SetVariantSelection("pink")                              # the default when nothing is selected
    stage.Save()


def make_layout():
    """layout.usda: loads and places the booth and the cups. Only 'what goes where' is written here."""
    stage = new_stage("layout.usda")
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    site = UsdGeom.Xform.Define(stage, "/World/Site")                             # the /World of the booth file (booth · lights · ground · materials) comes under here as a whole
    site.GetPrim().GetPayloads().AddPayload(os.path.relpath(BOOTH, OUT))          # payload: like a reference, but it can be left unloaded when opening
    robot = UsdGeom.Xform.Define(stage, "/World/pl2m")
    robot.GetPrim().GetPayloads().AddPayload(os.path.relpath(ROBOT, OUT), "/World/pl2m")     # a part of a file can be taken too: point at a Prim inside that file
    robot.GetPrim().CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3, custom=False).Set(Gf.Vec3d(*SPAWN))   # overrides a value already in the robot file
    UsdGeom.Scope.Define(stage, "/World/Cups")
    for name, (color, position) in CUPS.items():
        cup = UsdGeom.Xform.Define(stage, f"/World/Cups/{name}")
        cup.GetPrim().GetReferences().AddReference("./cup.usda")                  # reference: brings a Prim of another file to this place
        cup.GetPrim().GetVariantSets().GetVariantSet("color").SetVariantSelection(color)
        cup.AddTranslateOp().Set(Gf.Vec3d(*position))
    stage.Save()


def make_rearrange():
    """rearrange.usda: writes only what is overridden (over). Take this file out and the original layout comes back."""
    stage = new_stage("rearrange.usda")
    for name, (color, position) in MOVED.items():
        cup = stage.OverridePrim(f"/World/Cups/{name}")                           # over: creates nothing new, overrides values of an existing Prim
        cup.GetVariantSets().GetVariantSet("color").SetVariantSelection(color)
        cup.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3, custom=False).Set(Gf.Vec3d(*position))
    stage.OverridePrim(REMOVED).SetActive(False)                                  # turns it off without deleting it
    stage.Save()


def make_scene():
    """scene.usda: stacks two sublayers. The one written first is on top (stronger)."""
    stage = new_stage("scene.usda")
    stage.GetRootLayer().subLayerPaths = ["./rearrange.usda", "./layout.usda"]
    stage.GetRootLayer().defaultPrim = "World"
    stage.Save()


for needed, command in ((BOOTH, "38_pl2m_booth/make_booth.py --no-photo"), (ROBOT, "37_pl2m_import/import_pl2m.py --save work/pl2m/pl2m_scene.usd --seconds 1")):
    if not os.path.exists(needed):
        raise SystemExit(f"{needed} not found: run ~/isaacsim/python.sh {command} first")
os.makedirs(OUT, exist_ok=True)
for make in (make_cup, make_layout, make_rearrange, make_scene):
    make()
print(f"Created in: {OUT}", flush=True)
for name in ("cup.usda", "layout.usda", "rearrange.usda", "scene.usda"):
    print(f"  {name:<20}{os.path.getsize(os.path.join(OUT, name)):>10} bytes", flush=True)
for label, path in (("(loaded booth)", BOOTH), ("(loaded robot)", ROBOT)):
    print(f"  {label:<20}{os.path.getsize(path):>10} bytes  {os.path.relpath(path, OUT)}", flush=True)
if args.show:
    print(f"\n--- {args.show}\n" + open(os.path.join(OUT, args.show)).read(), flush=True)
app.close()
