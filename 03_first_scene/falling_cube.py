"""Builds in code the "falling cube" scene that Lesson 3 made with the mouse.

    ~/isaacsim/python.sh 03_first_scene/falling_cube.py                    # complete scene: stops on the ground
    ~/isaacsim/python.sh 03_first_scene/falling_cube.py --no-rigid-body    # not a rigid body: does not fall
    ~/isaacsim/python.sh 03_first_scene/falling_cube.py --no-ground        # no ground: falls forever
    ~/isaacsim/python.sh 03_first_scene/falling_cube.py --gravity-up       # gravity points up: rises
    ~/isaacsim/python.sh 03_first_scene/falling_cube.py --gui              # watch in a window
    ~/isaacsim/python.sh 03_first_scene/falling_cube.py --save work/falling_cube.usd

Each GUI action matches one block of code below.
    Create > Mesh > Cube                               → UsdGeom.Cube
    Create > Physics > Physics Scene                   → UsdPhysics.Scene
    Add > Physics > Rigid Body with Colliders Preset   → UsdPhysics.RigidBodyAPI + CollisionAPI
    Create > Physics > Ground Plane                    → UsdGeom.Plane + CollisionAPI
"""
import argparse
import os
import time

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--no-rigid-body", action="store_true", help="do not give the cube a rigid body or collider")
parser.add_argument("--no-ground", action="store_true", help="do not create the ground")
parser.add_argument("--gravity-up", action="store_true", help="point gravity along +Z")
parser.add_argument("--height", type=float, default=1.0, help="initial height of the cube center [m]")
parser.add_argument("--seconds", type=float, default=2.0, help="time to simulate [s]")
parser.add_argument("--gui", action="store_true", help="open a window (stays open after the run until you close it)")
parser.add_argument("--save", metavar="USD", help="save the scene to this path before Play")
args = parser.parse_args()

app = SimulationApp({"headless": not args.gui})

import omni.physx
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics

PRINT_EVERY = 0.25   # interval for printing the cube height [s]

# ── New scene: units are meters, up is Z ───────────────────────────
omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
world = UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(world.GetPrim())
UsdLux.DistantLight.Define(stage, "/World/Light").CreateIntensityAttr(1000.0)

# ── Cube: 1 m per side. So far it is only a visible shape ──────────
cube = UsdGeom.Cube.Define(stage, "/World/Cube")
cube.CreateSizeAttr(1.0)
translate = cube.AddTranslateOp()
translate.Set(Gf.Vec3d(0.0, 0.0, args.height))

# ── Physics scene: gravity ─────────────────────────────────────────
scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, 1.0 if args.gravity_up else -1.0))
scene.CreateGravityMagnitudeAttr(9.81)

# ── Rigid body (moves under forces) + collider (collides) ──────────
if not args.no_rigid_body:
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

# ── Ground: the collision surface is an infinite plane ─────────────
if not args.no_ground:
    ground = UsdGeom.Plane.Define(stage, "/World/GroundPlane")
    ground.CreateAxisAttr(UsdGeom.Tokens.z)
    ground.CreatePurposeAttr(UsdGeom.Tokens.guide)   # for collision only, so it is not rendered
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    if args.gui:                                     # visible slab (unrelated to collision)
        slab = UsdGeom.Cube.Define(stage, "/World/GroundVisual")
        slab.CreateSizeAttr(1.0)
        slab.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.005))
        slab.AddScaleOp().Set(Gf.Vec3f(25.0, 25.0, 0.01))
        slab.CreateDisplayColorAttr([Gf.Vec3f(0.5, 0.5, 0.5)])

if args.save:
    path = os.path.abspath(os.path.expanduser(args.save))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    stage.GetRootLayer().Export(path)
    print("Scene saved:", path, flush=True)

for _ in range(10):
    app.update()

# ── Play: count time on every physics step (1/60 s) and read the cube height every 0.25 s ──
sim_time = 0.0


def on_physics_step(dt):
    global sim_time
    sim_time += dt


def cube_z():
    """Height of the cube center in world coordinates."""
    return omni.usd.get_world_transform_matrix(cube.GetPrim()).ExtractTranslation()[2]


physics_sub = omni.physx.get_physx_interface().subscribe_physics_step_events(on_physics_step)
timeline = omni.timeline.get_timeline_interface()
warmup_end = time.time() + float(os.environ.get("SIM_WARMUP", "0"))   # wait until the window is fully drawn, then Play (for recording)
while time.time() < warmup_end:
    app.update()
timeline.play()

print(f"{'time[s]':>8} {'cube z[m]':>14}", flush=True)
print(f"{sim_time:8.2f} {cube_z():14.3f}", flush=True)
next_print = PRINT_EVERY
while sim_time < args.seconds - 1e-6:
    app.update()                      # one screen frame. The physics steps advance inside it
    if sim_time >= next_print - 1e-6:
        print(f"{sim_time:8.2f} {cube_z():14.3f}", flush=True)
        next_print += PRINT_EVERY

z = cube_z()
if abs(z - args.height) < 1e-3:
    print("Result: the cube did not move.", flush=True)
elif abs(z - 0.5) < 0.01 and not args.no_ground:
    print("Result: the cube stopped on the ground (center height 0.5 m for a 1 m cube).", flush=True)
elif z < 0:
    print("Result: there is no ground, so the cube keeps falling.", flush=True)
elif z > args.height:
    print("Result: gravity points up, so the cube keeps rising.", flush=True)
else:
    print("Result: the cube is still falling. Try a larger --seconds.", flush=True)

while args.gui and app.is_running():
    app.update()
physics_sub = None
timeline.stop()
app.close()
