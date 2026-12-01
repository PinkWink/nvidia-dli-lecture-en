"""Install check: starts Isaac Sim without a window, drops a cube for 0.5 s, then shuts down.

verify_install.sh runs this. To run it yourself:
    ~/isaacsim/python.sh 01_install/verify_install.py
"""
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.kit.app
import omni.timeline
import omni.usd
from pxr import UsdGeom, UsdPhysics

print("VERIFY version", omni.kit.app.get_app().get_app_version(), flush=True)

# Place a cube at a height of 5 m and run physics for 0.5 s. If it falls, the physics engine (including the GPU) works.
stage = omni.usd.get_context().get_stage()
UsdPhysics.Scene.Define(stage, "/PhysicsScene")
cube = UsdGeom.Cube.Define(stage, "/Cube")
move = cube.AddTranslateOp()
move.Set((0.0, 0.0, 5.0))
UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

timeline = omni.timeline.get_timeline_interface()
timeline.play()
while timeline.get_current_time() < 0.5:
    app.update()
z = omni.usd.get_world_transform_matrix(cube.GetPrim()).ExtractTranslation()[2]
timeline.stop()
print(f"VERIFY height {z:.2f}", flush=True)
app.close()
