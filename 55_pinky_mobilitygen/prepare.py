"""Lesson 55: Creates the three ingredients for MobilityGen. The city file is made beforehand with the script of Lesson 16.

    ~/isaacsim/python.sh 16_pink_city/pink_city.py --save work/mobilitygen/pink_city.usd      # first: Pink City as USD
    ~/isaacsim/python.sh 55_pinky_mobilitygen/prepare.py

Created (work/mobilitygen/)
    pinky.usda              A file with only the robot. The import of Lesson 11 + the camera of Lesson 12
    map/map.png · map.yaml  Occupancy map of Pink City (ROS format). The colliders at the robot's height (2 ~ 15 cm) seen from above
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
WORK = os.path.join(REPO, "work", "mobilitygen")
CITY = os.path.join(WORK, "pink_city.usd")
CELL, EDGE = 0.02, 1.6                                           # one map cell [m], from the center of the city to the edge of the map [m]
Z_RANGE = (0.02, 0.15)                                           # colliders spanning this height are obstacles [m]

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

import numpy as np
import omni.usd
from PIL import Image
from pxr import Usd, UsdGeom, UsdPhysics

sys.path.insert(0, REPO)
for folder in ("11_pinky_import", "12_pinky_sensors"):
    sys.path.insert(0, os.path.join(REPO, folder))
from common.sim import new_scene, save_stage, set_pose
from import_pinky import DEFAULT_URDF, ROBOT, find_urdf, import_pinky
from pinky_sensors import add_camera

if not os.path.exists(CITY):
    raise SystemExit(f"{CITY} not found: run ~/isaacsim/python.sh 16_pink_city/pink_city.py --save work/mobilitygen/pink_city.usd first")
os.makedirs(os.path.join(WORK, "map"), exist_ok=True)

# 1. A file with only the robot
stage = new_scene()
robot = import_pinky(stage, find_urdf(DEFAULT_URDF))
add_camera(stage)
set_pose(robot, translate=(0.0, 0.0, 0.0))
roots = [str(prim.GetPath())[len(ROBOT) + 1:] for prim in Usd.PrimRange(robot) if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
save_stage(stage, os.path.join(WORK, "pinky_stage.usd"))
with open(os.path.join(WORK, "pinky.usda"), "w") as file:        # a small file that references only the robot (/World/pinky) from the scene file (Lesson 50)
    file.write('#usda 1.0\n(\n    defaultPrim = "pinky"\n    metersPerUnit = 1\n    upAxis = "Z"\n)\n\n'
               f'def Xform "pinky" (\n    prepend references = @./pinky_stage.usd@<{ROBOT}>\n)\n{{\n}}\n')
print(f"Robot: {os.path.join(WORK, 'pinky.usda')}  (articulation root: {roots})", flush=True)

# 2. Occupancy map: the colliders of the city seen from above
context = omni.usd.get_context()
context.open_stage(CITY)
while context.get_stage_loading_status()[2] > 0:
    app.update()
stage = context.get_stage()
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
cells = int(round(2 * EDGE / CELL))
grid = np.full((cells, cells), 255, np.uint8)                    # 255 = free (white), 0 = obstacle (black)
count = 0
for prim in stage.Traverse():
    if not prim.HasAPI(UsdPhysics.CollisionAPI) or prim.GetName() == "GroundPlane":
        continue
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    low, high = box.GetMin(), box.GetMax()
    if box.IsEmpty() or low[2] > Z_RANGE[1] or high[2] < Z_RANGE[0]:
        continue
    c0, c1 = int(np.floor((low[0] + EDGE) / CELL)), int(np.ceil((high[0] + EDGE) / CELL))
    r0, r1 = int(np.floor((EDGE - high[1]) / CELL)), int(np.ceil((EDGE - low[1]) / CELL))       # the first row of the image is the side with the largest y
    grid[max(r0, 0):min(r1, cells), max(c0, 0):min(c1, cells)] = 0
    count += 1
Image.fromarray(grid).save(os.path.join(WORK, "map", "map.png"))
with open(os.path.join(WORK, "map", "map.yaml"), "w") as file:
    file.write(f"image: map.png\nresolution: {CELL}\norigin: [{-EDGE}, {-EDGE}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
print(f"Map: {os.path.join(WORK, 'map', 'map.yaml')}  ({cells} × {cells} cells, {CELL * 100:.0f} cm per cell, {count} colliders counted as obstacles, blocked cells {(grid == 0).mean() * 100:.0f} %)", flush=True)
app.close()
