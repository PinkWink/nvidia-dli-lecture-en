"""Starts Isaac Sim from a Python script, prints the version, then shuts down.

    ~/isaacsim/python.sh 02_launch/hello_isaacsim.py             # no window (headless)
    ~/isaacsim/python.sh 02_launch/hello_isaacsim.py --gui       # open a window and keep it until it is closed

isaac-sim.sh is the launcher that opens the screen (GUI), and python.sh is the Python bundled with Isaac Sim.
A script run with python.sh creates a SimulationApp and starts Isaac Sim directly.
"""
import argparse

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true", help="open a window")
args = parser.parse_args()

# The omni.*, isaacsim.* and pxr modules can be imported only after SimulationApp is created.
app = SimulationApp({"headless": not args.gui})

import omni.kit.app
import omni.usd
from pxr import UsdGeom

stage = omni.usd.get_context().get_stage()
print("Isaac Sim version :", omni.kit.app.get_app().get_app_version(), flush=True)
print("Kit version       :", omni.kit.app.get_app().get_kit_version(), flush=True)
print("Up axis           :", UsdGeom.GetStageUpAxis(stage), flush=True)
print("Length unit       :", UsdGeom.GetStageMetersPerUnit(stage), "m", flush=True)

while args.gui and app.is_running():
    app.update()
app.close()
