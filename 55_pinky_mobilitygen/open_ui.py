"""Lesson 55: Opens the MobilityGen window already filled in with Pinky Pro · Pink City. Click Build, then record while driving with W A S D.

    ~/isaacsim/python.sh 55_pinky_mobilitygen/open_ui.py
    ~/isaacsim/python.sh 55_pinky_mobilitygen/open_ui.py --test        # clicks the buttons from code, records 6 seconds and exits (for checking)

What to do in the window
    1. Stage · Occupancy Map · Robot Type (PinkyRobot) · Scenario Type (KeyboardTeleoperationScenario) of the MobilityGen window are filled in
    2. Build → the robot is placed.  Click the viewport once and drive with W A S D
    3. Start Recording → drive → Stop Recording.  Click Reset and the robot is placed at a new position and a new recording starts
Recordings pile up in the same place as with record.py (work/mobilitygen/recordings) and are handled the same way with replay.py · read_data.py.
"""
import argparse
import gc
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.path.join(HERE, "..", "work", "mobilitygen"))
os.environ["MOBILITY_GEN_DATA"] = WORK                             # where the window puts recordings: recordings/ in this folder

parser = argparse.ArgumentParser()
parser.add_argument("--test", action="store_true", help="click the buttons from code, record 6 seconds and exit")
parser.add_argument("--keep", action="store_true", help="do not close the window when --test ends")
parser.add_argument("--scenario", default="KeyboardTeleoperationScenario")
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({"headless": False, "width": 1600, "height": 900})

import omni.usd
from isaacsim.core.utils.extensions import enable_extension
enable_extension("isaacsim.replicator.mobility_gen.examples")
app.update()
sys.path.insert(0, HERE)
import pinky_robot  # noqa: F401  must be registered before the window is created to appear in the Robot Type list

enable_extension("isaacsim.replicator.mobility_gen.ui")
app.update()
import isaacsim.replicator.mobility_gen.ui.extension as window_code
from isaacsim.replicator.mobility_gen.examples.robots import ROBOTS
from isaacsim.replicator.mobility_gen.examples.scenarios import SCENARIOS

# Build in the window makes the copy of the scene with Isaac Sim's save_stage. That turns the image file paths into relative paths,
# and once the copy is moved to the recording folder the images are not found (section 5 of Lesson 55). It is swapped for a save that keeps the paths.
window_code.save_stage = lambda path, **_: omni.usd.get_context().get_stage().GetRootLayer().Export(path)

window = next(item for item in gc.get_objects() if type(item).__name__ == "MobilityGenExtension")      # the object of the open window
window._teleop_window.width, window._teleop_window.height = 640, 340                 # at the initial size (300) the paths look cut off
window.scene_usd_field_string_model.set_value(os.path.join(WORK, "pink_city.usd"))
window.omap_field_string_model.set_value(os.path.join(WORK, "map", "map.yaml"))
window.robot_combo_box.model.get_item_value_model().set_value(list(ROBOTS.names()).index("PinkyRobot"))
window.scenario_combo_box.model.get_item_value_model().set_value(list(SCENARIOS.names()).index(args.scenario))
print("Robots:", ", ".join(ROBOTS.names()), flush=True)
print("Scenarios:", ", ".join(SCENARIOS.names()), flush=True)

if args.test:
    window.build_scenario()                                        # the Build button
    for _ in range(2000):
        app.update()
        if window.scenario is not None and window.step > 0:
            break
    for _ in range(120):
        app.update()
    window.enable_recording()                                      # the Start Recording button
    start = window.recording_time
    keys = window.keyboard.buttons                                 # state of the four keys W A S D. Values are set directly instead of pressing the keyboard
    while window.recording_time - start < 6.0:
        seconds = window.recording_time - start
        keys[0]._value = True                                      # W is held down
        keys[1]._value = 2.0 < seconds < 4.0                       # from 2 to 4 seconds, A as well
        app.update()
    for key in keys:
        key._value = False
    name, steps = window.writer.path, window.step
    window.disable_recording()                                     # the Stop Recording button
    print(f"Recording: {name}  {steps} steps · {steps * pinky_robot.PinkyRobot.physics_dt:.1f} s", flush=True)
if not args.test or args.keep:
    while app.is_running():
        app.update()
app.close()
