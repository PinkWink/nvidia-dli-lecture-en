"""Lesson 51: Opens the original layout of Lesson 50 (layout.usda) in a window and enables the extension in this folder (pinklab.cup_tools).

    ~/isaacsim/python.sh 51_extension/open_with_extension.py                 # open in a window. "PinkLAB Cup Tools" appears in the Window menu
    ~/isaacsim/python.sh 51_extension/open_with_extension.py --test          # without a window: calls what the buttons do in turn and prints the results

To enable it when starting Isaac Sim the usual way:
    ~/isaacsim/isaac-sim.sh --ext-folder ~/nvidia-dli-lecture/51_extension/exts --enable pinklab.cup_tools
"""
import argparse
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.abspath(os.path.join(HERE, "..", "work", "booth_layers", "layout.usda"))      # the original layout made by Lesson 50 (without the overriding file stacked)
NAME = "pinklab.cup_tools"

parser = argparse.ArgumentParser()
parser.add_argument("--test", action="store_true", help="without a window, call what the buttons do in turn")
parser.add_argument("--file", default=SCENE, help="scene to open")
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({"headless": args.test})

import omni.kit.app
import omni.kit.undo
import omni.usd
from isaacsim.core.utils.viewports import set_camera_view

context = omni.usd.get_context()
context.open_stage(args.file)
while context.get_stage_loading_status()[2] > 0:
    app.update()

manager = omni.kit.app.get_app().get_extension_manager()
manager.add_path(os.path.join(HERE, "exts"))                       # adds one more folder to search for extensions
manager.set_extension_enabled_immediate(NAME, True)                # enable → on_startup is called
print(f"Extension {NAME}: {'enabled' if manager.is_extension_enabled(NAME) else 'not enabled'}", flush=True)

def menu_count():
    """How many items of this extension are in the Window menu."""
    import omni.kit.menu.utils
    return sum(item.name == "PinkLAB Cup Tools" for item in omni.kit.menu.utils.get_merged_menus()["Window"]["items"])


if args.test:
    import sys
    print(f"Items in the Window menu: {menu_count()}", flush=True)
    tools = sys.modules[NAME].extension.INSTANCE                   # the enabled extension. Calls the functions the buttons call, as they are
    for label, press in (("Shuffle", tools.shuffle), ("blue", lambda: tools.paint("blue")), ("Person on / off", tools.toggle_person), ("Home", tools.go_home)):
        press()
        print(f"[{label}] " + tools.status.replace("\n", "  →  "), flush=True)
    for _ in range(3):
        omni.kit.undo.undo()                                       # Ctrl+Z three times: undoes "Home" moving the three cups
    tools.report("undo x 3")
    print("[Ctrl+Z × 3] " + tools.status.replace("\n", "  →  "), flush=True)
else:
    set_camera_view(eye=[7.95, -4.05, 2.05], target=[7.80, -1.70, 0.80])
    while app.is_running():
        app.update()
manager.set_extension_enabled_immediate(NAME, False)               # disable → on_shutdown is called
if args.test:
    for _ in range(10):
        app.update()
    print(f"Items in the Window menu after disabling: {menu_count()}", flush=True)
app.close()
