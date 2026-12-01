"""Lesson 51: A window that rearranges the cups on the drink stand with buttons. It is an Isaac Sim extension.

    On enable    on_startup   creates the window and adds an item to the Window menu
    On disable   on_shutdown  removes everything it created (otherwise windows and menu items pile up when it is enabled again)

Everything the buttons do runs as a command (omni.kit.commands). Commands can be undone with Ctrl+Z.
"""
import random

import omni.ext
import omni.kit.commands
import omni.kit.menu.utils
import omni.ui as ui
import omni.usd
from omni.kit.menu.utils import MenuItemDescription
from pxr import Gf, Sdf

TITLE = "PinkLAB Cup Tools"                             # the window text is in English. Isaac Sim's default font has no Korean glyphs, so Korean shows as ??
CUPS = "/World/Cups"                                    # where the cups are (the same in the scenes of Lessons 38 · 47 · 50)
HOME = {"cup_pink": (7.50, -1.72), "cup_blue": (7.65, -1.72), "cup_yellow": (7.80, -1.72)}       # home positions (x, y)
FRONT = (7.39, 7.91, -1.75, -1.70)                      # range used for shuffling: x min · max, y min · max. It is the front row the arm can reach (Lesson 48)
GAP = 0.09                                              # keep the cups at least this far apart [m]
COLORS = ["pink", "blue", "yellow"]
INSTANCE = None                                         # the extension while it is enabled (the test script uses it to call the buttons' functions)


def cups(stage):
    """The cup Prims in the scene."""
    scope = stage.GetPrimAtPath(CUPS) if stage else None
    return list(scope.GetChildren()) if scope else []


def move_cup(prim, x, y):
    """Moves a cup to (x, y). The height stays the same. It runs as a command, so it can be undone."""
    place = prim.GetAttribute("xformOp:translate")
    before = place.Get()
    omni.kit.commands.execute("ChangeProperty", prop_path=Sdf.Path(place.GetPath()), value=Gf.Vec3d(x, y, before[2]), prev=before)


class CupToolsExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        global INSTANCE
        INSTANCE = self
        self._window = ui.Window(TITLE, width=320, height=250)
        with self._window.frame:
            with ui.VStack(spacing=6, height=0):
                self._status = ui.Label("", height=44, word_wrap=True)
                with ui.HStack(spacing=6, height=30):
                    ui.Button("Shuffle", clicked_fn=self.shuffle, tooltip="Put the cups anywhere in the front row")       # cups anywhere in the front row of the drink stand
                    ui.Button("Home", clicked_fn=self.go_home)                # back to the home positions
                with ui.HStack(spacing=6, height=30):
                    ui.Label("All cups:", width=70)                         # all cups to this color
                    for color in COLORS:
                        ui.Button(color, clicked_fn=lambda color=color: self.paint(color))
                ui.Button("Person on / off", height=30, clicked_fn=self.toggle_person)        # turn the person next to the drink stand on · off
        self._menu = [MenuItemDescription(name=TITLE, onclick_fn=self.show)]
        omni.kit.menu.utils.add_menu_items(self._menu, "Window")           # so the window can be shown again from the Window menu
        self._seed = 0
        self.report("ready")

    def on_shutdown(self):
        global INSTANCE
        INSTANCE = None
        omni.kit.menu.utils.remove_menu_items(self._menu, "Window")
        self._window.destroy()
        self._window = None

    def show(self):
        self._window.visible = True

    # --- what the buttons do ---------------------------------------------------
    def report(self, what):
        found = cups(omni.usd.get_context().get_stage())
        places = ",  ".join(f"{cup.GetName().replace('cup_', '')} ({cup.GetAttribute('xformOp:translate').Get()[0]:.2f}, {cup.GetAttribute('xformOp:translate').Get()[1]:.2f})" for cup in found)
        self.status = f"{what}\n{places}" if found else f"no cups at {CUPS}: open a scene with cups"
        self._status.text = self.status

    def shuffle(self):
        found = cups(omni.usd.get_context().get_stage())
        self._seed += 1
        rng, spots = random.Random(self._seed), []
        while len(spots) < len(found):
            spot = (rng.uniform(FRONT[0], FRONT[1]), rng.uniform(FRONT[2], FRONT[3]))
            if all((spot[0] - x) ** 2 + (spot[1] - y) ** 2 >= GAP ** 2 for x, y in spots):
                spots.append(spot)
        for cup, (x, y) in zip(found, spots):
            move_cup(cup, x, y)
        self.report(f"shuffled ({self._seed})")

    def go_home(self):
        for cup in cups(omni.usd.get_context().get_stage()):
            if cup.GetName() in HOME:
                move_cup(cup, *HOME[cup.GetName()])
        self.report("home")

    def paint(self, color):
        changed = 0
        for cup in cups(omni.usd.get_context().get_stage()):
            if cup.GetVariantSets().HasVariantSet("color"):                 # only the cups of Lesson 50 have the color Variant
                omni.kit.commands.execute("SelectVariantPrim", prim_path=str(cup.GetPath()), vset_name="color", var_name=color)
                changed += 1
        self.report(f"{changed} cups -> {color}" if changed else "these cups have no color variant")       # the color Variant exists only on the cups of Lesson 50

    def toggle_person(self):
        stage = omni.usd.get_context().get_stage()
        for path in ("/World/Site/Booth/People/staff_5", "/World/Booth/People/staff_5"):      # the scene of Lesson 50, other scenes
            person = stage.GetPrimAtPath(path) if stage else None
            if person:
                omni.kit.commands.execute("ToggleActivePrims", stage_or_context=stage, prim_paths=[path], active=not person.IsActive())
                self.report("person " + ("on" if stage.GetPrimAtPath(path).IsActive() else "off"))
                return
        self.report("no such person in this scene")
