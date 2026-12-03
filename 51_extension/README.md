# 51. Building an Extension: A Window That Rearranges the Cups with Buttons — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [50. A USD Scene in Several Files](../50_usd_layers/README.md).

| File |
|---|
| [open_with_extension.py](open_with_extension.py) |
| [exts/pinklab.cup_tools/config/extension.toml](exts/pinklab.cup_tools/config/extension.toml) |
| [exts/pinklab.cup_tools/pinklab/cup_tools/extension.py](exts/pinklab.cup_tools/pinklab/cup_tools/extension.py) |

## 1. Adding Your Own Window to Isaac Sim

### The result of this lesson

- The small window inside Isaac Sim is what this lesson builds. Click a button and the cups are shuffled, the color changes, or the person next to the drink stand is turned off.
- So far this kind of thing was done with a script option (`--shuffle 3`). As a window, it can be done many times while Isaac Sim stays open.

### Extensions

| | Script (so far) | Extension |
|---|---|---|
| Running | Once, while starting Isaac Sim | Enabled and disabled inside Isaac Sim |
| Lifetime | Until the script ends | While it is enabled |
| Where it is used | That one script | In any scene |

- Isaac Sim itself is a bundle of extensions. The Stage window, the URDF Importer and the ROS 2 bridge are all extensions. The Layer window of Lesson 50 was also shown by enabling an extension.
- One extension is one folder. It holds a name tag file and a Python module.

### In the NVIDIA course

| | NVIDIA course | This lesson |
|---|---|---|
| How it is built | Get a skeleton from the Kit App Template and build it | Write four files by hand |
| The app it runs in | A separately built Kit app | Isaac Sim as it is |
| What is built | Buttons that place shapes and assets | Buttons that handle the cups of Lesson 50 |

- Getting a skeleton and building it is the way to make a whole new app. Adding one window to an existing Isaac Sim takes just one folder.

### What we build

```text
51_extension/
├── open_with_extension.py                  opens the scene of Lesson 50 and enables the extension
└── exts/
    └── pinklab.cup_tools/                  one extension = one folder
        ├── config/extension.toml           name tag: name · version · what it needs · Python module
        └── pinklab/cup_tools/
            ├── __init__.py
            └── extension.py                what it does on enable · on disable, what the buttons do
```

- The folder name `pinklab.cup_tools` is the name of the extension. It is kept the same as the name of the Python module.

## 2. Enabling It

### Terminal: setup

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 50_usd_layers/make_layers.py
```

- This uses the original layout of Lesson 50 (`work/booth_layers/layout.usda`). If you followed Lesson 50, it already exists.

### Terminal: opening the scene and enabling the extension

```bash
~/isaacsim/python.sh 51_extension/open_with_extension.py
```

```text
Extension pinklab.cup_tools: enabled
```

- The `PinkLAB Cup Tools` window appears. The top line is what was just done, and below it are the positions of the three cups. The picture was taken after moving the window to the top left.
- A `PinkLAB Cup Tools` item appears in the Window menu. Use it to show the window again after closing it.

### Code: the two lines that enable the extension

```python
manager = omni.kit.app.get_app().get_extension_manager()
manager.add_path(os.path.join(HERE, "exts"))                       # adds one more folder to search for extensions
manager.set_extension_enabled_immediate(NAME, True)                # enable → on_startup is called
```

- Isaac Sim looks for extensions in a fixed set of folders. Add your folder to that list, then enable the extension by name.

### When starting Isaac Sim the usual way

```bash
~/isaacsim/isaac-sim.sh --ext-folder ~/nvidia-dli-lecture/51_extension/exts --enable pinklab.cup_tools
```

```text
[3.177s] [ext: pinklab.cup_tools-0.1.0] startup
```

- When starting Isaac Sim without a script, the two options do the same thing. If the line above appears in the terminal, the extension is enabled.
- In an empty scene the window shows `no cups at /World/Cups`. Use the buttons after opening a scene with cups. In an app started this way, only the window appearing was checked.

## 3. The Name Tag: extension.toml

### File

```text
[package]
version = "0.1.0"
title = "PinkLAB Cup Tools"

[dependencies]
"omni.ui" = {}                # windows and buttons
"omni.usd" = {}               # the open scene
"omni.kit.commands" = {}      # commands that can be undone
"omni.kit.menu.utils" = {}    # adding items to the top menu
"omni.kit.property.usd" = {}  # where the command that selects a Variant (SelectVariantPrim) lives

[[python.module]]
name = "pinklab.cup_tools"    # the Python module to load: pinklab/cup_tools/ in the same folder
```

- `[dependencies]` lists the other extensions this extension uses. Isaac Sim enables those first, then this one.
- `[[python.module]]` is the Python module to load. Inside that module, the class that inherits from `omni.ext.IExt` is found and used.

## 4. On Enable and On Disable

### Code: on_startup

```python
class CupToolsExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self._window = ui.Window(TITLE, width=320, height=250)
        with self._window.frame:
            with ui.VStack(spacing=6, height=0):
                self._status = ui.Label("", height=44, word_wrap=True)
                with ui.HStack(spacing=6, height=30):
                    ui.Button("Shuffle", clicked_fn=self.shuffle, tooltip="Put the cups anywhere in the front row")
                    ui.Button("Home", clicked_fn=self.go_home)
        ...
        self._menu = [MenuItemDescription(name=TITLE, onclick_fn=self.show)]
        omni.kit.menu.utils.add_menu_items(self._menu, "Window")
```

- `on_startup` is called once when the extension is enabled. The window is created and the menu item is added here.
- `ui.VStack` lays things out top to bottom and `ui.HStack` side by side. What is written inside the `with` goes inside it.
- The `clicked_fn` of a button is the function to call when it is clicked.

### Code: on_shutdown

```python
def on_shutdown(self):
    omni.kit.menu.utils.remove_menu_items(self._menu, "Window")
    self._window.destroy()
    self._window = None
```

- It is called when the extension is disabled. Everything created on enable is removed, without exception.

### If it is not cleaned up

| | Items left in the Window menu after disabling |
|---|---|
| Removed in `on_shutdown` | 0 |
| Not removed | 1 |

- An extension that did not clean up left its item in the menu even after it was disabled. The item points to an extension that is no longer there.
- An extension is enabled and disabled many times while Isaac Sim is running. Whoever creates something has to remove it.

### Window text in English

- At first the buttons had Korean text. In the window it showed as `??`, because the default font of Isaac Sim has no Korean glyphs.
- So the text shown in the window is in English, and the explanations are in the comments of the code.

## 5. What the Buttons Do: Commands

### Code: moving a cup

```python
def move_cup(prim, x, y):
    place = prim.GetAttribute("xformOp:translate")
    before = place.Get()
    omni.kit.commands.execute("ChangeProperty", prop_path=Sdf.Path(place.GetPath()),
                              value=Gf.Vec3d(x, y, before[2]), prev=before)
```

- The value is not written directly (`place.Set(...)`) but run as a command. A command remembers what was changed to what, so it can be undone.
- Almost everything done by hand in the Isaac Sim windows also runs as a command. When a button uses the same command, it is handled exactly like something done by hand.

### The three commands used

| Button | Command | What it does |
|---|---|---|
| Shuffle · Home | `ChangeProperty` | Changes the value of one attribute (the position of a cup) |
| pink · blue · yellow | `SelectVariantPrim` | Selects a Variant (the color of Lesson 50) |
| Person on / off | `ToggleActivePrims` | Turns a Prim on and off |

- Isaac Sim 5.1 has 438 commands registered (`omni.kit.commands.get_commands()`).
- `SelectVariantPrim` is in the `omni.kit.property.usd` extension. That is why it is listed in `[dependencies]` of the name tag.

### Terminal: testing without a window

```bash
~/isaacsim/python.sh 51_extension/open_with_extension.py --test
```

```text
Extension pinklab.cup_tools: enabled
Items in the Window menu: 1
[Shuffle] shuffled (1)  →  pink (7.46, -1.71),  blue (7.79, -1.74),  yellow (7.65, -1.73)
[blue] 3 cups -> blue  →  pink (7.46, -1.71),  blue (7.79, -1.74),  yellow (7.65, -1.73)
[Person on / off] person off  →  pink (7.46, -1.71),  blue (7.79, -1.74),  yellow (7.65, -1.73)
[Home] home  →  pink (7.50, -1.72),  blue (7.65, -1.72),  yellow (7.80, -1.72)
[Ctrl+Z × 3] undo x 3  →  pink (7.46, -1.71),  blue (7.79, -1.74),  yellow (7.65, -1.73)
Items in the Window menu after disabling: 0
```

- The functions the buttons call are called one after another. The behavior of the buttons can be checked without opening a window.
- The second line from the end is the undo. `Home` moved the three cups, and undoing three times brought them back to the shuffled positions. In the window this is pressing Ctrl+Z three times.

### Code: shuffling

```python
rng, spots = random.Random(self._seed), []
while len(spots) < len(found):
    spot = (rng.uniform(FRONT[0], FRONT[1]), rng.uniform(FRONT[2], FRONT[3]))
    if all((spot[0] - x) ** 2 + (spot[1] - y) ** 2 >= GAP ** 2 for x, y in spots):
        spots.append(spot)
for cup, (x, y) in zip(found, spots):
    move_cup(cup, x, y)
```

- It is the same rule as `--shuffle --front` in Lesson 47. It picks positions in the front row of the drink stand that are more than 9 cm apart.
- The cups are under `/World/Cups`. The scenes of Lessons 38 · 47 · 50 all use the same path, so the cups can be shuffled in any of them.

## 6. Editing and Reloading

### After editing the file

| What was done | Code that was loaded |
|---|---|
| Edited and saved `extension.py` | Still the old one |
| Disabled and enabled the extension | The new one |

- One value in `extension.py` (`GAP`) was edited and saved, and after waiting 2 seconds nothing had changed. Disabling and enabling the extension loaded the new value.
- This was seen with Isaac Sim 5.1 on the lesson PC. Whether started from the script or with `isaac-sim.sh`, saving alone did not reload the code.

### How to disable and enable

- In code: `set_extension_enabled_immediate(name, False)` followed by `True`. This is also the function `open_with_extension.py` uses to disable the extension when it ends. The table above was measured this way.
- In the window: in the list under Window > Extensions, switch the extension off and on. In this lesson it was only tried in code.

## 7. Things to Try

### Change it yourself

- Widen `FRONT` to the whole drink stand (`7.39, 7.91, -1.76, -1.44`) and shuffle.
- Add one more button that puts the cups in one row, 5 cm apart.
- Delete the `remove_menu_items` line in `on_shutdown`, disable the extension and look at the Window menu.
- In the scene of Lesson 47 (`pl2m_vision.py --gui`), add the two `manager.add_path` lines and enable this extension.

## 8. Summary

### What to remember

- An extension is one folder. It consists of a name tag (`extension.toml`) and a Python module.
- `on_startup` is called on enable and `on_shutdown` on disable. The window and menu item you created are removed on disable.
- What the buttons do runs as commands. Only then can it be undone with Ctrl+Z.
- The window text is in English. Korean shows as `??`.
- The buttons' functions can be called without a window. That is how they are tested.

### Limits

- In the video the buttons were clicked with the mouse (Shuffle twice, the three colors, Person on / off twice, Home) and Ctrl+Z was pressed three times; all of them worked. The label in the window is not refreshed by Ctrl+Z, so after undoing it still shows the text of the last button. The test and the screen captures in this sheet were made by calling the functions the buttons call directly.
- Adding a Korean font to show Korean in the window was not done.
- A setting that reloads the code automatically when the file is saved was not looked for.
- Building a whole app with the Kit App Template was not covered.
