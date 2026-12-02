# 50. A USD Scene in Several Files: References · Payloads · Variants · Layers — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [49. Running the Model Faster with TensorRT](../49_tensorrt/README.md).

| File |
|---|
| [make_layers.py](make_layers.py) |
| [show_layers.py](show_layers.py) |

## 1. A Scene Is Not One File

### The result of this lesson

- A scene with the booth, the robot and the cups. The file you open is a single 156-byte `scene.usda`, but the actual content is spread over five other files.
- This lesson creates those files and looks at how the scene changes when one file is muted or switched.

### The way so far

| | So far (Lessons 38 to 49) | This lesson |
|---|---|---|
| Building the scene | Python creates the Prims one by one on every run | Saved USD files are loaded and combined |
| Three cups | The same code runs three times | One cup file is referenced three times |
| Trying another layout | Edit the code or pass an option | Stack a file on top that holds only what is overridden |
| Undoing | Revert the code | Mute that file |

- Building in code was good for learning, because everything that is created and how is visible. For several people editing one scene in parts, splitting it into files is the right way.
- USD is a format made to be used that way from the start. There are four ways to join files, and this lesson uses all four.

### Six files

| Way of joining | Meaning | In this lesson |
|---|---|---|
| Sublayer | Stacks whole files on top of each other. The upper one wins | `scene.usda` stacks two files |
| Reference | Brings a Prim of another file to this place | The cups |
| Payload | Like a reference, but loading can be deferred | The booth, the robot |
| Variant | Picks one of several looks stored inside one Prim | The color of the cups |

- The two gray boxes are files already made in earlier lessons. The other four are made in this lesson.

### What we build

| File | What it does |
|---|---|
| `make_layers.py` | Creates the four files |
| `show_layers.py` | Opens the combined scene and shows which file each value came from. Mutes layers and switches Variants |

## 2. Creating the Files

### Terminal: the two ingredients

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 38_pl2m_booth/make_booth.py --no-photo
~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --save work/pl2m/pl2m_scene.usd --seconds 1
```

- This is the save feature the scripts of Lessons 38 and 37 already have. The booth is saved as `work/booth/booth.usd` and the robot as `work/pl2m/pl2m_scene.usd`.

### Terminal: the four files

```bash
~/isaacsim/python.sh 50_usd_layers/make_layers.py
```

```text
Created in: /home/user/nvidia-dli-lecture/work/booth_layers
  cup.usda                  1038 bytes
  layout.usda               1319 bytes
  rearrange.usda             935 bytes
  scene.usda                 156 bytes
  (loaded booth)           62212 bytes  ../booth/booth.usd
  (loaded robot)       112418456 bytes  ../pl2m/pl2m_scene.usd
```

- The four new files add up to 3.4 KB. They are text USD (`.usda`), so you can open and read them in an editor.
- Add `--show cup.usda` to print the contents of that file.

## 3. The Cup: Reference and Variant

### File: cup.usda

```text
def Xform "Cup" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    kind = "component"
    variants = {
        string color = "pink"
    }
    prepend variantSets = "color"
)
{
    float physics:mass = 0.2

    def Cylinder "body" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {
        uniform token axis = "Z"
        double height = 0.09
        double radius = 0.025
    }
    variantSet "color" = {
        "blue" {
            over "body"
            {
                color3f[] primvars:displayColor = [(0.06077818, 0.12599176, 0.42807475)]
            }
        }
        ...
```

- Everything about one cup is in this file: the shape (a cylinder), the physics (rigid body · mass 0.2 kg · collider) and the color.
- `variantSet "color"` holds three colors. Only one of them is shown. If none is picked, it is `pink`.
- `over` means "override values of a Prim that already exists". `def` creates something new and `over` modifies.

### Code: creating the Variant

```python
colors = cup.GetPrim().GetVariantSets().AddVariantSet("color")
for name, color in COLORS.items():
    colors.AddVariant(name)
    colors.SetVariantSelection(name)
    with colors.GetVariantEditContext():                        # what is written inside here shows only when that Variant is selected
        body.CreateDisplayColorAttr([Gf.Vec3f(*[c ** 2.2 for c in color])])
colors.SetVariantSelection("pink")
```

- Select a Variant and write a value inside `GetVariantEditContext`, and that value goes into that Variant.
- Raising the color to the power 2.2 is the same as in Lesson 38. It converts the color seen on screen to the value the renderer uses.

### File: the cups in layout.usda

```text
def Xform "cup_blue" (
    prepend references = @./cup.usda@
    variants = {
        string color = "blue"
    }
)
{
    double3 xformOp:translate = (7.65, -1.72, 0.795)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
```

- The file that uses the cup writes only three things: which file to bring in (`references`), which color to pick (`variants`) and where to put it (`translate`).
- To change the radius or the mass of the cup, edit only `cup.usda`. All three cups change together.

### Terminal: switching the color

```bash
~/isaacsim/python.sh 50_usd_layers/show_layers.py --mute rearrange.usda --color cup_blue=pink cup_yellow=pink --photo variant.png
```

```text
Variant switched: cup_blue=pink, cup_yellow=pink  (only in the open scene. Unless you save, the file stays the same)
  cup_pink    color pink    position (7.50, -1.72, 0.795)   position written in: layout.usda
  cup_blue    color pink    position (7.65, -1.72, 0.795)   position written in: layout.usda
  cup_yellow  color pink    position (7.80, -1.72, 0.795)   position written in: layout.usda
```

- `--mute rearrange.usda` mutes the overriding file of section 4. It is added here to look only at the color, in the original layout.
- Switching the color needs no new material and no new file. It picks another of the looks already stored inside the cup.

## 4. The Overriding File: Sublayers

### File: rearrange.usda

```text
over "World"
{
    over "Cups"
    {
        over "cup_blue" (
            variants = {
                string color = "yellow"
            }
        )
        {
            double3 xformOp:translate = (7.82, -1.72, 0.795)
        }
        ...
    }

    over "Site"
    {
        over "Booth"
        {
            over "People"
            {
                over "staff_5" (
                    active = false
                )
```

- This file holds the alternative. It gathers the cups on the right of the drink stand, makes the middle cup yellow and removes the person next to the drink stand. Everything is `over`, so nothing new is created.
- `active = false` turns something off without deleting it. A Prim that is off is treated as if it were not in the scene.
- This person model is the one that kept the robot from stepping aside to the right in Lesson 48.

### File: scene.usda

```text
#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    subLayers = [
        @./rearrange.usda@,
        @./layout.usda@
    ]
    upAxis = "Z"
)
```

- This file has no Prim at all. It only says that two files are stacked. The one written first is on top.
- When two files write the same value, the upper one is shown.

### Terminal: opening the scene

```bash
~/isaacsim/python.sh 50_usd_layers/show_layers.py
```

```text
Opened: scene.usda  (0.19 s)
Layers (strongest first): scene.usda > rearrange.usda > layout.usda
Prims: 770
  cup_pink    color pink    position (7.74, -1.72, 0.795)   position written in: rearrange.usda > layout.usda
  cup_blue    color yellow  position (7.82, -1.72, 0.795)   position written in: rearrange.usda > layout.usda
  cup_yellow  color yellow  position (7.90, -1.72, 0.795)   position written in: rearrange.usda > layout.usda
  Person next to the drink stand (staff_5): off (active = false)
```

- Two files write the position of each cup. The first one (`rearrange.usda`) wins, so its value is shown.
- The original value written in `layout.usda` is not erased. It is still there underneath.

### Terminal: muting the overriding file

```bash
~/isaacsim/python.sh 50_usd_layers/show_layers.py --mute rearrange.usda
```

```text
Muted layers: rearrange.usda
  cup_pink    color pink    position (7.50, -1.72, 0.795)   position written in: layout.usda
  cup_blue    color blue    position (7.65, -1.72, 0.795)   position written in: layout.usda
  cup_yellow  color yellow  position (7.80, -1.72, 0.795)   position written in: layout.usda
  Person next to the drink stand (staff_5): present
```

- Muting brings back the original layout. The file stays as it is and is treated as absent in this scene only.
- You can prepare several alternatives and turn them on one at a time to compare. Not a single character of the original changes.

### Code: where a value came from

```python
place = cup.GetAttribute("xformOp:translate")
opinions = " > ".join(short(spec.layer) for spec in place.GetPropertyStack(Usd.TimeCode.Default()))
```

- `GetPropertyStack` returns the files that wrote the value, strongest first. The first one is the file that gave the value shown now.
- It is the first thing to look at when a value is not what you expect. It shows at once whether another file is overriding it from above.

## 5. The Booth and the Robot: Payloads

### File: the booth and the robot in layout.usda

```text
def Xform "Site" (
    prepend payload = @../booth/booth.usd@
)
{
}

def Xform "pl2m" (
    prepend payload = @../pl2m/pl2m_scene.usd@</World/pl2m>
)
{
    double3 xformOp:translate = (5.3, -3.2, 0.05)
}
```

- The booth file comes under `/World/Site` as a whole. The lights, the ground and the materials come with it.
- From the robot file only `</World/pl2m>` is taken. The ground and the lights in that file are not brought in.
- The position of the robot is overridden here. The position written in the robot file is ignored.

### Terminal: opening without loading

```bash
~/isaacsim/python.sh 50_usd_layers/show_layers.py --no-payload
```

```text
Opened: scene.usda  (0.09 s)
Prims: 19 (payloads not loaded)
  cup_pink    color pink    position (7.74, -1.72, 0.795)   position written in: rearrange.usda > layout.usda
```

| | Payloads loaded | Not loaded |
|---|---|---|
| Prims | 770 | 19 |
| Time to open | 0.19 s | 0.09 s |

- For something attached as a payload, you can choose whether to load it when opening. The cups, attached as references, are always loaded.
- Even without loading, the position and color of the cups can be read and edited. When you only adjust the layout, there is no need to wait for the booth and the robot.
- The time to open was short in both cases. Even the 112 MB robot file takes 0.1 s to open, because USD reads large arrays only when they are used. The time until the picture is drawn was not measured.

### A failure seen while fixing

| | First version | Fixed version |
|---|---|---|
| Where the booth payload is attached | `/World` | `/World/Site` |
| Opening without loading | Even the cups are not visible | The cups are visible |

- At first the booth file was attached directly to `/World`. Then turning the payloads off made even the cups under `/World` disappear.
- For a Prim whose payload is not loaded, everything under it is treated as not loaded. What is deferred has to be attached to a Prim set apart for it.

## 6. In the Isaac Sim Window

### Terminal: opening in a window

```bash
~/isaacsim/python.sh 50_usd_layers/show_layers.py --gui
```

- The Stage window shows the combined result. It appears as one tree, no matter which file each part came from.
- A Prim brought in from another file has an orange arrow on its icon. `Site`, `pl2m` and the three cups do.

### The Layer window

- This is the Layer tab next to the Stage window. It shows `rearrange.usda` and `layout.usda` in stacking order.
- Click the eye icon to the right of a file name and that layer is muted. It is the same as `--mute` in section 4.
- In an Isaac Sim started from a script, this window is not on by default. `show_layers.py --gui` enables `omni.kit.widget.layers` to show it.

## 7. Physics Works As Is

### Terminal: running for 3 seconds

```bash
~/isaacsim/python.sh 50_usd_layers/show_layers.py --play 3
```

```text
Cup heights after 3 s: cup_pink 0.795 m,  cup_blue 0.795 m,  cup_yellow 0.795 m
```

- The cups stay standing on the drink stand. The rigid bodies and colliders of the referenced cups and the collider of the drink stand from the payload work together in one scene.
- The robot in this scene is exactly as imported in Lesson 37. The drive values and friction of Lessons 39 · 40 are set in code, so they are not in this file.

## 8. Things to Try

### Change it yourself

- Open `work/booth_layers/rearrange.usda` in an editor, change the position of a cup and open the scene again.
- Copy `rearrange.usda` to make another alternative and add it at the top of `subLayers` in `scene.usda`.
- Change `radius` in `cup.usda` to 0.035 and see all three cups get thicker together.
- Add one more color to `COLORS` in `make_layers.py` and pick it with `--color cup_pink=that name`.

## 9. Summary

### What to remember

- A USD scene is the result of combining several files. The ways to join them are sublayers, references, payloads and Variants.
- Reference something that is used several times. Edit the one component file and every place that uses it changes.
- Try changes by stacking them on top, without editing the original. Mute the layer and the original comes back.
- Attach large things that can be deferred as payloads, on a Prim set apart for them.
- When a value looks wrong, first look at the files that wrote that value (`GetPropertyStack`).

### Limits

- Instancing (keeping only one copy in memory of a component used hundreds of times) was not covered.
- The time until the picture is drawn and the memory use were not measured. The only number shown for the benefit of payloads is the Prim count.
- The scripts of the earlier lessons still build the scene in code. Running them with these files instead was not done.
- The robot's drive values · friction · finger pads are not in these files. Moving them into a layer was not tried.
