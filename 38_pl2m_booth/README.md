# 38. Building the PinkLAB Booth: Moving a MuJoCo Scene into Isaac Sim — Command Sheet

- This page collects the terminal commands typed in the video and the expected output, in order. It follows [37. Importing PL-2M](../37_pl2m_import/README.md).

| File |
|---|
| [make_booth.py](make_booth.py) |

## 1. Where PL-2M Will Work

### The PinkLAB booth at RobotWorld 2026

- It is an exhibition booth 9 m wide and 6 m deep. It has a classroom, consultation tables, a pharmacy demonstration corner and an info desk.
- PL-2M, imported in Lesson 37, will carry cups here. This lesson builds that stage.

### The original is a MuJoCo scene

- The booth is in `src/robotworld` of the repository [pinklab_robotworld2026](https://github.com/PinkWink/pinklab_robotworld2026). You already downloaded it in Lesson 37.
- It is built in this order: design data (`booth_data.json`) → generator code (`world.py`) → MuJoCo scene file (`booth.xml`) and wall images (PNG).
- This lesson reads the final result, `booth.xml`, and moves it into an Isaac Sim scene. The design data and the generator code are not modified.

### What this lesson does

- Read what the MuJoCo scene file contains.
- Move the shapes, materials and cameras one by one into Isaac Sim Prims.
- Add lighting that suits an exhibition hall.
- Put PL-2M and three cups in the converted booth.

## 2. Reading the MuJoCo Scene File

### Terminal

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 38_pl2m_booth/make_booth.py --read-only
```

- This calls the generator code of the original to build `work/booth/booth.xml` and 31 wall images (`work/booth/textures/`), and counts the contents.
- The Korean text on the walls is drawn with the Nanum font. If it is missing, run `sudo apt install fonts-nanum` (the lesson PC already had it).

### Output

```text
MuJoCo scene file: /home/student/nvidia-dli-lecture/work/booth/booth.xml
393 shapes: box 155, capsule 120, sphere 45, cylinder 39, plane 31, mesh 3
Of these, 293 are seen by lidar and cameras (group 0), 100 are decoration (group 2)
25 groups (body), 61 materials (32 image materials), 7 cameras, 7 lights
```

- The whole booth is made of 393 simple shapes. Walls and furniture are boxes, and people are groups of capsules and spheres.
- The text and photos on the walls are images applied to thin planes (plane).

### How one shape is written

```xml
<geom name="thigh_173" material="col_2b3a55" type="capsule" fromto="-0.05 0 0.52 0.35 0 0.52" size="0.075" group="0" contype="0" conaffinity="0" />
```

- This is the thigh of a seated visitor. It is a capsule of radius 7.5 cm joining two points (`fromto`).
- `group="0"` = seen by lidar and cameras, `material` = the name of a color or an image.

## 3. Conversion Rules

### Coordinates stay as they are

- MuJoCo and Isaac Sim both have Z up and use meters. The numbers are used as they are, without conversion.
- The booth lies at X 0 ~ 9 m, Y -6 ~ 0 m. The main aisle is on the +X side and the main entrance is on the -Y side.

### What becomes what

| MuJoCo (MJCF) | Isaac Sim (USD) |
|---|---|
| `geom` box · cylinder · sphere | Cube · Cylinder · Sphere |
| `geom` capsule (`fromto`) | Capsule (set along the line joining the two points) |
| `geom` plane + image | One quad Mesh + image material |
| `geom` mesh | Mesh |
| `body` | Xform |
| `material` (color · image) | OmniPBR material |
| `camera` | Camera |

- Some sizes are written differently. The `size` of a MuJoCo box is the **half size**, so it is doubled.

### Which shapes get a collider

- Of the shapes with `group="0"`, 290 get a collider (Collider). Walls, furniture and people belong here.
- Decoration (wall images, the overhead sign) gets none.
- In the original, people were shapes that are "visible but do not collide". The PhysX lidar of Isaac Sim sees only colliders, so the people got colliders too.

### Only the color of the deck is moved

```python
if name.startswith("booth_floor"):                # booth deck: one colored quad instead of a box
    prim = add_quad(stage, path, size[0], size[1])
    place(prim, (position[0], position[1], 0.002))
```

- In the original, a box (the deck) of 9 × 6 m and 2 cm thick covers the booth floor. It makes a 2 cm step against the aisle.
- In this lesson the booth floor is level with the aisle. The box is not moved; only the floor color is laid in the same place as one quad.
- The robot drives on the hall floor (the ground of `new_scene`, height 0). The pink strip and text that were on the deck were moved 2 cm down.

### What is not moved

- 7 lights: MuJoCo can use only up to 8 lights, so the original also had a reduced set. They are not moved; new ones are added in Section 5.
- 1 exhibition hall floor: the default ground replaces it.

## 4. Converting

### Terminal

```bash
~/isaacsim/python.sh 38_pl2m_booth/make_booth.py
```

- This builds the booth, saves it as `work/booth/booth.usd`, and takes photos from the 7 viewpoints set by the designer.
- With `--plain` it is built with the default lights (Lesson 3), without the lighting of Section 5.

### Output

```text
Shapes moved: box 155, capsule 120, sphere 45, cylinder 39, plane 30, mesh 3, not moved 1
61 materials, 7 cameras, 290 colliders
30 lights (lamps 12 · big overhead light 1 · interior lights 7 · pink wash 5 · LED strips 5)
Scene saved: /home/student/nvidia-dli-lecture/work/booth/booth.usd
Photo saved: /home/student/nvidia-dli-lecture/work/booth/photos/booth_bird1.png
...
Photo saved: /home/student/nvidia-dli-lecture/work/booth/photos/booth_top.png
```

- 392 of the 393 shapes were moved.
- `/home/student` is the home folder of the lesson PC. Your own home folder appears there.

### Side by side with MuJoCo

- Both were taken with the same camera. The walls, furniture and people are in the same places.
- To compare only the geometry, the Isaac Sim side was taken with the default lights (`--plain`).

### The classroom side

- The text and images on the walls are attached the right way round, not flipped.

### From above

## 5. Exhibition Hall Lighting

### Default lights and exhibition hall lighting

- The left is the sun + ambient light used since Lesson 3. It is evenly bright but looks flat.
- The right has a dark hall with separate booth lights. This is the default of this lesson.

### Lights added

| Light | Count | Type | What it does |
|---|---|---|---|
| Lamps | 12 | Sphere Light + Cone | Light the signs and walls from the lamp positions of the design |
| Big overhead light | 1 | Sphere Light + Cone | Lights the whole booth from 9 m above |
| Interior lights | 7 | Sphere Light + Cone | Light the inside of the booth from above |
| Pink wash | 5 | Sphere Light + Cone | Pink light falling below the wave sign |
| LED strips | 5 | Cylinder Light | Under the front fascia, on the pillar edges, under the info desk |

- The positions of the 12 lamps come from the design data (3 front · 4 back wall · 5 wave sign).
- The positions, intensities and colors of the other lights are values chosen in this lesson.

### From the front

- You can see the circles of light made by the lamps above the sign, the LED ribbon under the sign, and the LED strips on the pillar edges.
- The booth lights reflect on the dark, smooth hall floor.

### A light that shines in one direction only

```python
light = UsdLux.SphereLight.Define(stage, path)
light.CreateRadiusAttr(radius)
light.CreateNormalizeAttr(True)                 # so the brightness does not depend on the size of the light
light.CreateIntensityAttr(intensity)
light.CreateColorAttr(Gf.Vec3f(*color))
shaping = UsdLux.ShapingAPI.Apply(light.GetPrim())
shaping.CreateShapingConeAngleAttr(cone)
shaping.CreateShapingConeSoftnessAttr(0.4)
```

- This is the same as creating Create > Light > Sphere Light and entering an angle in Shaping > Cone of the Property panel.
- No light leaves outside the Cone angle, so it becomes a spotlight. Softness softens the edge.

### LED strips

```python
light = UsdLux.CylinderLight.Define(stage, f"{BOOTH}/Lights/{name}")
light.CreateLengthAttr(length)
light.CreateRadiusAttr(radius)
light.CreateIntensityAttr(intensity)
light.CreateColorAttr(Gf.Vec3f(*color))
```

- A Cylinder Light is a light shaped like a long rod. Its job is to light the surroundings (only part is shown).
- Lights are not visible to the camera, so one more thin cylinder with a glowing material is placed in the same spot.

### Floor and screen effects

- The materials of the hall floor and the booth floor are made smooth (roughness 0.22 · 0.25). The lights reflect on the floor.
- The effect that makes bright areas glow (Bloom) and reflections are turned on. These are screen settings applied when the scene is launched by the script.

## 6. Reading the Code

### Box

```python
if kind == "box":
    prim = UsdGeom.Cube.Define(stage, path).GetPrim()
    UsdGeom.Cube(prim).CreateSizeAttr(1.0)
    place(prim, position, rotation, scale=[2 * v for v in size])          # MJCF size is the half size
```

- This is `add_geom` in `38_pl2m_booth/make_booth.py` (only part is shown).
- It creates a Cube with side 1 and sets the size with Scale. This is the same as Create > Shape > Cube followed by entering Scale.

### A capsule joining two points

```python
if geom.get("fromto"):                            # cylinder · capsule joining two points
    ends = np.array(numbers(geom.get("fromto")))
    start, end = ends[:3], ends[3:]
    position, rotation, length = (start + end) / 2, rotation_to(end - start), float(np.linalg.norm(end - start))
```

- Position = the midpoint of the two points, length = the distance between them, orientation = the Z axis pointing along the line joining them.
- The 120 arms and legs of the people are placed this way.

### A plane with an image

```python
mesh = UsdGeom.Mesh.Define(stage, path)
mesh.CreatePointsAttr([(-half_x, -half_y, 0), (half_x, -half_y, 0), (half_x, half_y, 0), (-half_x, half_y, 0)])
mesh.CreateFaceVertexCountsAttr([4])
mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
st.Set([(0, 0), (1, 0), (1, 1), (0, 1)])
```

- This is one quad made of four points (only part is shown). `st` is the value that says "which corner of the image goes to which point".
- The orientation of the plane comes from converting the MJCF `xyaxes` (horizontal · vertical directions) into a rotation.

### Colliders

```python
if geom.get("group") == "0" and kind not in ("plane", "mesh"):      # seen by lidar · cameras → collider
    UsdPhysics.CollisionAPI.Apply(prim)
```

- This is the rule of Section 3 written in one line.

## 7. Adding PL-2M and the Cups

### Terminal

```bash
~/isaacsim/python.sh 38_pl2m_booth/make_booth.py --robot --gui
```

- The robot is imported with `import_pl2m` of Lesson 37 and placed between the two consultation tables at (5.3, -3.2).
- Three cups are placed on the drink stand. Each is a cylinder of 5 cm diameter, 9 cm height and 200 g. The weight is an assumed value for a filled cup; the original is 100 g.
- The robot position and the cup positions are the values of the robot settings of the original (`worlds/booth.yaml`).

### View in the window

- PL-2M stands between the consultation tables in the middle of the viewport.
- The Stage holds `Booth` (the booth), `pl2m` (the robot) and `Cups` (the cups) separately.

### Close to the robot

### The cups on the drink stand

- These are the objects the robot will pick and carry to the consultation table in later lessons.

### Output

```text
 time[s]  robot x        y        z   yaw[°]   cup height[m]
     0.0    5.300   -3.200    0.087      0.0   0.795 0.795 0.795
     1.0    5.300   -3.200    0.087      0.0   0.795 0.795 0.795
...
     5.0    5.300   -3.200    0.087      0.0   0.795 0.795 0.795
Result: in 5 s the robot moved 0.0 mm and turned +0.00°.
```

- The robot stands on the ground and the height of `base_link` is 0.087 m (same as Lesson 37).
- The cups sit on the drink stand (height 0.75 m), so their center height is 0.795 m. They did not move for 5 seconds.

## 8. Things to Try

### Change it yourself

- Launch with `--gui`, pick a camera under `Booth > Cameras` in the Stage and look from a design viewpoint.
- Pick one person under `Booth > People` and move it with Translate.
- Change the `SPAWN` value to put the robot in front of the drink stand at (7.65, -2.82).
- Change the `LAMP` · `KEY` · `DOWN` values to change the brightness of the lights. Change `PINK` to another color.

## 9. Summary

### What to remember

- MuJoCo and Isaac Sim have the same coordinate system and units, so the numbers of the scene file can be moved as they are.
- Each kind of shape has a matching Prim. Only the size notation (half size) and the orientation notation are converted.
- Colliders go only on "things the robot can hit or must see with the lidar".
- Do not use a wide, thin box as the ground the wheels stand on. Match only the top face and make it thick downward (10 cm and up was fine).
- Do not light the scene with one kind of light. Keep the whole dark, use spotlights for what you want to show, and use LED strips for lines.
- Keep the booth (scene), the robot and the objects separate in the Stage. Saving only the booth takes 62 KB; with the robot it is 112 MB.

### Limitations

- The intensities and colors of the lights were tuned by looking at photos. They were not compared with the lighting of the real booth.
- The Bloom and reflection settings apply only when the scene is launched by this script. How the saved `booth.usd` looks when opened with File > Open was not checked.
- The frame rate after the lights grew to 30 was not measured.
- The robot only stood still. Driving inside the booth and seeing the walls with the lidar were not checked.
- The original booth deck (2 cm thick) was not moved. If the floor of the real booth has a step, it differs from this scene.
- The people are groups of shapes that do not move.
- The MJCF Importer included in Isaac Sim was not tried. This lesson read the scene file directly and converted it.
- These are results checked on one lesson PC (Isaac Sim 5.1).
