# 53. A Digital Twin of the Booth: Do Newly Placed Boxes Block the Robot's Path — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [52. Training an Arm to Reach a Goal](../52_openarm_reach/README.md).

| File |
|---|
| [review.py](review.py) |
| [twin.py](twin.py) |
| [paths/pl2m_paths.json](paths/pl2m_paths.json) |

## 1. Ask Before Moving Anything

### The result of this lesson

- The job is to find a spot in the booth to stack boxes of merchandise. Four spots are tried, and whether the stack blocks the paths the robot took and whether it falls over is checked before anything is really moved.
- The blue lines are the paths the robot actually took. Only the green spot (C) is OK, and the other three block a path.

### Digital twins

| Use | What is asked | This lesson |
|---|---|---|
| Design · planning | If we change it like this, does it fit, is a path blocked | This is the case here |
| Operation | Where has something stopped right now | Not covered |
| Simulation | What happens if we add more robots | What Lessons 44 to 48 did |

- A digital twin is a real space moved into the computer, where you ask first. What it needs depends on what you want to decide.
- The question of this lesson is "where, and how many layers high, can boxes be stacked". What it needs is the shape of the booth, the paths the robot took, and physics. All three were made in earlier lessons.

### In the NVIDIA course

| | NVIDIA course | This lesson |
|---|---|---|
| Space | A warehouse | The PinkLAB booth (Lesson 38) |
| The robot's paths | Recorded with MobilityGen | The driving logs of Lessons 44 · 46 |
| What is placed | Pallets and boxes | A stack of boxes |
| Tool | A separately built USD Explorer app + extension | A script run in Isaac Sim |

- The question is the same. Does the new object block the robot's path, and does it fall over when stacked?

### What we build

| File | What it does |
|---|---|
| `twin.py` | Loading the paths · distance to objects · stacking boxes (calculations) |
| `review.py` | One review: the booth now → the proposal → the drop test |
| `paths/pl2m_paths.json` | The paths the robot took (extracted from the logs of Lessons 44 · 46) |

## 2. Ingredients

### Terminal: the scene of Lesson 50

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 50_usd_layers/make_layers.py
```

- This uses the layout of Lesson 50 (`layout.usda`) with the booth and the cups. If you followed Lesson 50, it already exists.

### The paths the robot took

| Log | Content | Length |
|---|---|---|
| `tour` | Lesson 44: three laps around the three stations | 25.6 m |
| `mission_pink` · `blue` · `yellow` | Lesson 46: three cup-carrying missions | 8.9 ~ 9.2 m |

- From the robot's ground truth that the simulator wrote every 0.1 s, one point was taken for every 5 cm moved. The four logs add up to about 900 points.
- You can make your own log with `pl2m_nav.py --log` of Lesson 44. The repository contains the ones extracted on the lesson PC.

## 3. The Booth Now

### Terminal

```bash
~/isaacsim/python.sh 53_booth_twin/review.py --photo now.png
```

```text
Robot paths: tour 25.6 m,  mission_pink 9.0 m,  mission_blue 8.9 m,  mission_yellow 9.2 m

The booth now: 248 colliders. The five closest to the path center lines
  People/staff_9               0.37 m   (tour)
  People/staff_5               0.41 m   (mission_yellow)
  Parts/consult_table_162      0.43 m   (mission_pink)
  Parts/marker_board_167       0.44 m   (mission_pink)
  Parts/drink_stand_top_182    0.45 m   (mission_yellow)
```

- Before placing anything new, first look at how things are now. The robot came as close as 0.43 ~ 0.45 m to the furniture and 0.37 m to a seated person model.
- The 0.43 m to the table is the docking distance (Lesson 45). The robot went close there on purpose.

### Code: the paths as lines

```python
curve = UsdGeom.BasisCurves.Define(stage, f"{where}/{name}")
curve.CreateTypeAttr("linear")
curve.CreatePointsAttr([Gf.Vec3f(float(x), float(y), 0.03) for x, y in points])
curve.CreateCurveVertexCountsAttr([len(points)])
curve.CreateWidthsAttr([0.05])
```

- A line connecting the points (`BasisCurves`) is drawn 3 cm above the ground. No coordinate conversion is needed. The logs and the scene use the same booth coordinates.

### Code: distance to objects

```python
box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
...
dx = np.maximum(np.maximum(low[0] - points[:, 0], 0.0), points[:, 0] - high[0])
dy = np.maximum(np.maximum(low[1] - points[:, 1], 0.0), points[:, 1] - high[1])
distance = float(np.min(np.hypot(dx, dy)))
```

- For each collider, the rectangle it casts on the ground is computed, and the smallest distance from the path points to that rectangle is taken.
- Anything floating above the robot's height (1.3 m) is left out. A sign overhead does not block the path.

## 4. Trying Spots

### The clearance

| | Value |
|---|---|
| Half the width the robot occupies (Nav2 settings of Lesson 44) | 0.32 m |
| Margin | 0.08 m |
| Distance to keep clear from the path center line | 0.40 m |

- It was decided that anything newly placed must be more than 0.40 m from the paths. It can be changed with `--clear`.
- Even in the booth as it is now, one place (0.37 m) is narrower than this rule. It is the narrowest place the robot was able to pass.

### Terminal: in the middle of a path (A)

```bash
~/isaacsim/python.sh 53_booth_twin/review.py --at 6.5 -3.0 --layers 3 --photo a.png
```

```text
Proposal: at (6.50, -3.00), boxes stacked 3 high (height 0.75 m)
  Closest distance to a path 0.00 m (tour)  →  blocked (clearance 0.40 m)
  Nearest furniture 0.36 m (People/staff_9)
```

- To a person's eye it is a wide, empty spot. For the robot it is the middle of the path between the start position and the drink stand.

### The four spots

| Spot | (x, y) | From the path | From furniture | Verdict |
|---|---|---|---|---|
| A | (6.5, -3.0) | 0.00 m | 0.36 m | Blocked |
| B | (6.1, -3.7) | 0.35 m | 0.28 m | Blocked |
| C | (8.3, -3.7) | 0.76 m | 0.32 m | OK |
| D | (5.9, -2.4) | 0.06 m | 0.05 m | Blocked |

- B is an empty place between two paths. It does not lie on a path, but at 0.35 m it is 5 cm short of the rule (0.40 m).
- C is the value for 3 layers. Stacking the layers shifted makes the stack wider, so the distance shrinks (section 5).

## 5. Does It Fall Over

### Terminal: 5 layers shifted by up to 10 cm

```bash
~/isaacsim/python.sh 53_booth_twin/review.py --at 8.3 -3.7 --layers 5 --jitter 0.10 --drop 3
```

```text
Proposal: at (8.30, -3.70), boxes stacked 5 high (height 1.25 m), each layer shifted by up to 10 cm
  Closest distance to a path 0.70 m (mission_yellow)  →  OK (clearance 0.40 m)
  Nearest furniture 0.25 m (Parts/pop_161)
  After 3 s: all in place
```

- `--jitter` imitates a stack made carelessly by a person. Each layer is shifted sideways by up to that much and turned by up to ±15°.
- `--drop 3` runs physics for 3 seconds and then checks whether the boxes are still in place. It counts boxes that dropped more than 5 cm or moved sideways more than 10 cm.

### Terminal: 7 layers shifted by up to 20 cm

```bash
~/isaacsim/python.sh 53_booth_twin/review.py --at 8.3 -3.7 --layers 7 --jitter 0.20 --drop 3
```

```text
Proposal: at (8.30, -3.70), boxes stacked 7 high (height 1.75 m), each layer shifted by up to 20 cm
  Closest distance to a path 0.61 m (mission_yellow)  →  OK (clearance 0.40 m)
  Nearest furniture 0.18 m (Parts/pop_161)
  After 3 s: 5 moved away: box_3 height 0.62 → 0.20 m · sideways 59 cm,  box_4 height 0.87 → 0.15 m · sideways 45 cm,  box_5 height 1.12 → 0.42 m · sideways 42 cm,  box_6 height 1.37 → 0.15 m · sideways 49 cm,  box_7 height 1.62 → 0.15 m · sideways 86 cm
```

- Even a spot that does not block a path is no use if the stack falls over. The five fallen boxes went 42 ~ 86 cm sideways. The farthest, 86 cm, is more than the distance to the path (0.61 m).

### Number of layers and shift

- Each shift was run three times with different seeds (the exactly aligned 0 cm once).
- Up to 10 cm, even 7 layers hold. From 15 cm stacks start to fall over, and at 20 cm the 7-layer stack fell over all three times.
- The short side of a box is 30 cm. As the shift approaches half of that (15 cm), an upper box starts to go beyond the box below it.

### Conclusion

| Question | Answer |
|---|---|
| Where | C (8.3, -3.7). 0.70 m from the path |
| How many layers | Holds up to 7 layers (1.75 m), as long as no layer is shifted by more than 10 cm |
| Watch out for | It is 0.25 m from the POP sign next to it (`pop_161`) |

- The answer comes out as numbers. This is the product of the review.

## 6. The Proposal as a File

### Terminal

```bash
~/isaacsim/python.sh 53_booth_twin/review.py --at 8.3 -3.7 --layers 5 --jitter 0.10 --save goods
```

```text
  Saved: /home/user/nvidia-dli-lecture/work/booth_layers/goods.usda
```

### File: goods.usda

```text
over "World"
{
    def "Proposal"
    {
        def Xform "stack"
        {
            def Cube "box_1" (
                prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"]
            )
            {
                float physics:mass = 3
                double3 xformOp:translate = (8.3, -3.7, 0.127)
                ...
```

- The proposal is not written to the original scene (`layout.usda`) but to a separate layer. It is the same approach as `rearrange.usda` of Lesson 50.
- Add this file to `subLayers` in `scene.usda` and you get the booth with the boxes placed. Take it out and the original is back.

### Code: putting a layer on top and writing into it

```python
proposal = Sdf.Layer.CreateAnonymous("proposal.usda")
stage.GetRootLayer().subLayerPaths.insert(0, proposal.identifier)
with Usd.EditContext(stage, proposal):
    twin.add_stack(stage, args.at[0], args.at[1], args.layers, args.jitter, args.seed)
```

- An empty layer is created and put on top of the scene, and the boxes are created inside `Usd.EditContext`. Everything written inside it goes to that layer.
- Without `--save` this layer disappears when the program ends. The original file stays as it is.

### A failure seen while fixing

| | First version | Fixed version |
|---|---|---|
| Where the layer was put | Session layer | Root layer |
| 7 layers shifted by 30 cm each | "all in place" after 3 seconds | 6 fell |

- At first the proposal was put on the session layer. 57 tests with different numbers of layers and shifts did not fall over even once.
- The result was hard to believe, so a photo was taken, and the boxes were still hanging in the air. Physics did not run for rigid bodies in the session layer.
- This was confirmed by floating a box at a height of 2 m. The one in the root layer fell to the ground (0.15 m) and the one in the session layer stayed at 2.0 m.

## 7. Things to Try

### Change it yourself

- Change `--at` to find one more spot that is OK.
- Raise the rule with `--clear 0.5` and see whether C is still OK.
- Change `BOX` in `twin.py` to (0.30, 0.30, 0.30) and see how many layers hold.
- Record your own drive with `pl2m_nav.py --log` of Lesson 44 and add it to `paths`.

## 8. Summary

### What to remember

- A digital twin is a place to ask before moving things. Decide first what you want to decide.
- The paths the robot actually took are the best ingredient. A spot that looks empty to a person can be the robot's path.
- The rule for the verdict is fixed as a number. It is the robot's width plus a margin.
- The proposal is written to a separate layer. The original stays as it is.
- If a result is too good, doubt it. Check with a photo.

### Limits

- The paths are where the robot has gone so far. With a new spot, Nav2 may produce a different path. Driving again with the boxes in place was not done.
- The distance was measured between the path center line and the rectangle of the object. The robot's shape and heading were approximated by the single half-width.
- The boxes are rigid cuboids, all with the same friction · weight. The deformation of real boxes and the things inside them are not included.
- The drop test was run three times per combination.
- On-screen tools such as measuring · marking, and a window with buttons (Lesson 51), were not built.
