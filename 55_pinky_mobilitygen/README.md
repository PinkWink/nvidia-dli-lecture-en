# 55. Making Driving Data with MobilityGen: Register Pinky Pro, Record, and Replay to Render Images — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [54. Attaching AI Models to the Robot's Eyes](../54_pl2m_models/README.md).

| File |
|---|
| [open_ui.py](open_ui.py) |
| [pinky_robot.py](pinky_robot.py) |
| [prepare.py](prepare.py) |
| [read_data.py](read_data.py) |
| [record.py](record.py) |
| [replay.py](replay.py) |

## 1. Record the Drive, Render the Images Later

### The result of this lesson

- Four moments picked from one recording of Pinky Pro driving around Pink City on its own. The top row is the camera image, the bottom row is depth, and the title is the velocity command given to the robot at that moment.
- It is data in which images are paired with velocity commands. This is the form used to train a driving model.
- Recording 120 seconds of simulator time took 38 seconds, and rendering 1203 images took 88 seconds.

### What MobilityGen does

- MobilityGen is an extension included in Isaac Sim 5.1. It is a tool for making data of a moving robot.
- While recording, only physics runs and only the robot's state is saved. The camera images are rendered later, while the recording is replayed.
- So the same drive can be rendered again any number of times with a different image size or interval.

### Compared with Lesson 19

| | Lesson 19 | This lesson |
|---|---|---|
| How the robot is placed | Moved to any spot for a single image | A continuous drive |
| What is kept with the image | The ground-truth road mask | Velocity command · position · joints |
| Where it is used | A model that recognizes the road | A model that learns to drive |
| Tool | A collector we wrote | MobilityGen |

- In the data of Lesson 19 every image stands alone. The data of this lesson has a time order, and every image comes with "how the robot was driven at that moment".

### In the NVIDIA course

| | NVIDIA course | This lesson |
|---|---|---|
| Scene | A warehouse | Pink City (Lesson 16) |
| Robot | H1 · Carter (included) | Pinky Pro (newly registered) |
| How a robot is added | Edit `robots.py` in the Isaac Sim installation folder | Register it from your own file. The installation folder stays as it is |
| Recording | Buttons in the window | A script (the window works too) |

- Edits to the installation folder are lost when Isaac Sim is reinstalled. This lesson registers the robot with one file in the lesson folder.

### What we build

| File | What it does |
|---|---|
| `prepare.py` | Creates the robot file and the occupancy map |
| `pinky_robot.py` | Registers Pinky Pro with MobilityGen |
| `record.py` | Records autonomous driving without a display |
| `open_ui.py` | Opens the MobilityGen window filled in (driving with the keyboard) |
| `replay.py` | Replays the recordings and renders the images |
| `read_data.py` | Reads the resulting data in Python |

- The last one runs without Isaac Sim. The side that uses the data does not need the simulator.

## 2. Preparing the Ingredients

### Terminal: the city as USD

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 16_pink_city/pink_city.py --save work/mobilitygen/pink_city.usd
```

```text
Pink City: 3.0 × 3.0 m, road width 0.4 m, block 0.65 m
Scene saved: …/work/mobilitygen/pink_city.usd
```

- MobilityGen takes the scene as a USD file. The `--save` of the Lesson 16 script turns the city into a file.
- The setup of Lesson 11 (`bash 11_pinky_import/prepare_pinky.sh`) must have been done.

### Terminal: the robot and the map

```bash
~/isaacsim/python.sh 55_pinky_mobilitygen/prepare.py
```

```text
Robot: …/work/mobilitygen/pinky.usda  (articulation root: ['base_footprint'])
Map: …/work/mobilitygen/map/map.yaml  (160 × 160 cells, 2 cm per cell, 20 colliders counted as obstacles, blocked cells 12 %)
```

- The robot file is the import of Lesson 11 with the camera of Lesson 12 attached, saved.
- The "articulation root" in the output is the value written when registering the robot in the next section.

### The occupancy map

- Gray is obstacles: buildings, trees, the outer walls. It is the colliders spanning the robot's height (2 ~ 15 cm), seen from above.
- It is the same format (`map.png` + `map.yaml`) as the map made with SLAM in Lesson 17. Here it was computed directly from the scene.
- Roads and sidewalks are not in the map. The MobilityGen robot does not tell roads apart and goes wherever it is free.

### Code: painting the colliders onto the map

```python
for prim in stage.Traverse():
    if not prim.HasAPI(UsdPhysics.CollisionAPI) or prim.GetName() == "GroundPlane":
        continue
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    low, high = box.GetMin(), box.GetMax()
    if box.IsEmpty() or low[2] > Z_RANGE[1] or high[2] < Z_RANGE[0]:
        continue
    grid[rows, columns] = 0                      # paint the cells the object covers black
```

- For each collider, the rectangle it casts on the ground is computed and its cells are painted. It is the same method used to get the positions of the furniture in Lesson 53.
- All buildings of Pink City are rectangular, so this is enough. For a slanted object the rectangle becomes larger than the real thing.

## 3. Registering Pinky Pro

### Code: the robot class

```python
@ROBOTS.register()
class PinkyRobot(WheeledMobilityGenRobot):
    physics_dt: float = 1.0 / 240.0
    wheel_dof_names: List[str] = ["l_wheel_joint", "r_wheel_joint"]
    usd_url: str = os.path.join(WORK, "pinky.usda")
    chassis_subpath: str = "base_footprint"
    wheel_base: float = 0.0961
    wheel_radius: float = 0.028
```

- It inherits the same framework as the included Jetbot · Carter (`WheeledMobilityGenRobot`) and only fills in the values of Pinky Pro.
- A class with `@ROBOTS.register()` enters the robot list the moment it is imported.
- The wheel values are those of Lesson 11. Physics was set to 240 steps per second. The included robots use 200 steps.

### Code: the camera

```python
class PinkyCamera(Module):
    resolution: Tuple[int, int] = (640, 360)

    def __init__(self, camera: MobilityGenCamera):
        self.camera = camera

    @classmethod
    def attach(cls, prim_path: str) -> "PinkyCamera":
        return cls(MobilityGenCamera(prim_path, cls.resolution))

    build = attach
```

- Carter attaches a new two-eyed Hawk camera. Pinky Pro only attaches to the one camera already in the robot file.
- `resolution` is the size of the images to be rendered. It can be changed on replay.

### Code: values used for driving

```python
    occupancy_map_radius: float = 0.14
    occupancy_map_collision_radius: float = 4
    keyboard_linear_velocity_gain: float = 0.15
    path_following_speed: float = 0.12
    path_following_stop_distance_threshold: float = 0.08
    path_following_target_point_offset_meters: float = 0.15
```

- Carter's values are tuned for a robot with 41 cm between its wheels. They were all reduced to fit Pinky Pro, which has 10 cm between its wheels.
- `occupancy_map_radius` is the width by which obstacles are inflated when finding a path. Section 4 tries changing this value.

> **The unit of collision_radius**: `scenarios.py` of Isaac Sim 5.1 reads `occupancy_map_collision_radius` as a number of map cells, not meters. This was confirmed in the code. Carter's 0.5 is converted to an integer and becomes 0 cells. Then a collision is counted only when the center of the robot is inside an obstacle. Here it was set to 4. One cell is 2 cm, so that is 8 cm.

## 4. Recording

### Terminal: 120 seconds

```bash
~/isaacsim/python.sh 55_pinky_mobilitygen/record.py --seconds 120
```

```text
8 recordings, 120 s of simulator time run in 38 s  → …/work/mobilitygen/recordings
  2026-12-02_18-14-40-738674     5251 steps ·  21.9 s
  2026-12-02_18-14-47-570156     4816 steps ·  20.1 s
  2026-12-02_18-14-53-917611     1078 steps ·   4.5 s
  …
```

- The robot is placed at a random position, finds a path to a random goal and follows it. On arrival it is placed again at a new position and a new recording starts.
- Nothing is rendered to the screen, so it is faster than real time. 120 seconds ran in 38 seconds.

### Code: what the Build button does

```python
open_stage(city)
world = new_world(physics_dt=robot_type.physics_dt)
world.initialize_physics()
objects.GroundPlane("/World/ground_plane", visible=False)
robot = robot_type.build("/World/robot")
scenario = scenario_type.from_robot_occupancy_map(robot, occupancy_map)
world.reset()
```

- This writes out, in order, what Build in the MobilityGen window does. It opens the scene, places the robot and creates the scenario.
- The scenario decides "how to drive". Here it is `RandomPathFollowingScenario`.

### Code: recording step by step

```python
for count in range(steps):
    world.step(render=False)
    alive = scenario.step(robot_type.physics_dt)
    if not alive:
        scenario.reset()
        writer, step = new_recording(), 0
    writer.write_state_dict_common(scenario.state_dict_common(), step=step)
    step += 1
```

- `scenario.step` decides the velocity command and applies it to the wheels. It returns `False` when the robot has arrived or collided.
- Every step writes one state as a `.npy` file. Physics runs at 240 steps per second, so 1 second of recording is 240 files.

### What one recording holds

```text
2026-12-02_18-14-40-738674/
  config.json            names of the robot · scenario · scene
  occupancy_map/         the map used then
  stage.usd              a copy of the scene
  state/common/          00000000.npy  00000001.npy  …
```

- There are no images yet. The 120 seconds of recordings were 114 MB.
- A copy of the scene goes in with it. This copy is opened on replay.

### At first it got stuck at corners

- At first the inflation width was set to 0.09 m. The robot got stuck 5 cm from the corner of a building and stood there for 14 seconds until the recording ended, even while receiving commands to turn.
- The path passes 8 cm from the obstacle, but the robot cuts the corner slightly to the inside.

### Trying different inflation widths

```bash
~/isaacsim/python.sh 55_pinky_mobilitygen/record.py --seconds 180 --seed 1 --margin 0.09
~/isaacsim/python.sh 55_pinky_mobilitygen/record.py --seconds 180 --seed 1 --margin 0.14
```

- The seed was kept the same and only the width was changed. With 0.09 m only 7 of 28 arrived, and 20 came within 8 cm of an obstacle and were placed again.
- With 0.14 m all 12 arrived. The one remaining in each case was cut off when the time ran out.
- Two runs with the same seed give recordings that match down to the number of steps. This was confirmed.

### Another scenario: random speed

```bash
~/isaacsim/python.sh 55_pinky_mobilitygen/record.py --seconds 120 --scenario RandomAccelerationScenario --out work/mobilitygen/random
```

- The robot drives around without a goal, changing its speed randomly little by little. When it comes close to an obstacle it is placed again.
- It went 4.9 m in 120 seconds. The path-following scenario went 13.9 m in the same time.

### The velocity commands of the two scenarios

- With path following, the linear speed is almost a single value, 0.12 m/s. It goes straight 67 % of the time. The turn command occasionally exceeds ±4 rad/s. The commands have no limit.
- With random acceleration, the speeds are spread evenly and include driving backward. In return, it does not get far.
- How the data is distributed has to be looked at before training. A model trained on data skewed to one side is only good on that side.

## 5. Replaying to Render the Images

### Terminal

```bash
~/isaacsim/python.sh 55_pinky_mobilitygen/replay.py
```

```text
[1/8] 2026-12-02_18-14-40-738674  5251 steps → 219 images
[2/8] 2026-12-02_18-14-47-570156  4816 steps → 201 images
…
1203 images rendered in 88 s (13.7 per second), 86 MB  → …/work/mobilitygen/replays
```

- For each recording, one image is rendered every 24 steps, that is, 10 per second. Color images (`.jpg`) and depth images (`.png`) appear under `replays/`.
- The original recordings are left as they are. Copies with images added are created separately.

### Code: place, render, read

```python
for step in range(0, len(reader), args.every):
    scenario.load_state_dict(reader.read_state_dict(index=step))
    scenario.write_replay_data()
    app.update()
    rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
    scenario.update_state()
    writer.write_state_dict_rgb(scenario.state_dict_rgb(), step)
```

- The recorded state is read, the robot is placed at that position with those joint angles, and one image is rendered. Physics does not run.
- The rendering is `orchestrator.step` of Replicator, used in Lesson 47.

### The first rendered images: all the pictures were gone

- The first replayed images had no roads and no windows on the buildings. The ground and the walls were all gray.
- Opening the copy of the scene in the recording showed that the image file paths had been changed to `../pink_city/floor.png`. Originally they were full paths.
- `save_stage` of Isaac Sim changed the paths to relative paths while making the copy. When that copy is moved to the recording folder, the images are not found.

### Code: a save that keeps the paths

```python
if args.relative_textures:
    save_stage(cached_stage, save_and_reload_in_place=False)
else:
    omni.usd.get_context().get_stage().GetRootLayer().Export(cached_stage)
```

- `Export` of a layer keeps the paths as written. The copy is now made with it.
- With `--relative-textures` it records the way it did before the fix. Replay it and you get gray images.
- This problem could not be seen from the numbers alone. Render a few recordings first and look at them with your own eyes.

### Rendering the same drive differently

```bash
~/isaacsim/python.sh 55_pinky_mobilitygen/replay.py --every 8 --out work/mobilitygen/replays_30fps
~/isaacsim/python.sh 55_pinky_mobilitygen/replay.py --size 1280 720 --out work/mobilitygen/replays_hd
~/isaacsim/python.sh 55_pinky_mobilitygen/replay.py --no-depth --out work/mobilitygen/replays_color
```

- Measured on three recordings (465 images). Rendering three times as densely takes about three times the time and the size.
- Doubling the image width and height took 1.7 times the time and 2.8 times the size.
- Leaving out depth takes almost the same time. The size shrinks from 33 MB to 7 MB. Most of the size is the depth images.

## 6. Reading the Data

### Terminal

```bash
python3 55_pinky_mobilitygen/read_data.py
```

```text
…/work/mobilitygen/replays: 8 recordings.  Robot PinkyRobot, scenario RandomPathFollowingScenario
What one state holds: target_path (5, 2), robot.action (2,), robot.position (3,), …
  [0] 18-14-40   21.8 s · 2.54 m · 219 images, distance left to the goal 0.09 m
  [1] 18-14-47   20.0 s · 2.33 m · 201 images, distance left to the goal 0.09 m
  …
Total 120 s · 13.9 m · 1203 images
Velocity commands: linear mean 0.116 m/s,  angular |ω| mean 0.25 rad/s,  turning left 16 % · straight 67 % · right 17 %
```

- This script runs without Isaac Sim. It uses only `numpy` and `Pillow`.
- Only the last recording had 0.47 m left to the goal. It was cut off when the 120 seconds ended.

### What one state holds

| Name | Size | Meaning |
|---|---|---|
| `robot.action` | 2 | Velocity command (linear m/s, angular rad/s) |
| `robot.position` · `robot.orientation` | 3 · 4 | Position and orientation |
| `robot.joint_positions` · `robot.joint_velocities` | 4 · 4 | The two wheels and the caster |
| `robot.linear_velocity` · `robot.angular_velocity` | 3 · 3 | The velocity it actually moved at |
| `robot.front_camera.camera.position` · `orientation` | 3 · 4 | Position and orientation of the camera |
| `target_path` | N × 2 | The path being followed |

- The commanded velocity and the actual velocity are stored separately.
- The camera position is there for every step too. It can be used to reconstruct 3D from the images.

### Code: reading one step

```python
state = np.load("state/common/00000120.npy", allow_pickle=True).item()
v, w = state["robot.action"]
x, y, _ = state["robot.position"]

stored = np.array(Image.open("state/depth/…/00000120.png")).astype(np.float32)
depth = 65535.0 / np.maximum(stored, 1.0) - 1.0
```

- A state is a `.npy` file holding a dictionary of name → value.
- Depth is stored as a 16-bit integer. It was written as `65535 / (1 + distance)`, so it has to be inverted to get meters.

### As pictures

```bash
python3 55_pinky_mobilitygen/read_data.py --map map.png --commands commands.png --frames frames.png --recording 1
```

- `--map` draws the driven paths (solid) and the paths it tried to follow (dotted) on the map. It is the picture in section 2.
- `--commands` is the distribution of the velocity commands, and `--frames` is four images of one recording.

## 7. Driving with the Keyboard in the Window

### Terminal

```bash
~/isaacsim/python.sh 55_pinky_mobilitygen/open_ui.py
```

- The MobilityGen window opens with the scene · map · robot · scenario filled in.
- Use it when you want to mix in data driven by a person. Unlike the automatic scenarios, it contains human-like motion.

### What to do in the window

- Click Build and the robot is placed at a random position.
- Click the viewport once and drive with W A S D. Linear is 0.15 m/s and turning is 1 rad/s.
- Start Recording → drive → Stop Recording. Click Reset and the robot is placed at a new position and a new recording starts.
- The recordings pile up in the same folder as with `record.py`. Use `replay.py` and `read_data.py` as they are.

### Code: registering before the window opens

```python
enable_extension("isaacsim.replicator.mobility_gen.examples")
import pinky_robot                    # PinkyRobot enters the list here
enable_extension("isaacsim.replicator.mobility_gen.ui")
```

- When the window opens, it reads the robot list to build the choices of Robot Type. So the robot has to be registered before the window is enabled.
- Build in the window also makes the copy with `save_stage`. `open_ui.py` swaps that function for one that keeps the paths.

### Check: the buttons from code

```bash
~/isaacsim/python.sh 55_pinky_mobilitygen/open_ui.py --test
```

```text
Robots: JetbotRobot, CarterRobot, H1Robot, SpotRobot, PinkyRobot
Recording: …/recordings/2026-11-22_20-34-33-630224  1440 steps · 6.0 s
```

- Build and Start Recording were called from code, and W was fed in as held down for 6 seconds. From 2 to 4 seconds A was fed in as well.
- The robot went 0.88 m, and on replay 60 images came out, with the pictures.
- The buttons were not actually pressed with the mouse and keyboard.
- The list on the lesson PC also had `CarterFixedRobot`, added during the NVIDIA course. It was left out of the output above.

## 8. Things to Try

### Change it yourself

- Make recordings with other positions · other goals with `record.py --seed 2`.
- With `record.py --margin 0.11`, see from where the share of arrivals starts to drop.
- Raise `path_following_speed` in `pinky_robot.py` to 0.2 and see with `--map` how far the robot strays from the path.
- Compare the `--commands` pictures of recordings you drove yourself with `open_ui.py` and of automatic recordings.

## 9. Summary

### What to remember

- MobilityGen separates recording and rendering. Recording is fast, and the images are rendered later at the size and interval you want.
- A new robot is registered with one class. The installation folder does not need to be edited.
- The included values are for large robots. For a small robot, the inflation width, the speeds and the arrival distance all have to be set again.
- The obstacle inflation width alone changed the recordings that arrived from 7 of 28 to 12 of 12.
- Render a few of the data you made first and look at them with your own eyes. The missing pictures could not be seen from the numbers.

### Limits

- No driving model was trained with this data. This lesson goes only as far as making the data.
- The map has no roads, so the robot drives over sidewalks and the park alike. Data that stays on the roads was not made.
- Ground-truth masks (semantic segmentation) were not rendered. Pink City has no labels attached.
- The buttons of the window were only called from code. The gamepad scenario was not tried.
- The times were measured on a single lesson PC (RTX 5060 Ti).
