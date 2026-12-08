# 54. Attaching AI Models to the Robot's Eyes: Find by Name, Ask in Words, Measure Distance from a Single Photo — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [53. A Digital Twin of the Booth](../53_booth_twin/README.md).

| File |
|---|
| [find_go.py](find_go.py) |
| [models.py](models.py) |
| [try_models.py](try_models.py) |

## 1. Models Used Without Training

### The result of this lesson

- Four pretrained models were run on one image from the head camera of PL-2M. From the left: the cups found by name, what each pixel is, the distance measured by the depth sensor, and the distance guessed from the color image alone.
- Nothing was trained in this lesson. These models were downloaded and used right away.

### Compared with Lesson 47

| | Lesson 47 | This lesson |
|---|---|---|
| Model that finds the cups | A YOLO we trained | A downloaded OWLv2 |
| Preparation | 400 images of data + 1 minute of training | None. Write the name as text |
| What it can find | The three trained classes | Anything that can be written as text |
| Per image | 18 ms | 566 ms |

- A downloaded model needs no preparation and finds anything. In return it is slow, and it sometimes finds the wrong thing. This lesson measures how much.

### In the NVIDIA course

| | NVIDIA course (GRID) | This lesson |
|---|---|---|
| Where it runs | The cloud of General Robotics | Your own PC |
| Robot | Unitree Go2, a warehouse | PL-2M, the booth |
| Models | MoonDream · OneFormer · Metric3D · OWLv2 | Qwen3-VL · OneFormer · Depth Anything V2 · OWLv2 |
| Feature | Going to a forklift | Going to a table |

- The free cloud that course used has been shut down. The same things are done on your own PC with public models.
- Two of the models were replaced with others that do the same job. Ones that run with `transformers` alone, without executing separately downloaded code, were chosen.

### What we build

| File | What it does |
|---|---|
| `models.py` | Calls the four models in the same way |
| `try_models.py` | Runs the four on one head-camera image and compares with the ground truth |
| `find_go.py` | Say a name and it finds the thing and approaches |

## 2. Setup

### Terminal: packages

```bash
~/yolo_venv/bin/pip install transformers accelerate scipy
~/yolo_venv/bin/python -c "import transformers; print(transformers.__version__)"
```

```text
5.25.0
```

- They are added to the virtual environment of Lesson 28. The version above is the one on the lesson PC.
- `scipy` is needed when the scene segmentation model (OneFormer) is loaded. Without it that model stops with `OneFormerLoss requires the scipy library`.
- A model is downloaded the first time it is called. The four add up to about 5 GB (the model you ask in words is 4 GB).

### Terminals 1 · 2: the simulator

```bash
# Terminal 1
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked
# Terminal 2
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
ros2 launch 45_pl2m_dock/dock.launch.py
```

- Same as Lesson 47. The head camera outputs color and depth.

## 3. Four Models on One Image

### Terminal 3

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
~/yolo_venv/bin/python 54_pl2m_models/try_models.py --save models.png
```

- It receives one image, runs the four models in turn and ends. The four blocks below are its output.

### Find by name (OWLv2)

```text
[Find by name] load 3.3 s, 566 ms per image.  Found: 5
  a pink cup     score 0.41  box (174, 344) ~ (221, 431)  →  relative to the robot: front 0.512 · left +0.151 m  (2.9 mm from ground truth)
  a blue cup     score 0.45  box (299, 343) ~ (340, 430)  →  relative to the robot: front 0.512 · left +0.000 m  (3.4 mm from ground truth)
  a yellow cup   score 0.46  box (419, 343) ~ (465, 430)  →  relative to the robot: front 0.512 · left -0.151 m  (2.8 mm from ground truth)
```

- Write words such as `"a pink cup"` and it returns the box of that thing. All three cups were found.
- Getting the position from the box is `cup_center` of Lesson 47 as it is. It is within 3 mm of the ground truth, the same level as the YOLO we trained.
- 5 were found because two small objects in the neighboring booth were called cups.

### Code: find by name

```python
inputs = self.processor(text=[list(names)], images=Image.fromarray(image), return_tensors="pt").to(DEVICE)
side = max(height, width)
found = self.processor.image_processor.post_process_object_detection(self.model(**inputs), threshold=threshold, target_sizes=torch.tensor([[side, side]]))[0]
```

- The image and the names go in together. For each name, the boxes whose score is above the threshold (0.15) come out.
- This model looks at the image padded to a square. The box coordinates also have to be requested at that size to be right.

### Guessing distance from one photo (Depth Anything V2)

```text
[Guess distance from one image] load 0.4 s, 93 ms per image
  Compared with the depth image: median error 12 %, pixels within 10 % 43 %
  a pink cup     distance: depth image 0.488 m,  guess 0.508 m  (+2.0 cm)
  a blue cup     distance: depth image 0.488 m,  guess 0.496 m  (+0.8 cm)
  a yellow cup   distance: depth image 0.488 m,  guess 0.494 m  (+0.6 cm)
```

- Without a depth sensor, it gives a distance for every pixel from the color image alone. The shape looks plausible and the values are off by about 12 % (9 % in other runs).
- The distance to the cups is wrong by 0.6 ~ 2.0 cm here, and by up to 2.9 cm in another run. Some of that exceeds the margin for picking a cup (1.9 cm).

### What each pixel is (OneFormer)

```text
[What each pixel is] load 2.2 s, 209 ms per image
  table 31 %,  chair 28 %,  wall 19 %,  floor 17 %,  step, stair 3 %,  glass, drinking glass 2 %,  lamp 0 %
```

- It gives every pixel one of 150 names. It called the drink stand `table` and the cups `glass`.
- It called 28 % of the image `chair`, and the picture shows that the person models are in that area. It did not see the person models made of capsules as people.

### Ask in words (Qwen3-VL)

```text
[Ask in words] load 5.5 s
  Q: How many cups are on the pink table? Answer with a number.
  A: 0   (0.6 s)
  Q: What colors are the cups on the table, from left to right?
  A: Based on the image provided, the cups on the table are colored as follows, from left to right: - **Pink** - **Blue** - **Yellow**   (0.8 s)
  Q: Is there a person in the image? Answer yes or no.
  A: yes   (0.2 s)
```

- You ask about the image in text and get the answer in text. It got the colors and the order of the cups right.
- But asked how many cups there are, it said 0. In the very next question it named the colors of the three cups.
- The answer comes as plausible text, so it is hard to notice when it is wrong. To use it for the robot's decisions, it has to be checked by something else.

## 4. How Far Can They Be Trusted

### Finding the cups: from four positions

| Where the robot stood | Cups | Error of the three cups (horizontal distance from ground truth) |
|---|---|---|
| Docked position | Home positions | 2.9 · 3.4 · 2.8 mm |
| Docked position | Random (`--shuffle 3`) | 1.6 · 3.6 · 1.3 mm |
| Nav2 goal (1.1 m) | Home positions | 0.9 · 0.2 · 0.8 mm |
| Nav2 goal | Random (`--shuffle 2`) | 1.7 · 0.5 mm · **1.32 m** |

- Eleven of the twelve are within 3.6 mm. That is the same level as the trained YOLO (1.9 mm on average).
- One is wrong by 1.32 m. Instead of the yellow cup far away, it found a yellow object in the neighboring booth (score 0.24).
- The trained YOLO learned only the cups of this booth, so this did not happen. A downloaded model finds everything that "looks like a yellow cup".

### Distance guess: farther away

| Where the robot stood | Median error | Error in the distance to the cups |
|---|---|---|
| Docked position (0.5 m to the cups) | 8 ~ 9 % | -7.2 ~ +2.9 cm |
| Nav2 goal (1.1 m to the cups) | 20 ~ 23 % | -14 ~ -32 cm |

- Beyond 1 m it is wrong by more than 20 %. It sees things as closer than they are.
- It cannot be used for picking cups. Section 5 looks at whether it can be used for approaching.

### Time taken

| Model | Load | Per image |
|---|---|---|
| Find by name | 3.3 s | 566 ms |
| Distance guess | 0.4 s | 93 ms |
| What each pixel is | 2.2 s | 209 ms |
| Ask in words | 5.5 s | 0.2 ~ 0.8 s (depending on the length of the answer) |

- Measured while the simulator was using the same GPU. These are the values after the models had already been downloaded.
- That is about two images per second. It is too slow to look while moving, so it is used by standing and looking, then moving, repeatedly.

## 5. Going to Something by Name

### Terminal 1: from the start position

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py
```

- Start the simulator again from the start position. The robot stands in the middle of the booth facing +x.

### Terminal 3: the round white table

```bash
~/yolo_venv/bin/python 54_pl2m_models/find_go.py "a round white table"
```

```text
Looking for: 'a round white table'.  Distance measured by the depth sensor
[ 48.6 s] SEARCH    not visible: turning left 25°
[ 50.8 s] SEEN      score 0.46 · to the left +28.5° · distance 1.43 m
[ 50.8 s] AIM       turning +28.5°
[ 53.0 s] SEEN      score 0.55 · to the left -0.6° · distance 1.64 m
[ 53.0 s] APPROACH  moving forward 0.32 m
[ 55.9 s] SEEN      score 0.54 · to the left -0.9° · distance 1.31 m
[ 55.9 s] APPROACH  moving forward 0.15 m
[ 57.9 s] SEEN      score 0.50 · to the left -0.9° · distance 0.91 m
[ 57.9 s] ARRIVED   stopped 0.91 m in front of it
Scoring (ground truth): robot (5.59, -2.81).  In the facing direction, consultation table 1: 0.85 m to the edge,  1.1° off that direction
```

- Neither a map nor Nav2 was used. At first the table was not visible, so the robot turned 25°. Once it was visible, the robot turned toward it and approached in two steps.
- It was told to stop 1 m in front, and it stopped 0.85 m from the edge of the table. The heading is within 1.1°.

### Code: look, move, look again

```python
seen = look()
if seen is None:
    robot.turn(SEARCH_TURN)                      # if nothing is found, turn 25° and look again
    continue
score, bearing, distance = seen
if abs(bearing) > AIM_TOLERANCE:
    robot.turn(bearing)                          # turn so that it comes to the center of the image
    continue
if distance <= args.stop + 0.03:
    break
robot.drive(min((distance - args.stop) * 0.5, STEP_LIMIT))       # go only half of the remaining distance
```

- It does not look while moving. One image takes 0.5 s, so it stands and looks, moves a little, and looks again.
- It goes only half of the remaining distance. This keeps it from overshooting in one step even when the distance is wrong.
- The bearing is how far the center of the box is from the center of the image (`atan2(cx - u, fx)`).

### What was seen while fixing: the distance to the table

| Value picked from the distances inside the box | Distance to the edge of the table when stopped |
|---|---|
| Median of the center part (like the cups of Lesson 47) | 0.49 m |
| Value at 20 % from the near side | 0.84 ~ 0.85 m |

- At first the median was used, like for the cups of Lesson 47. The distances read jumped around, 2.37 → 1.67 → 0.65 m, and the robot approached to 0.49 m instead of 1 m.
- A table is empty between its legs, so a lot of the background behind it gets into the box. Unlike a solid object such as a cup, the median becomes the distance of the background.
- With the value from the near side, the distances read decreased evenly. `--median` shows the old way.

### Without the depth sensor

```bash
~/yolo_venv/bin/python 54_pl2m_models/find_go.py "a round white table" --no-depth
```

| What measures the distance | Three runs, distance to the edge of the table | Heading | Time taken |
|---|---|---|---|
| Depth sensor | 0.84 · 0.85 · 0.85 m | 0.1 ~ 1.5° | 16 s |
| Guess from the color image (`--no-depth`) | 0.83 · 0.83 · 0.84 m | 0.6 ~ 1.6° | 17 s |

- Even with the distance guessed from the color image, the robot stopped at the same place. The 20 % error seen in section 4 is for far away, and since it measures again as it approaches, there is no difference at the end.
- Approaching only needs the distance to be roughly right. It is different from picking.

### Going to the wrong thing

```bash
~/yolo_venv/bin/python 54_pl2m_models/find_go.py "a pink table"
```

```text
[ 21.5 s] ARRIVED   stopped 0.92 m in front of it
Scoring (ground truth): robot (5.59, -2.81).  In the facing direction, drink stand: 2.18 m to the edge,  22.9° off that direction
```

- It was told to find the drink stand with the pink top, but it went to the same place as above, that is, in front of the consultation table. The drink stand is 2.18 m away.
- The picture shows why. The drink stand is almost hidden behind a person in pink clothes, and the highest score for `a pink table` (0.26) is a box covering the whole lower part of the image. In the run of the video the scores on the way were 0.35 ~ 0.38, and the robot went to the same wrong place.
- The program said "ARRIVED". Whether what it found is right is something this program cannot know.

## 6. Things to Try

### Change it yourself

- Find other names with `try_models.py --only find --find "a person" "a chair"`.
- Change the English question with `try_models.py --ask "question"` and look for ones it gets wrong.
- Make it stop farther away with `find_go.py "a round white table" --stop 1.5`.
- Raise `--score` of `find_go.py` to 0.4 and try `"a pink table"` again.

## 7. Summary

### What to remember

- Downloaded models are used right away without training: find by name, ask in words, distance guess, what each pixel is.
- The position of a cup found by name was as accurate as with the trained model. In return it takes 0.5 s per image and sometimes finds something else that looks similar.
- The answers of the model you ask in words are plausibly wrong. There were three cups and it said 0.
- The distance guess is enough for approaching and not enough for picking.
- A slow model is used by standing and looking, moving, and looking again.

### Limits

- Obstacles are not avoided on the way. If a person or furniture is in the way, the robot hits it. Connecting this to Nav2 was not done.
- There is no step that checks whether what was found is right. It is exactly what was seen with "a pink table".
- Each model was looked at with one image and a few questions. The accuracy was not measured over many images.
- Because the person models are capsules, the models sometimes did not see them as people. It may be different with real images. This was not tried.
- The Rerun screen of the official course was not used.
