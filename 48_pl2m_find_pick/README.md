# 48. Picking the Found Cup: Picking and Carrying from the Position Seen by the Camera, Without a Coordinate Table — Command Sheet

- This sheet collects the terminal commands typed in the video and their expected output, in order. It follows [47. Finding Cups with the Head Camera](../47_pl2m_vision/README.md).

| File |
|---|
| [find_pick.py](find_pick.py) |
| [reach_map.py](reach_map.py) |

## 1. Look, Then Move

### The result of this lesson

- Three cups are placed anywhere in the front row of the drink station. The robot sets off without knowing where the cups are.
- It stands in front of the drink station, finds the cup with the head camera, and decides where to stand and which arm to use from that position. After docking it looks again and picks.

### What changes from Lesson 46

| | Lesson 46 | This lesson |
|---|---|---|
| Cup position | Computed from the coordinate table + the values docking reports | Seen by the camera after docking |
| Picking arm · side offset | Decided from the coordinate table | Decided from the cup position seen from where Nav2 arrived |
| Other cups | Not reported to MoveIt | What is seen is reported as objects to avoid |
| Place position | Assumed empty | Looked at before putting the cup down |
| Cup out of reach | Not handled | Gives up before moving the arm |

- The code that drives the base and moves the arms is that of Lesson 46 as it is. Only the place that decides the cup position changes.
- The cup detector node is the one from Lesson 47, used as it is.

### One more mode

| LOOK | When | What it decides |
|---|---|---|
| First | After arriving in front of the drink station with Nav2 | The picking arm and the side offset. Gives up if the cup is out of reach |
| Second | After docking at the drink station | The cup position and the other cups to avoid |
| Third | After docking at the consultation table | Whether the place position is empty |

- LOOK is a mode in which neither the base nor the arms move. It collects five images taken after stopping and uses the average.
- The three together take 2.1 s. The whole mission takes 167 s.

### What we build

| File | Where it runs | What it does |
|---|---|---|
| `find_pick.py` | ROS 2 | The Lesson 46 mission with LOOK added |
| `reach_map.py` | ROS 2 | Measures the reach of the arms |

- The simulator is `pl2m_vision.py` from Lesson 47. `mission.py` from Lesson 46 got two places where parts can be swapped (section 7).

## 2. Launching

### Terminal 1: Isaac Sim

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --shuffle 4 --front
```

```text
Ready: start position home (5.300, -3.200, 0.0°), head camera 640 × 480. Press Ctrl+C to quit
Cups: cup_pink (7.513, -1.745),  cup_blue (7.867, -1.710),  cup_yellow (7.669, -1.736)
```

- `--shuffle 4` places the cups at random. With `--front` they go only in the front row of the drink station (6 ~ 11 cm from the front). That is the depth the arms reach (section 3).
- To watch in a window, add `--gui --view booth`.

### Terminals 2 ~ 5: arms and base

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
python3 41_pl2m_ros2/trajectory_server.py &
ros2 launch 42_pl2m_moveit/moveit.launch.py rviz:=false &
ros2 launch 44_pl2m_nav/nav2.launch.py rsp:=false rviz:=false &
ros2 launch 45_pl2m_dock/dock.launch.py rsp:=false
```

- Same as Lesson 46: the trajectory server, MoveIt, Nav2 and the marker detector node.
- It is ready when `You can start planning now!` and `Managed nodes are active` appear.

### Terminal 6: cup detector node

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
~/yolo_venv/bin/python 47_pl2m_vision/cup_detector.py
```

- This is the node from Lesson 47. The model trained in Lesson 47 (`work/cup_train/cups/weights/best.pt`) must exist.

### Terminal 7: mission

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
python3 48_pl2m_find_pick/find_pick.py --cup cup_yellow
```

```text
[   115.7s] ARM    → NAV2   (Nav2 driving)  drink station front (7.65, -2.82, 90°) is the goal
            Nav2: arrived (11.6 s). Arrival error 14.6 cm · -7.2° (scored with ground truth)
[   127.4s] NAV2   → LOOK   (find cups)  Standing, looking at the markers and cup_yellow
            cup_yellow: score 0.89, robot frame ahead 1.128 · left -0.019 m.  Where I stand: 1.059 m to the face · axis -0.136 m to the left · skewed +6.9°
            → The cup is -1.8 cm to the left of the axis, 5.9 cm in from the table front
            → Picking with the right arm. Docking off to the side, where the axis is -6 cm to the left
[   128.7s] LOOK   → SETTLE (stop check)  Check that Nav2 has finished and the base has stopped
[   129.8s] SEARCH → ALIGN  (sideways move)  Off the standing position (axis -6 cm to the left) by 9.1 cm (limit 2 cm): sideways move
[   156.1s] BLIND  → DOCKED (docked)  Face taken as 0.43 m away, axis to the left by -0.061 m, angle to be parallel to the axis -1.0°
[   156.4s] DOCKED → LOOK   (find cups)  Looking again from the docked position
            cup_yellow: score 0.94, robot frame ahead 0.494 · left -0.088 · height 0.795 m.  Reported 2 other cup(s) as objects to avoid
[   156.8s] LOOK   → ARM    (arm work)  Base is standing still. Picking cup_yellow
            Pre-pick check: carry pose ↔ cup ↔ pre-grasp position connect in straight lines. Going to the arm configuration at that end
            Gripped: fingers stopped at 27.4 mm. Told the robot about 0.2 kg
```

- Only the name of the cup is given. No position is given.
- The first LOOK saw the yellow cup 1.8 cm to the right of the axis. So close to the middle, neither arm reaches it. So the robot decided to stand 6 cm off to the left and pick with the right arm. In the LOOK after docking the cup appeared 8.8 cm to the right of the robot, and it was picked at that position.

### Placing and coming back

```text
[   237.9s] BLIND  → DOCKED (docked)  Face taken as 0.43 m away, axis to the left by +0.000 m, angle to be parallel to the axis +0.8°
[   238.1s] DOCKED → LOOK   (find cups)  Checking that the place position is empty
            The place position is empty
[   238.5s] LOOK   → ARM    (arm work)  Base is standing still. Placing cup_yellow straight in front of the right arm
            Place position: robot frame ahead 0.517 · left -0.143 · height of the cup center 0.765 m
            Placed: opened the gripper and set the weight told to the robot back to 0 kg
[   260.3s] ARM    → UNDOCK (backing away)  Back 0.75 m by odometry
[   271.1s] UNDOCK → NAV2   (Nav2 driving)  start position (5.30, -3.20, 0°) is the goal
[   281.9s] NAV2   → IDLE   (waiting)  Mission done
```

```text
Cups at the end: cup_pink (7.513, -1.745) height 0.795 m · tilt 0°,  cup_blue (7.867, -1.710) height 0.795 m · tilt 0°,  cup_yellow (6.077, -2.050) height 0.765 m · tilt 0°
```

- The upper block is the later part of the mission; the lower one is the ground truth of the cups that the simulator prints when it ends. The yellow cup stands 7 mm from the right-arm position (6.07, -2.05) of consultation table 1.

## 3. The Reach of the Arms

### Terminal: measuring

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked     # relaunch terminal 1 like this
python3 41_pl2m_ros2/trajectory_server.py &                                    # relaunch the trajectory server and MoveIt too
ros2 launch 42_pl2m_moveit/moveit.launch.py rviz:=false
python3 48_pl2m_find_pick/reach_map.py                                         # terminal 7
```

```text
Across: left +0.30 m → -0.30 m (3 cm steps)
ahead 0.46 m   left arm OOOOOO...............   right arm ...............OOOO..
ahead 0.49 m   left arm OOOOOOOOOOO..........   right arm ...........OOOOOOOO..
ahead 0.52 m   left arm OOOOOOOOOO...........   right arm ...........OOOOOOOO..
ahead 0.55 m   left arm .OOOOOOOO............   right arm ............OOOOOOO..
ahead 0.58 m   left arm .....................   right arm .....................
```

- It assumes the cup is at some position relative to the robot and asks MoveIt the "pre-pick check" of Lesson 46. The arms do not move.
- Stop everything of section 2 first, and start the trajectory server and MoveIt again after the simulator. When only the simulator was restarted, the simulation time went back to zero under a running MoveIt, and the map came out almost empty (the right arm reached nothing).
- A position gets `O` if the carry pose, the cup and the pre-grasp position connect in straight lines.
- To place cups anywhere, you first need to know how far the arms can pick.

### A finer measurement

- This was measured in steps of 1 cm fore-aft and 2 cm sideways (`--step 0.01 0.02`).
- Fore-aft, the range is 0.48 ~ 0.55 m ahead of the robot. That corresponds to 5 ~ 12 cm in from the table front. Of the 42 cm depth of the drink station, only a part at the front is reachable.
- Sideways, it is 6 ~ 26 cm from the robot center. Close to the middle, neither arm reaches.

### The values written in the code

```python
REACH_DEPTH = (0.05, 0.12)         # the cup center is this far in from the table front (the marker face) [m]
REACH_SIDE = (0.08, 0.24)          # the cup is this far from the robot center toward the picking arm [m]
MAX_STEP = 0.12                    # limit of the side offset [m]
```

- Sideways, 2 cm was taken off each end of the measured range. That is because docking can be off by up to 2 cm sideways (Lesson 46).
- The dashed rectangle in the figure is these values.

## 4. The First LOOK: Deciding Where to Stand

### It looks at two things

| What it looks at | Camera | What it learns |
|---|---|---|
| Two markers | Front camera | Where I stand relative to the station (along · side · turn of Lesson 45) |
| Cup | Head camera | Where the cup is relative to me (Lesson 47) |

- Combining the two gives where the cup is on the station. The arm and the standing position are decided from this.
- The position where Nav2 arrives is off by about 10 cm · 10°. Knowing the cup only relative to the robot does not tell where it will be after docking.

### Formula

- The first line rotates the position the robot saw to be parallel to the station axis. The second line subtracts the distance to the marker face and the sideways offset.
- The third line is the position after docking. Standing aim off the axis makes the cup appear shifted sideways by that much.

### Code

```python
along, side, turn = station_geometry(base.find_markers(offsets), offsets)
(x, y, _), score = self.checked(self.look(), cup, STATIONS[station]["top"])
ahead, left = x * math.cos(turn) + y * math.sin(turn), -x * math.sin(turn) + y * math.cos(turn)
left, depth = left - side, ahead - along
```

- `station_geometry` is the function from Lesson 45. The same values docking uses are computed once here in advance.
- `self.look()` collects the cup positions from five images taken after stopping and averages them.

### How accurate are the values seen from afar

| Mission | Left of the axis: seen | Ground truth | In from the front: seen | Ground truth |
|---|---|---|---|---|
| The mission of section 2 (shuffle 4 · yellow) | -1.8 cm | -1.9 cm | 5.9 cm | 6.9 cm |
| Shuffle 2 · blue | +23.4 cm | +23.1 cm | 4.9 cm | 5.9 cm |
| Shuffle 3 · yellow | +25.5 cm | +25.3 cm | 9.6 cm | 10.4 cm |
| Shuffle 4 · pink | +13.8 cm | +13.7 cm | 5.3 cm | 6.0 cm |
| Shuffle 5 · blue | -15.2 cm | -15.4 cm | 9.3 cm | 10.2 cm |
| Shuffle 6 · yellow | +26.2 cm | +26.0 cm | 8.0 cm | 8.8 cm |
| On the axis · blue | +0.1 cm | 0.0 cm | 7.6 cm | 8.5 cm |

- Sideways it is right within 3 mm. The depth comes out 0.7 ~ 1.2 cm shallow.
- The depth error comes from the markers. The marker face 1.05 m away was measured 1.2 ~ 1.4 cm too far. The cup position is within 3 mm, as seen in Lesson 47.
- So from afar the depth gets 2 cm of slack (`FAR_SLACK`). Only cups that are clearly out of range are rejected here.

## 5. The Arm and the Side Offset

### The rule

- The horizontal axis is the cup position, the vertical axis is the side offset. The color of the line is the picking arm.
- If the cup is within that arm's range (8 ~ 24 cm), the robot does not step aside (the flat part). If it is outside, the robot steps aside so the cup comes to the end of the range (the sloped part).
- If both arms work, the one that needs the smaller move is chosen.

### Code

```python
for arm, sign in (("left", 1.0), ("right", -1.0)):
    toward = sign * left                                                          # distance of the cup toward that arm when standing on the axis
    aim = sign * min(max(toward, REACH_SIDE[0]), REACH_SIDE[1]) - left
    if low - 1e-6 <= aim <= high + 1e-6:
        choices.append((abs(aim), arm, aim))
_, arm, aim = min(choices)
```

- `left` is the value from section 4. `low` · `high` are the range of possible side offsets.
- If there is nothing to choose, it gives up with "neither arm reaches it".

### A person standing beside the robot

```python
for _, kind, center, size in people_near(station):
    ahead, left, _ = to_base(station, center)
    if kind == "cylinder" and -0.4 < ahead < 0.45:                                # only those beside the docked base
        side = "left" if left > 0 else "right"
        room[side] = min(room[side], max(0.0, abs(left) - size[0] - BODY_HALF - PERSON_GAP))
```

- A person model stands to the right of the drink station. The sideways move uses odometry only, so it cannot avoid the person.
- So toward the side where a person stands, the robot steps aside only as far as the gap allows. At the drink station that is 12 cm to the left and 4 cm to the right.
- This turns "step aside toward the side without a person" of Lesson 46 into a distance.

### A cup placed in the middle

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --cups cup_blue=7.65,-1.72 cup_pink=7.40,-1.72 cup_yellow=7.88,-1.72
python3 48_pl2m_find_pick/find_pick.py --cup cup_blue
```

```text
            → The cup is +0.1 cm to the left of the axis, 7.6 cm in from the table front
            → Picking with the right arm. Docking off to the side, where the axis is -8 cm to the left
            cup_blue: score 0.91, robot frame ahead 0.512 · left -0.078 · height 0.797 m.  Reported 2 other cup(s) as objects to avoid
```

- The blue cup was placed on the axis. The robot stood 8 cm off to the left and picked it with the right arm.
- After docking the cup appeared 7.8 cm to the right of the robot. That is 2 mm from the computed value (8 cm).
- If the same cup is moved 6 cm to the left, the robot stands 2 cm off to the right and picks with the left arm.

## 6. The Second LOOK: The Cup Position

### Why look again after docking

| | Computed from the values seen from afar | Looking again after docking |
|---|---|---|
| Errors that enter | Error of the far view + error of docking | Error of the near view |
| Size | Up to 1 cm in depth + 2 cm sideways | 2.0 ~ 3.3 mm |

- After docking the cup is 0.5 m ahead. The position seen here is directly the position relative to the robot.
- The docking error does not enter the cup position, because the cup was seen from the very spot where the robot stands.
- In the second mission of section 8, docking was off by 3.1 cm sideways. The cup appeared that much to the side (18.2 cm instead of the computed 14.6 cm) and was picked at that position.

### The values of seven runs

| Mission | Position seen by the camera (ahead, left) | Ground truth | Difference |
|---|---|---|---|
| The mission of section 2 (shuffle 4 · yellow) | (0.494, -0.088) | (0.497, -0.088) | 2.9 mm |
| Shuffle 2 · blue | (0.482, +0.238) | (0.485, +0.237) | 2.7 mm |
| Shuffle 3 · yellow | (0.535, +0.228) | (0.537, +0.227) | 2.3 mm |
| Shuffle 4 · pink | (0.483, +0.158) | (0.486, +0.157) | 3.3 mm |
| Shuffle 5 · blue | (0.525, -0.159) | (0.527, -0.160) | 2.2 mm |
| Shuffle 6 · yellow | (0.516, +0.243) | (0.518, +0.243) | 2.0 mm |
| On the axis · blue | (0.512, -0.078) | (0.515, -0.077) | 2.7 mm |

- The ground truth is computed from the cup and robot positions that the simulator reports. It is used only for scoring.

### Code: do not pick what cannot be trusted

```python
position, score = seen[cup]
off = position[2] - (top + CUP_HEIGHT / 2.0)
if score < MIN_SCORE or abs(off) > HEIGHT_TOLERANCE:
    raise ArmError(f"The position of {cup} cannot be trusted: score {score:.2f} ...")
```

- In Lesson 47, a cup occluded by another cup had its score drop to 0.59 and its height come out 3.4 cm too high.
- The cup stands on the tabletop, so its height is known in advance. If the score is below 0.7 or the height differs by more than 1.5 cm, the robot gives up.

### Code: other cups as objects to avoid

```python
self.others = [shape(name, "cylinder", tuple(float(v) for v in position), (CUP_DIAMETER / 2, CUP_HEIGHT))
               for name, (position, _) in seen.items() if name != cup and name in CUPS]
```

- In Lesson 46 the cups were at fixed positions 15 cm apart, so they did not have to be reported. When they are placed anywhere, another cup can be in the path of the arm.
- The other cups seen in the same images are put into MoveIt as cylinders. The pre-pick check then also checks collisions with these cups.

## 7. The Places Opened in the Lesson 46 Code

### Two places to swap

```python
def choose_arm(self, station, cup):
    return arm_and_aim(station, cup)

def cup_position(self, station, cup, where):
    return to_base(station, CUPS[cup], *where)
```

- In `mission.py` of Lesson 46, the two lines that decide the cup position were moved out into methods. What they do is the same as before.

### What this lesson changes

```python
class FindPick(Mission):
    def choose_arm(self, station, cup):
        return self.plan                                   # (arm, aim) decided by the first LOOK

    def cup_position(self, station, cup, where):
        return tuple(float(v) for v in self.target)        # the position seen by the second LOOK
```

- It inherits from `Mission` and changes only those two. The picking sequence, the pre-pick check and the placing motion run as the Lesson 46 code.
- The values docking reports (`where`) are used only to compute the furniture positions.

## 8. The Third LOOK and the Failure Cases

### If there is a cup at the place position

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --cups cup_pink=7.50,-1.72 cup_yellow=7.40,-1.72 cup_blue=7.80,-1.72
python3 48_pl2m_find_pick/find_pick.py --cup cup_pink
python3 48_pl2m_find_pick/find_pick.py --cup cup_yellow
```

```text
[   309.5s] DOCKED → LOOK   (find cups)  Checking that the place position is empty
[   309.9s] LOOK   → FAILED (failed)  cup_pink is at the place position (0.4 cm from it): not putting the cup down
```

- Both cups are picked with the left arm and would be placed at the same position on consultation table 1. The second mission gives up before placing.
- The robot stands at the docked position, still holding the cup. Choosing another position is not implemented.

### A cup out of reach

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --cups cup_pink=7.55,-1.58
python3 48_pl2m_find_pick/find_pick.py --cup cup_pink
```

```text
            → The cup is +10.1 cm to the left of the axis, 21.6 cm in from the table front
[    22.1s] LOOK   → FAILED (failed)  The cup is 21.6 cm in from the table front: the arms reach 5 ~ 12 cm
```

- It gives up at the first LOOK. It neither docks nor moves the arm.

### An occluded cup

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --start drinks --docked --cups cup_blue=7.50,-1.752 cup_pink=7.50,-1.69
python3 48_pl2m_find_pick/find_pick.py --only pick --cup cup_pink
```

```text
[     7.3s] IDLE   → LOOK   (find cups)  Looking from the docked position
[     8.6s] LOOK   → FAILED (failed)  The position of cup_pink cannot be trusted: score 0.78 (limit 0.7), height +24 mm from a cup standing on the tabletop (limit ±15 mm). It may be occluded
```

- The pink cup was placed 6 cm behind the blue cup, and the robot was told only to pick from the docked position (`--only pick`).
- The score, 0.78, was above the limit, but the height came out 2.4 cm too high and that caught it. Looking at the score alone would have sent the hand to a wrong position.

### If the front cup is cleared first

```bash
~/isaacsim/python.sh 47_pl2m_vision/pl2m_vision.py --cups cup_blue=7.50,-1.752 cup_pink=7.50,-1.69
python3 48_pl2m_find_pick/find_pick.py --cup cup_blue --to consult_2
python3 48_pl2m_find_pick/find_pick.py --cup cup_pink
```

```text
            The position of cup_pink appears to overlap cup_blue (centers 3.4 cm apart, score 0.71): treated as occluded behind it and reported 2.4 cm farther back
            cup_blue: score 0.90, robot frame ahead 0.477 · left +0.152 · height 0.798 m.  Reported 2 other cup(s) as objects to avoid
            Gripped: fingers stopped at 27.4 mm. Told the robot about 0.2 kg
...
            cup_pink: score 0.89, robot frame ahead 0.541 · left +0.182 · height 0.795 m.  Reported 1 other cup(s) as objects to avoid
            Gripped: fingers stopped at 27.4 mm. Told the robot about 0.2 kg
```

- The upper three lines are the first mission (blue cup), the lower two the second mission (pink cup). After the blue cup was cleared, the pink cup was seen with a score of 0.89 and picked as it was.

### A failure seen while fixing this: cups that appear to overlap

```text
            Gripped: fingers stopped at 27.4 mm. Told the robot about 0.2 kg
[    67.0s] ARM    → FAILED (failed)  Lift: only 0 % of the straight line is reachable (collision: cup_blue × cup_pink)
```

- At first, the first mission above stopped here after gripping the blue cup. The position of the pink cup occluded behind it came out 3.3 cm too far forward, so the cylinder added as an object to avoid overlapped the blue cup.
- Cups cannot overlap each other. If they appear to overlap, the occluded one is wrong.

### Code: back until they no longer overlap

```python
ux, uy = x - HEAD_CAMERA[0], y - HEAD_CAMERA[1]                               # direction from the camera to that cup
...
reach = -along + math.sqrt(max(0.0, along * along - (bx * bx + by * by) + (CUP_DIAMETER + 0.005) ** 2))
x, y, z = HEAD_CAMERA[0] + reach * ux, HEAD_CAMERA[1] + reach * uy, top + CUP_HEIGHT / 2.0
```

- A cup that appears to overlap the cup to pick is moved back along the direction seen from the camera, until it is 5.5 cm from the cup to pick, and reported there (`untangle`). Its height is set on the tabletop.
- In the case above it was moved 2.4 cm. The moved position differs from the ground truth by 1.1 cm. Before the move it was 3.5 cm.

## 9. Repeating It

### Eight runs

| Cup positions | Cup to pick | Arm · side offset | Result | Distance between the placed position and the goal |
|---|---|---|---|---|
| Shuffle 2 | Blue | Left arm · 0 | Placed | 9 mm |
| Shuffle 3 | Yellow | Left arm · 2 cm to the left | Placed | 3 mm |
| Shuffle 4 | Pink | Left arm · 0 | Placed | 7 mm |
| Shuffle 4 | Yellow | Right arm · 6 cm to the left | Placed | 7 mm |
| Shuffle 5 | Blue | Right arm · 0 | Placed | 4 mm |
| Shuffle 6 | Yellow | Left arm · 2 cm to the left | Placed | 8 mm |
| On the axis | Blue | Right arm · 8 cm to the left | Placed | 8 mm |
| 6 cm left of the axis | Blue | Left arm · 2 cm to the right | Placed | 7 mm |

- All eight runs picked and placed the cup. The placed position is 3 ~ 9 mm from the goal. One run took 149 ~ 180 s.
- Compared with Lesson 46, which picked from the coordinate table (six runs, 0 ~ 4 mm, 145 ~ 165 s), the placed position is a few mm farther off. The cause was not investigated.

## 10. Things to Try

### Change it yourself

- Change the number of `--shuffle` and carry the three cups one after another.
- Launch without `--front` and see at which cup it gives up with "out of reach".
- Widen `REACH_SIDE` in `find_pick.py` to (0.02, 0.24) and watch the pre-pick check fail for a cup close to the middle.
- Measure the reach at the consultation table with `reach_map.py --station consult_1`.

## 11. Summary

### What to remember

- Look before moving. Use only images taken after stopping, and use the average of several.
- The values seen from afar decide where to stand; the values seen up close are used to pick. The values seen up close do not contain the docking error.
- Measure the reach of the arms and write it down as numbers. For cups outside it, give up before moving the arm.
- Report everything seen to MoveIt. Not only the cup to pick but also the cups beside it are objects to avoid.
- Do not use detections with a low score or a height that does not fit.

### Limits

- Only cups placed in a 7 cm wide strip at the front of the 42 cm deep drink station are picked. Cups farther in need an approach from another side or a different arm posture. This was not tried.
- If the place position is occupied, the robot gives up. It does not look for an empty position to place the cup.
- For an occluded cup, a person has to command clearing the front cup first. The robot does not decide the order.
- The positions of the furniture and the people are still read from a table (`layout.py`). Only the cups are seen by the camera.
- The depth image of the simulator has no noise (Lesson 47).
