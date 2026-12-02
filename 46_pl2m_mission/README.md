# 46. Picking Up and Carrying a Cup: Linking Nav2 · Docking · the Arm with Modes — Command Sheet

- This page collects the terminal commands typed in the video and their expected output, in order. It follows [45. Docking with ArUco Markers](../45_pl2m_dock/README.md).

| File |
|---|
| [layout.py](layout.py) |
| [mission.py](mission.py) |
| [pl2m_mission.py](pl2m_mission.py) |

## 1. Linking Three Things

### Result of This Lesson

- PL-2M goes to the drink station, picks the yellow cup with its right arm, carries it to a consultation table, puts it down, and returns to the start position. It takes about 3 minutes.
- The text at the top of the screen is the mode at that moment.
- The first version of the mission worked only for the pink cup with the left arm, and the lifted cup sometimes tilted in the hand. Sections 6 ~ 7 and 9 show how the reasons were found and fixed.

### What We Have Built So Far

| Lesson | What was built | Mode in this lesson |
|---|---|---|
| 43 | The standing robot picks a cup | ARM |
| 44 | Goes to the front of a station with Nav2 | NAV2 |
| 45 | Looks at the markers and stands precisely at the table | SETTLE ~ UNDOCK |

- Each of the three works on its own. This lesson links them into one mission.
- Most of the linking work comes up where the mode changes. What is checked before moving on, and what is handed over.

### Order of the Modes

- One more mode, ARM, is added to the diagram of Lesson 45. After DOCKED the arm works, and the robot backs away only when that is done.
- One mission goes around this loop twice. Once at the drink station (pick) and once at the consultation table (place).

### What Is Handed Over Between Modes

| Transition | What is checked | What is handed over |
|---|---|---|
| NAV2 → docking | Has Nav2 finished, has the base stopped | Nothing. Docking measures the markers again from scratch |
| docking → ARM | Has the base stopped | Standing position: 0.43 m to the marker face, side, turn |
| During ARM | Is the base in place (5 mm · 0.5° by odometry) | Keeps using the values it was handed |
| ARM → UNDOCK | Is the arm in the carry pose | Nothing |
| UNDOCK → NAV2 | Has it backed away 0.75 m | Nothing. Nav2 looks up its own position on the map again |

- Values are handed over in only one place. The standing position that docking hands to the arm.
- Everywhere else the result of the previous mode is not trusted but measured anew. So the error of an earlier mode does not pile up later.

### What We Build

| File | Where it runs | What it does |
|---|---|---|
| `layout.py` | ROS 2 | Where in the booth the cups · place positions · furniture · people standing nearby are |
| `pl2m_mission.py` | Isaac Sim | Combines the scenes of Lessons 43 · 44 · 45 |
| `mission.py` | ROS 2 | Drives the base (`Docker` of Lesson 45) and the arm (`Picker` of Lesson 43) according to the mode |

- Six terminals are used. Isaac Sim, the trajectory server, MoveIt, Nav2, the marker-finding node, and one for typing commands.

## 2. Launching

### Terminal 1: Isaac Sim

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py
```

```text
Ready: start position home (5.300, -3.200, 0.0°), cup 0.2 kg. Press Ctrl+C to quit
```

- This scene has the booth, markers, camera and lidar, plus the gripping settings of Lesson 43. Add `--gui` to view it in a window.

### Terminals 2 · 3: Arm

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
python3 41_pl2m_ros2/trajectory_server.py &
ros2 launch 42_pl2m_moveit/moveit.launch.py rviz:=false
```

- These are the trajectory server of Lesson 41 and MoveIt of Lesson 42. They are ready when `You can start planning now!` appears.
- This launch file starts `robot_state_publisher`. So the two below are given `rsp:=false`.

### Terminals 4 · 5: Base

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
ros2 launch 44_pl2m_nav/nav2.launch.py rsp:=false rviz:=false &
ros2 launch 45_pl2m_dock/dock.launch.py rsp:=false
```

- These are Nav2 of Lesson 44 and the marker-finding node of Lesson 45. They are ready when `Managed nodes are active` appears.
- If `Managed nodes are active` does not appear within about 30 seconds, stop Nav2 with Ctrl+C and launch it again. While recording the video it once stopped after `failed to send response to /map_server/change_state (timeout)` and never became active; started again, it was ready in 5 seconds. This is the startup problem seen in Lesson 35.

### Code: What Is Combined into the Scene

```python
def prepare_grasp(stage, mesh_fingers=False):
    grasp.set_finger_friction(stage, CUP_FRICTION)          # each finger its own collision shape + friction 1.2
    grasp.stiffen_mimic(stage)                              # couple the second finger stiffly
    grasp.add_payload_subscriber()                          # /payload: weight in the hand
    if not mesh_fingers:
        add_finger_pads(stage)                              # pad with a flat inner face
```

- It calls the scene-building function of Lesson 45 as it is and adds the gripping settings of Lesson 43 on top. The only new thing is the finger pads (section 9).
- Gravity compensation is the one from Lesson 43, which includes the weight in the hand.

## 3. One Mission

### Terminal 6: Go to the Drink Station and Dock

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
python3 46_pl2m_mission/mission.py
```

```text
[    10.4s] IDLE   → ARM    (arm work)  Both arms to the travel pose (transport)
[    10.9s] ARM    → NAV2   (Nav2 driving)  drink station front (7.65, -2.82, 90°) is the goal
            Nav2: arrived (10.9 s). Arrival error 16.6 cm · -8.5° (scored with ground truth)
[    22.0s] NAV2   → SETTLE (stop check)  Check that Nav2 has finished and the base has stopped
[    23.0s] SETTLE → SEARCH (marker search)  Markers [0, 1]: searching
            Markers [0, 1]: face at 1.079 m, axis to the left by -0.141 m, angle to turn +7.7°
[    23.2s] SEARCH → ALIGN  (sideways move)  Off the axis by 14.1 cm (limit 2 cm): sideways move
[    40.5s] SEARCH → SERVO  (approach by markers)  By the markers until the face is at 0.80 m
[    51.2s] BLIND  → DOCKED (docked)  Face taken as 0.43 m away, axis to the left by -0.006 m, angle to be parallel to the axis -0.2°
            Score (ground truth): standing position is off by +2.7 mm front-back · +9.7 mm left-right · -0.23° in heading
```

- The flow is the same as in Lesson 45. Putting the arms in the travel pose at the very start is added, and the limit for the sideways move went down from 5 cm to 2 cm (section 6). Some lines of the output are left out.
- When docking finishes, the value the robot knows is side -0.006 m. The axis is 6 mm to the right, which means the robot stands 6 mm to the left of the axis. The ground truth was 9.7 mm.

### Pick and Go to the Consultation Table

```text
[    51.4s] DOCKED → ARM    (arm work)  Base is standing still. Picking cup_pink
            cup_pink: robot frame ahead 0.515 · left +0.143 · height 0.795 m  →  left arm
            Pre-pick check: carry pose ↔ cup ↔ pre-grasp position connect in straight lines. Going to the arm configuration at that end
            Gripped: fingers stopped at 27.4 mm. Told the robot about 0.2 kg
            At the carry position: arm configuration differs from the carry pose by 2.1° at the largest joint
[    74.0s] ARM    → UNDOCK (backing away)  Back 0.75 m by odometry
[    84.8s] UNDOCK → NAV2   (Nav2 driving)  consultation table 1 front (4.96, -1.90, 0°) is the goal
            Nav2 is 14 cm from the goal (estimate) and has not advanced for 5 s: canceling the goal
            Nav2: stopped near (18.9 s). Arrival error 11.3 cm · +0.8° (scored with ground truth)
[   104.9s] SEARCH → ALIGN  (sideways move)  Off the axis by 3.6 cm (limit 2 cm): sideways move
[   128.6s] BLIND  → DOCKED (docked)  Face taken as 0.43 m away, axis to the left by +0.000 m, angle to be parallel to the axis -1.1°
            Score (ground truth): standing position is off by +1.5 mm front-back · +2.8 mm left-right · +0.81° in heading
```

- The cup position "left +0.143" is computed from the cup being 0.15 m to the left of the axis, with the values handed over by docking (-0.006 m · -0.2°) put in.
- The robot backs away holding the cup, goes with Nav2, and docks again. Meanwhile the arm stays in the carry pose.
- This time Nav2 stopped advancing near the goal, so the goal was canceled under the condition of Lesson 45 and docking took over. Docking fixed it with one sideways move.

### Place and Come Back

```text
[   128.8s] DOCKED → ARM    (arm work)  Base is standing still. Placing cup_pink straight in front of the left arm
            Place position: robot frame ahead 0.518 · left +0.140 · height of the cup center 0.765 m
            Placed: opened the gripper and set the weight told to the robot back to 0 kg
[   151.2s] ARM    → UNDOCK (backing away)  Back 0.75 m by odometry
[   162.1s] UNDOCK → NAV2   (Nav2 driving)  start position (5.30, -3.20, 0°) is the goal
            Nav2: arrived (9.4 s). Arrival error 19.6 cm · -7.4° (scored with ground truth)
[   171.7s] NAV2   → IDLE   (waiting)  Mission done
```

- If the robot stood perfectly square, the place position would be ahead 0.515 · left 0.151 m. With the values handed over by docking (+0.000 m · -1.1°) put in, it became 0.518 · 0.140 m.
- One mission took 161 s (it started at 10 s and ended at 172 s).
- In the run recorded for the video (December 2, 2026) the mission took 145 s. Nav2 arrived all three times (14.7 cm · 9.0 cm · 12.6 cm off), docking at the drink station needed one sideways move and at the consultation table none, and the pink cup ended at (6.069, -1.750), 1 mm from the intended position.

### Where the Cup Was Placed

```text
Cups at the end: cup_pink (6.071, -1.750) height 0.765 m · tilt 0°,  cup_blue (7.650, -1.720) height 0.795 m · tilt 0°,  cup_yellow (7.800, -1.720) height 0.795 m · tilt 0°
```

- These are the cup positions reported by the simulator in terminal 1 when it exits. The pink cup stands on the consultation table (height 0.765 m).
- The intended position was (6.070, -1.750). It was placed 1 mm off.
- Nav2 stopped 11 ~ 17 cm off twice, yet the cup was placed 1 mm off. Docking fills that gap.

### Timeline

- The top row is the mode, and below it is who is moving the robot at that time. Nav2, the docking program and the arm take over in turn. They never overlap.
- The third row is the base speed. It is 0 while the arm works (light purple). During those 23 s · 22 s the base moved 0.1 mm.
- The bottom row is the cup height. It is lifted at 68 s and placed on the table at 136 s.

### The Path Taken

- The blue line is the leg driven with Nav2. It ends 1 m in front of the station.
- From there to the table, and backing away from the table, the legs are orange (markers) and green (odometry).
- In time, Nav2 takes 40 s, docking 54 s, the arm 46 s, and backing away 22 s. Of the docking time, 32 s is sideways moves.

## 4. Docking → Arm: Computing Positions from the Handed-Over Values

### Formula

- The arm needs to know where the cup is relative to the robot. Where the cup is in the booth is known in advance, and docking reports where the robot stands in front of the table.
- side and turn (t) are the values handed over by the docking of Lesson 45. If both are 0, the robot stands square on the axis.

### Code

```python
def to_base(station, point, side=0.0, turn=0.0):
    x0, y0, yaw = docked_pose(station)
    dx, dy = point[0] - x0, point[1] - y0
    ahead = dx * math.cos(yaw) + dy * math.sin(yaw)                  # ahead along the axis
    left = -dx * math.sin(yaw) + dy * math.cos(yaw) + side           # left of the axis + how far the robot is off the axis
    return ahead * math.cos(turn) - left * math.sin(turn), ahead * math.sin(turn) + left * math.cos(turn), point[2]
```

- It converts a point in the booth frame to (ahead, left, height) relative to the docked robot. This function is used for the cups · place positions · furniture alike.
- The height is used as it is. The robot's reference (`base_footprint`) is on the floor, and in the booth frame the floor is at height 0 too.

### Code: What Is Where at Each Station

```python
CUPS = {                                      # cups on the drink station: center (x, y, z)
    "cup_pink":   (7.50, -1.72, 0.795),
    "cup_blue":   (7.65, -1.72, 0.795),
    "cup_yellow": (7.80, -1.72, 0.795),
}
PLACE = {"from_edge": 0.09, "lateral": 0.15, "drop_z": 0.004}
```

- The positions of the cups and the place positions are taken as fixed. The cup positions are the values of the original.
- The place position is straight in front of the holding arm. 15 cm to the side of the axis, 9 cm in from the table edge. This was chosen differently from the original (section 5).
- This does not read the simulator's ground truth. If someone moves a cup, this program grips empty space. Finding cups with a camera is not done here.

### Code: Telling MoveIt About Furniture and People

```python
def add_furniture(self, station, where, more=()):
    items = []
    for name, kind, center, size in FURNITURE[station] + ([] if self.ignore_people else people_near(station)):
        turned = kind == "box" and abs(math.sin(STATIONS[station]["goal"][2])) > 0.7       # when the robot faces ±y, the box's width and depth swap
        items.append(shape(name, kind, to_base(station, center, *where), (size[1], size[0], size[2]) if turned else size, yaw=where[1]))
    self.arm.apply(world=items + list(more))
```

- This is the same as reporting obstacles in Lesson 42. The difference is that positions are given relative to `base_footprint`.
- They are added when ARM mode starts and removed when it ends. When the robot goes to another table, that furniture is not there.
- Not only furniture but also the person models standing nearby are added. At first they were not, and that is why the right arm failed (section 6).

### Picking Without Docking

```bash
python3 46_pl2m_mission/mission.py --no-dock
```

```text
            Nav2: arrived (11.0 s). Arrival error 15.2 cm · -6.5° (scored with ground truth)
[    21.9s] NAV2   → SETTLE (stop check)  No docking: only checking that it has stopped
[    22.5s] SETTLE → BLIND  (straight by odometry)  Driving straight by odometry toward the drink station without looking at the markers
            Score (ground truth): standing position is off by -41.3 mm front-back · +82.3 mm left-right · -6.50° in heading
[    33.9s] BLIND  → ARM    (arm work)  Base is standing still. Picking cup_pink
            cup_pink: robot frame ahead 0.515 · left +0.150 · height 0.795 m  →  left arm
[    50.2s] ARM    → FAILED (failed)  Could not grip the cup: fingers stopped at 13.9 mm
```

- After arriving in front of the drink station with Nav2, the robot drove just 0.585 m forward by odometry without looking at the markers and tried to pick.
- The standing position was off by 8.2 cm left-right and 6.5° in heading. The arm did not know that, assumed the cup was at its fixed position, and reached out.
- The fingers closed to 13.9 mm in empty space. The cup was only pushed 6 mm and is still there. Without the values handed over by docking, the arm cannot work.

## 5. Arm: Pick and Place

### Checking Backward from the End

```python
way_back = [(back, y, lift), (x, y, lift), (x, y, tip_z), (x + GRASP["pre_offset_x"], y, tip_z)]
fraction, joint_names, path = self.plan_line(side, way_back, start=self.joints(side, "carry"))
if fraction < 0.999:
    raise ArmError(f"Pre-pick check: no straight line from the carry pose to the cup ...")
self.arm_to_joints(side, dict(zip(joint_names, path[-1])))
```

- Before moving the arm, the path after picking is planned backward. Starting from the arm configuration of the carry pose, in straight lines: up and back → above the cup → cup → pre-grasp position.
- If everything connects, the arm configuration at that end (the angles of the 7 joints) is used as the pre-grasp pose. Starting there, the arm can return to the carry pose by the same path after picking.
- Lesson 43 gave the pre-grasp position only as a hand tip pose. MoveIt chose the arm configuration each time, and whether the path to the carry pose would connect after picking was known only by trying.

### Code: Only Planning the Straight Line

```python
request.start_state.is_diff = True
if start:
    request.start_state.joint_state.name, request.start_state.joint_state.position = list(start), [float(v) for v in start.values()]
request.waypoints, request.max_step, request.avoid_collisions = [pose_at(*point) for point in points], 0.01, avoid
answer = self.arm.call(self.arm.cartesian, request)
```

- It is the same service as the straight-line path of Lesson 43 (`/compute_cartesian_path`). There are two differences.
- With joint angles in `start_state`, it computes "when the arm is in that configuration". The question can be asked without sending the arm there.
- The returned trajectory is not executed. Only `fraction` and the last point of the trajectory (the arm configuration at that end) are used.

### Code: Pick and Go to the Carry Pose

```python
self.straight(side, x, y, tip_z, "Approach")
position, _, _ = self.arm.grip(side, GRASP["close"])
self.arm.tell_payload(side, CUP_MASS)
self.arm.attach(side, cup)
self.straight(side, x, y, lift, "Lift")
self.straight(side, back, y, lift, "Pull back")
self.straight(side, *carry, "Pull to the carry position")
self.arm_to(side, "carry")
```

- The arm follows the checked path as it is. It approaches and grips, lifts 4 cm, pulls back, and pulls in toward the body into the carry pose (only part is shown).
- All are straight lines, so the hand orientation is kept and the cup stays upright. On reaching the carry position, the arm configuration matched the carry pose within 2°. The last line is a small motion that removes that difference.
- The weight in the hand, 0.2 kg, is told to the robot right after gripping (Lesson 43).

### Asking Why a Straight Line Is Cut Off

```python
cut, _, _ = self.plan_line(side, points, start)
free, names, path = self.plan_line(side, points, start, avoid=False)
if free < 0.9:
    at_limit = [name[-6:] for name, value in zip(names, path[-1]) if min(value - LIMITS[name][0], LIMITS[name][1] - value) < 0.03]
    return "joint limit: " + ", ".join(at_limit) if at_limit else "out of the arm's reach"
request.robot_state.joint_state.position = path[min(len(path) - 1, int(cut * len(path)) + 1)]
contacts = self.arm.call(self.validity, request).contacts
```

- `fraction` only says "it was cut off at so many %". Why it was cut off is found by asking two more times.
- It plans again with collision checking off. If it is still cut off, a joint cannot go further. It finds the joints that hit their limit at the last point.
- If it reaches the end, it was cut off by a collision. Asking `/check_state_validity` about the point after the cut tells what collides with what.

### Code: Place

```python
self.arm_to(side, "carry")
back = max(x + GRASP["retreat_x"], CARRY_TIP[0] + 0.03)
self.straight(side, back, y, tip_z + GRASP["lift_z"], "To behind the place position")
self.straight(side, x, y, tip_z + GRASP["lift_z"], "To above the place position")
self.lower(side, x, y, tip_z)
self.arm.grip(side, GRASP["open"])
```

- It is the same path as for picking. Carry position → up and behind the place position → above the place position → down. All are straight lines, so the cup stays upright.
- The gripper opens when the bottom of the cup is 4 mm above the tabletop. Then MoveIt is told that the cup has left the hand, and the weight told to the robot is set back to 0.
- Only the lowering leg (`lower`) turns off MoveIt's collision checking. The cup is on its way to touch the tabletop, and with checking on the path was sometimes cut off in the last 1 cm (two times out of nine).

### Why the Place Position Differs from the Original

| Place position (from the edge · to the side of the axis) | Number of pre-grasp poses | Straight all the way to placing | Straight from the carry pose |
|---|---|---|---|
| 5.5 cm · 0 cm (first position of the original) | 0 | 0 | 6 % |
| 5.5 cm · 10 cm (second position of the original) | 1 | 1 | 100 % |
| 5.5 cm · 15 cm | 7 | 7 | 100 % |
| 9 cm · 5 cm | 6 | 6 | 11 % |
| 9 cm · 10 cm | 7 | 7 | 100 % |
| **9 cm · 15 cm (this lesson)** | 12 | 12 | 100 % |

- These are the answers from MoveIt for each place position with the left arm, at the docked position at consultation table 1 (the arm does not move). For the right arm the positions that work and that do not were the same.
- The second column is the number of different arm configurations found for the hand tip pose 12 cm behind that position. The first position of the original had none, and the second had only one. The number found varies a little each time it is asked. It goes down the closer the position is to the axis.
- So the position was set straight in front of the holding arm, 9 cm in from the edge · 15 cm to the side of the axis. It works down to 10 cm to the side, so there is margin for the 2 cm docking error.

## 6. The Reach of the Arm

### Which Arm Reaches Depends on the Cup Position

- These are the answers from MoveIt as the sideways position of the cup is changed 1 cm at a time at the docked position (the arm does not move). It is the "backward check" of section 5 done for each position.
- Only in the dark cells can the arm pick and go straight to the carry pose. It always works when the cup is more than 3 cm from the robot's center toward that arm.
- The pink cup (+15 cm) and the yellow cup (-15 cm) are in dark cells. The blue cup in the center is where dark and light cells are mixed (±2 cm).

### The Center Cup Works or Not Depending on 1 cm

```text
y -0.03   left arm: solutions  2 approach  73% backward  24%    right arm: solutions  5 approach 100% backward 100%
y -0.02   left arm: solutions  3 approach  80% backward  65%    right arm: solutions  5 approach 100% backward   9%
y -0.01   left arm: solutions  3 approach  91% backward  70%    right arm: solutions  3 approach 100% backward 100%
y +0.00   left arm: solutions  4 approach 100% backward 100%    right arm: solutions  3 approach 100% backward 100%
y +0.01   left arm: solutions  3 approach 100% backward 100%    right arm: solutions  4 approach  90% backward  70%
y +0.02   left arm: solutions  4 approach 100% backward   9%    right arm: solutions  3 approach  82% backward  65%
y +0.03   left arm: solutions  4 approach 100% backward 100%    right arm: solutions  2 approach  73% backward   5%
```

- This is the middle part of the figure above. y is how far the cup is to the robot's left [m], and "backward" is the fraction of the straight lines that connect backward from the carry pose.
- It works when the cup is exactly at the center (0 cm). Just 2 cm off, it is cut off at 9 %. Docking can stand up to 2 cm off sideways, so picking while standing at the center sometimes works and sometimes does not.
- Where it is cut off, shoulder joints 1 · 2 hit their limits (asked with the method of section 5). The pose that reaches straight out along the middle of the body is at the end of the joint range.

### Code: Standing Off to the Side to Pick

```python
def arm_and_aim(station, cup):
    left = to_base(station, CUPS[cup])[1]                             # how far the cup is to the robot's left when standing on the axis
    if abs(left) >= REACH:
        return ("left" if left > 0 else "right"), 0.0
    people = [to_base(station, center)[1] for _, _, center, _ in people_near(station)]
    step_left = not people or min(people, key=abs) < 0               # if the nearest person is on the right, stand off to the left
    return ("right", -REACH - left) if step_left else ("left", REACH - left)
```

- If it is not certain that the arm reaches, the position where the base stands is changed. The robot docks standing off to the side so that the cup is 12 cm toward that arm (`REACH`, the 3 cm that always works plus the docking error and a generous margin).
- It stands off toward the side with no person nearby. At the drink station a person stands 0.53 m to the right, so the robot stands off to the left and picks with the right arm.
- The returned value is handed to the docking of Lesson 45 as `aim`. So there is one more value handed over between modes. The arm tells the base where to stand.

### Standing Within 2 cm Where the Arm Works

```python
ARM_TOLERANCE = 0.02
_, (_, *where) = base.go_and_dock(source, aim=aim, tolerance=ARM_TOLERANCE)
```

- The docking of Lesson 45 approached as it was when within 5 cm sideways. The remaining side distance was assumed to be fine as long as it was reported in the handed-over values.
- The reach of the arm did not have that much margin. The place position (15 cm to the side) is reachable only down to 10 cm, so when the robot stood 3.4 cm off, the lowering line was cut off at 75 %.
- So where the arm works, the robot makes a sideways move if it is more than 2 cm off. One sideways move takes 15 ~ 17 s.

## 7. People Standing Nearby

### Why the Right Arm Failed

```bash
~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --contacts          # Terminal 1
python3 46_pl2m_mission/mission.py --cup cup_yellow --ignore-people      # Terminal 6
```

```text
    70.5s  arm contact: openarm_right_right_finger ↔ People/staff_5/leg_245 (2.7 N·s),  openarm_right_left_finger ↔ People/staff_5/leg_245 (1.6 N·s)   robot heading 90.0°
    71.0s  arm contact: openarm_right_right_finger ↔ People/staff_5/leg_245 (10.3 N·s)   robot heading 90.3°
    71.5s  arm contact: openarm_right_right_finger ↔ People/staff_5/leg_245 (10.3 N·s)   robot heading 90.6°
```

- This is the output of terminal 1. On its way to the pre-grasp position the right arm hit the leg of the person model standing to the right of the drink station (`staff_5`). That force turned the robot 0.7°.
- `--contacts` reports what the arm touched every time it touches an object in the booth. This is how it was found.
- This was why the yellow cup (right arm) failed both times in the first version of the mission. Back then the robot turned as much as 9°.

### When the Robot Turns, the Cup Position Is Off

```text
            Pre-pick check: carry pose ↔ cup ↔ pre-grasp position connect in straight lines. Going to the arm configuration at that end
[    76.0s] ARM    → FAILED (failed)  At the pre-grasp position: the base moved 1.0 mm · 0.7° while the arm was moving. The values handed over by docking cannot be used
```

- This is terminal 6 of the same run. In the plan everything connected, but the base turned 0.7° while the arm was on its way.
- A cup 0.5 m ahead shifts sideways by 6 mm at 0.7°, and by 17 mm at 2°. The gap between the open fingers and the cup is less than 2 cm on each side.
- The values handed over by docking hold only while the robot stays standing right there. That assumption was broken, so the robot stops without picking.

### In the Original, People Were Shapes That Do Not Collide

```xml
<geom name="leg_245" type="capsule" fromto="0 -0.09 0.08 0 -0.09 0.901" size="0.065" group="0" contype="0" conaffinity="0" />
```

- People in the original MuJoCo scene have `contype="0"`. The lidar sees them, but they collide with nothing. In the original nothing happens even if the arm passes through a person.
- The PhysX lidar of Isaac Sim sees only colliders. So in Lesson 38 colliders were given to the people too, and since then people are objects that collide.
- MoveIt avoids only what it is told about. It was told about the furniture but not about the people. One thing changed while porting the scene showed up as an arm failure three lessons later.

### Code: Reading the People Standing Nearby

```python
for body in ET.parse(path).getroot().find("worldbody").findall("body"):
    bx, by, bz = (float(v) for v in body.get("pos").split())
    if body.get("name").startswith("pl2m") or math.hypot(bx - x0, by - y0) > within:
        continue
    for geom in body.findall("geom"):
        radius = float(geom.get("size").split()[0])
        ...
        shapes.append((name, "cylinder", center, (radius + math.hypot(cx - ax, cy - ay) / 2.0 + margin, abs(cz - az) + 2.0 * radius)))
```

- The shapes of the person models standing within 1 m of the docked position are read from the same scene file the simulator reads (`people_near`, only part is shown).
- Legs · torso · arms (capsules) become cylinders and the head becomes a sphere, each grown by 2 cm. At the drink station 14 shapes of two people are added. At the consultation tables nobody is within 1 m.
- When one person was added as a single cylinder of radius 26 cm, the elbow in the carry pose overlapped that cylinder and planning failed all three times. The shapes had to be added as they are.

### Before and After Telling MoveIt

| | People not reported | People reported |
|---|---|---|
| Picking the yellow cup (from the docked position) | Base turned 1.5° and it stopped | Picked. Base 0.01° |
| Yellow cup mission | Base turned 0.7° and it stopped | Completed both of 2 times |

- The left column is with `--ignore-people`, which does not report the people. All other conditions are the same.
- When picking the pink cup with the left arm, the arm did not touch anyone even without the people reported. That is why at first only the left arm seemed to work.

### Reporting Furniture Exactly to Size Makes the Arm Graze the Tabletop

```text
    20.0s  arm contact: openarm_right_left_finger ↔ Parts/drink_stand_top_182 (9.4 N·s)   robot heading 89.7°
    20.5s  arm contact: openarm_right_left_finger ↔ Parts/drink_stand_top_182 (15.8 N·s)   robot heading 89.2°
[    23.3s] ARM    → FAILED (failed)  At the pre-grasp position: the base moved 3.7 mm · 1.6° while the arm was moving. The values handed over by docking cannot be used
```

- This is the log from when the drink station was reported at its exact size. On its way to the pre-grasp position, a finger of the right arm grazed the top of the drink station and the base turned 1.6°.
- MoveIt makes any path that just does not touch. The simulator's arm follows that path a few mm off. A path with 0 margin touches.
- So while the arm goes to the pre-grasp position, furniture grown by 1 cm on every side is reported on top (`add_guard`). In the six missions after that, there was no record of the arm touching.

### Code: Grown Furniture Only While Going There

```python
guard = self.add_guard(station, where)                 # add furniture grown by 1 cm on top
self.arm_to_joints(side, dict(zip(joint_names, path[-1])))
self.remove(guard)
```

- The grown furniture must not be kept. The cup sits on the tabletop, so the gripped cup overlaps the grown tabletop from the start. When it was kept, the lifting line was cut off at 0 %.
- The straight legs that approach · grip · lift the cup are the path checked in advance in section 5. Those legs are planned with furniture at its real size.

## 8. Arm and Base: Only One at a Time

### Code: Checking That the Base Stays in Place While the Arm Moves

```python
def check_base(self, when):
    self.base.spin(0.2)
    x, y, yaw = self.base.odom()
    moved, turned = math.hypot(x - self.stood[0], y - self.stood[1]), abs(dock.angle_difference(yaw, self.stood[2]))
    if moved > BASE_STILL[0] or turned > BASE_STILL[1]:
        raise ArmError(f"{when}: the base moved {moved * 1000:.1f} mm · {math.degrees(turned):.1f}° while the arm was moving. The values handed over by docking cannot be used")
```

- The odometry is recorded when ARM mode starts (`mark_base`) and looked at again at the pre-grasp position · after picking · before putting down.
- If it changed by more than 5 mm or 0.5°, the robot stops. The failure of section 7 was caught by this check. Before this check existed, it only showed up as an unexplained "straight line cut off at 50 %".
- It looks at odometry, not ground truth. The check can be used on a real robot too. If the wheels only slip without turning, it cannot catch that.

### Code: Checking the Pose Before Leaving

```python
def leave(self, side, pose):
    """Leaves the docked position. If the arm is not in the given pose, the base does not move."""
    if not self.arm_at(side, pose):
        raise ArmError(f"The {side} arm is not in the {pose} pose: not moving the base")
    self.base.undock()
```

- If the base backs away with the arm stretched over the table, the arm hits the table or drags the cup. So before leaving it checks that the arm joint angles are at the carry pose (the travel pose after placing).
- The other way is the same. Before moving the arm it checks that the base has stopped. That has already been checked when the docking of Lesson 45 finishes.

### Only One at a Time

| Mode | Base | Arm |
|---|---|---|
| NAV2 · docking | Moves | Fixed in the travel pose or the carry pose |
| ARM | Stands still (checked for movement) | Moves |

- The Nav2 footprint (±0.38 m front-back · ±0.32 m left-right) is the size with the arms folded. Driving around with an arm stretched out leaves a part Nav2 does not know about.
- The positions of the furniture and people reported to MoveIt hold only while the robot stands still. If the base is pushed while the arm moves, they are off by that much.

## 9. Repeating It

### Three Cups to Two Tables

| Cup | Picking arm | Placed at | Time taken | Difference between placed position and target | Tilt of the lifted cup (max) |
|---|---|---|---|---|---|
| Pink (left) | Left arm | Consultation table 1 | 161 s | 1 mm | 1.5° |
| Pink (left) | Left arm | Consultation table 2 | 163 s | 1 mm | 1.5° |
| Yellow (right) | Right arm | Consultation table 1 | 165 s | 2 mm | 1.4° |
| Yellow (right) | Right arm | Consultation table 2 | 163 s | 1 mm | 1.5° |
| Blue (center) | Right arm, standing 12 cm off | Consultation table 1 | 145 s | 4 mm | 1.5° |
| Blue (center) | Right arm, standing 12 cm off | Consultation table 2 | 160 s | 0 mm | 1.5° |

- All six runs completed. Every cup was placed standing on the table, within 4 mm of the target.
- The first version of the mission worked only for the pink cup (yellow 0 of 2, blue 1 of 2). This is the result after fixing sections 6 · 7 and the item below.
- The difference in time taken is the number of sideways moves. One mission had 1 ~ 2 sideways moves.

### The Lifted Cup Tilted in the Hand

- The orange line is before the fix. The cup wobbles from the moment it is lifted, and tilted up to 18° while being carried.
- It does not always happen. In 16 runs of the first part of the mission (pick until backing away), it tilted 3 times (8° · 18° · 20°).
- The cup was placed standing, but with a real cup the contents would spill at that angle.

### Cause: The Fingers Press the Cup at One Point

```bash
~/isaacsim/python.sh 46_pl2m_mission/pl2m_mission.py --grip-points --mesh-fingers
```

| | Point pressed by the left finger | Point pressed by the right finger | Cup |
|---|---|---|---|
| When it tilted | 7 mm up | 7 mm up | Tilted 4 ~ 18° |
| When it did not tilt | 15 mm up | 7 mm up | 1° |
| After adding the pads | -8 mm and +45 mm up | -8 mm and +45 mm up | 1.5° |

- `--grip-points` reports where on the cup the fingers press and with how much force. Heights are measured from the center of the cup (center of mass).
- With the imported collision shapes, the force was on only one point per finger. When the two points are at the same height, the cup turns about the line joining them. A point contact has no friction that resists twisting.
- That axis is 7 mm above the center of mass. If the pressed points are just 2 mm apart front to back, the cup has to tilt 16° to balance (the arctangent of 2 ÷ 7).

### Fix: Flat Pads Inside the Fingers

```python
FINGER_PAD = {"center": (0.0, -0.0061, 0.051), "size": (0.055, 0.004, 0.078)}
pad = UsdGeom.Cube.Define(stage, f"{grasp.ROBOT}/{link}/pad")
set_pose(pad.GetPrim(), translate=(x, y if link.endswith("left_finger") else -y, z), scale=FINGER_PAD["size"])
UsdPhysics.CollisionAPI.Apply(pad.GetPrim())
```

- A thin box (55 × 78 mm, 4 mm thick) is added as a collision shape on the inner face of each finger. It sticks out only 0.3 mm further than the imported shape.
- The flat face touches the side of the cup along a long vertical line. Each finger carries force at two points, below (-8 mm) and above (+45 mm) the center of mass, so the cup cannot turn.
- After adding the pads, the cup tilt was at most 1.5° in 6 missions, and at most 2.9° in 4 pick-only runs. This imitates what the soft pads of a real gripper do.

### Failures Seen While Fixing

| Failure | Fix |
|---|---|
| Right arm: the straight line to the cup is cut off at 40 ~ 50 % | Tell MoveIt about the people standing nearby (section 7) |
| Center cup: the straight line is cut off at 80 % | Dock standing 12 cm off to the side (section 6) |
| The lowering line for placing is cut off at 75 % (robot stood 3.4 cm off) | Stand within 2 cm sideways where the arm works (section 6) |
| The lowering line for placing is cut off in the last 1 cm | Turn off MoveIt's collision checking for the last leg (section 5) |
| A finger of the right arm grazes the drink station top and the base turns 1.6° | Report furniture grown by 1 cm while the arm is on its way (section 7) |
| The lifted cup tilts up to 20° in the hand (3 of 16 runs) | Add flat pads inside the fingers (section 9) |
| Nav2 comes to a stop near the goal (41 ~ 106 s for one leg) | Condition of Lesson 45: move on after 5 s without advancing within 25 cm |

- The first three were at first written down as "could not pin down the reason". They were found by recording contacts (section 7) and measuring the reach (section 6).
- Once a cut-off straight line also reported what caused it (section 5), finding the reasons became easier.

## 10. Things to Try

### Change It Yourself

- Try the center cup with `mission.py --cup cup_blue`. Watch which side the robot stands off to and which arm it uses.
- Launch with `pl2m_mission.py --contacts` and run `mission.py --cup cup_yellow --ignore-people` to see the arm touch the person model yourself.
- Launch with `pl2m_mission.py --start drinks --docked` and repeat only the arm motion with `mission.py --only pick`.
- Launch with `pl2m_mission.py --mesh-fingers --grip-points`, run the mission a few times, and compare the points where the fingers press the cup with the cup tilt.
- Reduce `REACH` in `layout.py` to 0.02 and see where the check for picking the center cup fails.

## 11. Summary

### What to Remember

- A mission is modes linked together. Go with NAV2, stand with docking, work with ARM, back away, and NAV2 again.
- Docking hands the arm the standing position (distance · side · turn). With it the arm computes the cup and the place position relative to the robot. In the other direction, the arm tells the base where to stand (the side offset).
- Only one side moves at a time. Before handing over, check: has the base stopped, is the arm folded, has Nav2 finished. While the arm works, also check that the base stays in place.
- Before moving the arm, check backward from the end. If a straight line is cut off, ask what it collides with or which joint is at its limit.
- MoveIt avoids only what it is told about. Everything that collides in the simulator must be reported. Leaving out the person models was the cause of the right arm failure.
- If the gripping surface touches at one point, the object turns in the hand. Flat pads were added inside the fingers so that they press at two points.
- The mission that carries three cups to two tables worked all six times. Nav2 stopped 2 ~ 20 cm off, and the cups were placed within 4 mm of the target.

### Limits

- The finger pads are hard boxes. They do not compress like real pads. Objects heavier than the cup or with a different shape were not tried.
- The 1 cm furniture margin reported to MoveIt was added after the arm grazed the tabletop. It was not set by measuring how far the arm strays from the planned path.
- The cups and the place positions are fixed in advance. Cups were not found with a camera, and whether the place position is empty was not checked.
- The positions of the person models were read from the scene file. A real robot would have to find them with a lidar or camera. That was not done.
- The place position and the path were chosen differently from the original. The arm could not reach the original position (section 5).
- Cleanup after a failure is lacking. If the arm work fails, the robot stops right there. Putting the held cup down and backing away was not built.
- The person models do not move. The case of a person stepping into the path was not considered.
- The mission was tried 2 times per cup, six times in all. That is too few to say how often it fails.
- These results were checked on one lesson PC (Isaac Sim 5.1, ROS 2 Jazzy, Nav2, MoveIt 2).
