# 43. Picking Up a Cup: Grip with the Gripper, Lift, and Report the Weight in the Hand — Command Sheet

- The terminal commands typed in the video and their expected output, in order. This follows [42. Planning Arm Paths with MoveIt](../42_pl2m_moveit/README.md).

| File |
|---|
| [pick_cup.py](pick_cup.py) |
| [pl2m_pick.py](pl2m_pick.py) |
| [scene.py](scene.py) |

## 1. What Picking Means

### The result of this lesson

- The left arm and the right arm each pick up one of two cups on a table. Each cup weighs 0.2 kg and is 5 cm in diameter.
- Up to Lesson 42 the arms only moved. This time they grip an object and move while holding it.

### The pick sequence

| Step | What it does | Value (setting of the original) |
|---|---|---|
| 1 | Tell MoveIt about the table and cups | |
| 2 | Open the gripper fully | 44 mm per finger |
| 3 | Go to the approach start pose | 10 cm behind the cup, 2 cm above the center of the cup |
| 4 | Send the hand tip to the cup in a straight line | 10 cm |
| 5 | Close the gripper | Commanded to close to 12 mm. Stopping near 25 mm means gripped |
| 6 | Report the held weight to the robot, and the attachment to MoveIt | |
| 7 | Lift, then pull back | 4 cm, 14 cm |

- The sequence and values come from the pick code of the original (grasp in `warehouse_skills`). This lesson writes it out one step at a time.

### Three new problems

| Problem | Where it is covered |
|---|---|
| The gripper cannot grip the cup (two things were wrong as imported) | Section 4 |
| How heavy an object it can grip (grip force and friction) | Section 5 |
| The arm sags under the weight of the held object (the limit of Lesson 40) | Section 6 |

### What we build

| File | Where it runs | What it does |
|---|---|---|
| `scene.py` | Both | Where the table and cups are, the values for the pick |
| `pl2m_pick.py` | Isaac Sim | Table · cups · finger settings · compensation for the held weight |
| `pick_cup.py` | ROS 2 | The seven steps of the pick sequence |

- Four terminals are used, as in Lesson 42: Isaac Sim, the trajectory server, MoveIt, and one for typing commands.

## 2. Starting Up

### Terminals 1 · 2 · 3

```bash
cd ~/nvidia-dli-lecture
git pull
source /opt/ros/jazzy/setup.bash
~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py
```

```bash
source /opt/ros/jazzy/setup.bash
python3 41_pl2m_ros2/trajectory_server.py
```

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
ros2 launch 42_pl2m_moveit/moveit.launch.py rviz:=false
```

- Terminal 1 prints `Ready: gravity compensation = both, cup 0.2 kg. Press Ctrl+C to quit`.
- The trajectory server and MoveIt are the ones from Lessons 41 · 42, unchanged. To watch in RViz, leave out `rviz:=false`.

### Scene values

```python
TABLE_TOP = {"center": (0.58, 0.0, 0.735), "size": (0.30, 0.60, 0.03)}      # top board: front edge x = 0.43, top surface z = 0.75
CUP_DIAMETER, CUP_HEIGHT = 0.05, 0.09                                        # the cup in the original worlds/booth.yaml
CUP_MASS = 0.2                                                               # assumed 200 g, as a cup with a drink in it (the original is 0.1)
CUP_FRICTION = 1.2                                                           # object friction in the original MuJoCo model
CUPS = {  # arm → (name, center, color)
    "left": ("cup_pink", (0.485, 0.15, 0.795), (0.87, 0.42, 0.65)),
    "right": ("cup_blue", (0.485, -0.15, 0.795), (0.28, 0.39, 0.68)),
}
```

- This is the same place as when the robot stands at the drink stand in the original. It is 0.43 m to the table edge and 0.055 m from there to the cup.
- The cup weight is assumed to be 200 g. This treats it as a cup with a drink in it; the value in the original is 100 g.
- The cup positions are known in advance. Finding the cups with a camera is not done in this lesson.

## 3. Picking Up a Cup

### Terminal 4

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
python3 42_pl2m_moveit/move_arm.py both ready
python3 43_pl2m_pick/pick_cup.py left
```

- This raises the arms to the `ready` pose, then picks up the pink cup with the left arm. With `right`, the right arm picks up the blue cup.

### Output

```text
1. Tell the scene: table and cups  →  done
2. Open the gripper  →  finger 42.0 mm (second finger 42.0 mm)
3. Approach start pose (0.385, 0.150, 0.815)  →  arrived
4. Straight approach 10 cm  →  covered 100 % of the line, hand tip (0.486, 0.150, 0.814)
5. Close the gripper  →  finger stopped at 27.0 mm (second finger 27.7 mm): gripped
   Force on the finger joints: first -12.9 N, second -14.1 N
6. Report the weight  →  robot: 0.2 kg, MoveIt: cup attached to the hand
7. Lift 4 cm · retreat 14 cm  →  100 % · 100 % of the line
   Hand tip height 0.8541 m (goal 0.8550, difference -0.9 mm),  finger 27.0 mm
```

- The finger did not reach 12 mm and stopped at 27 mm. That means the cup is in between.
- After the lift the finger is still at 27.0 mm. It is holding the cup.

### What terminal 1 prints

```text
Payload set: left arm 0.20 kg
  55.4 s  cup_pink: height 0.815 m, tilt 1°, sideways 0.7 cm   finger press force 13.5 · 13.5 N, friction holding force -5.2 · 7.1 N
  57.3 s  cup_pink: height 0.833 m, tilt 1°, sideways 5.7 cm   finger press force 13.5 · 13.6 N, friction holding force 6.0 · -4.0 N
  58.2 s  cup_pink: height 0.834 m, tilt 1°, sideways 10.7 cm   finger press force 13.5 · 13.5 N, friction holding force -5.0 · 6.9 N
```

- The simulator reports how the cup moves. Its height goes up 4 cm, from 0.795 m to 0.834 m, and it moves 14 cm sideways.
- The force of the fingers pressing the cup and the friction force are printed too. Section 5 looks at them.

### Code: approach start pose and hand orientation

```python
# hand orientation for reaching forward and gripping from the side (x, y, z, w): hand z (approach direction) → forward, y (closing direction) → left, x → down
GRASP_FORWARD = (0.0, 0.7071068, 0.0, 0.7071068)
```

- The arm goes there with the pose goal of Lesson 42. The position is 10 cm behind the cup and the orientation is this value. A calculation confirmed that it equals `GRASP_FORWARD` of the original.
- The hand tip is 2 cm above the center of the cup. The fingers reach 3 cm below the hand tip, so this keeps them clear of the table.

### Code: straight approach

```python
request = GetCartesianPath.Request()
request.header.frame_id = BASE
request.start_state.is_diff = True
request.group_name, request.link_name = f"{side}_arm", tip(side)
request.waypoints = [pose_at(x, y, z)]
request.max_step = 0.01                                   # solve inverse kinematics every 1 cm
request.avoid_collisions = True
request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = speed
answer = self.call(self.cartesian, request)
```

- When approaching the cup, the hand tip must move in a straight line. The planning of Lesson 42 does not fix the shape of the path.
- The `/compute_cartesian_path` service solves a straight path of the hand tip every 1 cm and turns it into a trajectory. `fraction` in the result is what percentage of the line can be covered.
- The trajectory is executed with the `/execute_trajectory` action.

### Code: closing the gripper and judging the grip

```python
position, reached, stalled = arm.grip(side, GRASP["close"])
held = GRASP["close_min"] <= position <= GRASP["close_max"]
```

- The gripper is commanded to close to 12 mm. The cup is 50 mm in diameter, so each finger is blocked near 25 mm. Stopping between 16 and 28 mm counts as gripped.
- The trajectory server of Lesson 41 treats no motion for 1 second as stopped and returns the result.
- This time the trajectory server was changed to move the gripper at 3 cm per second (`GRIP_SPEED`). The goal is not changed in one jump.

### Code: telling MoveIt the cup is attached

```python
item = AttachedCollisionObject(link_name=f"openarm_{side}_hand")
item.object.id = name
item.object.operation = CollisionObject.ADD if attach else CollisionObject.REMOVE
item.touch_links = [f"openarm_{side}_hand", f"openarm_{side}_left_finger", f"openarm_{side}_right_finger", tip(side)]
return self.apply(attached=[item])
```

- After gripping, the fingers and the cup are touching. Left as it is, MoveIt sees a collision and refuses to plan.
- Once the cup is changed into an object attached to the hand, contact with the hand · fingers is allowed, and MoveIt plans so that the cup does not touch other things such as the table.

## 4. As Imported, It Could Not Grip

### First: the second finger is pushed open

```bash
~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --soft-mimic
```

```text
5. Close the gripper  →  finger stopped at 13.6 mm (second finger 41.9 mm): missed
At exit: cup_pink height 0.795 m · tilt 0° · sideways 1.4 cm,  cup_blue height 0.795 m · tilt 0° · sideways 0.0 cm
```

- The first finger closed to 14 mm, but the second finger is open at 42 mm. The cup was pushed 1.4 cm sideways.
- The gap between the two fingers equals the cup diameter. The cup was between them, but the second finger could not hold and was pushed away.

### Cause: the finger coupling was a spring

```python
for side in ("left", "right"):
    joint = stage.GetPrimAtPath(f"{JOINTS}/openarm_{side}_finger_joint2")
    for name in ("naturalFrequency", "dampingRatio"):
        joint.GetAttribute(f"physxMimicJoint:rotY:{name}").Set(0.0)
```

- The gripper drives only the first finger, and the second finger is coupled to follow the first (`PhysxMimicJointAPI` from Lesson 37).
- The imported values were natural frequency 25 and damping ratio 0.005. The coupling is a soft spring. With an empty hand it followed well (Lesson 39), but it was pushed back when it touched the cup.
- Setting both to 0 makes it a rigid constraint. `pl2m_pick.py` does this by default.

### Second: one finger of the right hand passes through the cup

```bash
~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --shared-shape
```

```text
5. Close the gripper  →  finger stopped at 13.6 mm (second finger 12.8 mm): missed
At exit: cup_pink height 0.795 m · tilt 0° · sideways 0.0 cm,  cup_blue height 0.795 m · tilt 0° · sideways 1.4 cm
```

- This is the result of picking with the right arm. Both fingers closed all the way, and the cup had been pushed 1.4 cm into the place where one finger is.
- The left hand gripped under the same conditions. Only `openarm_right_right_finger` of the right hand did not collide with the cup.

### Cause: the collision shape was shared

```python
material = friction_material(stage, "finger", value)
for link in FINGERS:
    collisions = stage.GetPrimAtPath(f"{ROBOT}/{link}/collisions")
    if own_shape:
        collisions.SetInstanceable(False)
```

- In the imported robot, several links share a collider of the same shape (instances). It is the same thing that was undone when fixing the wheels in Lesson 39.
- After undoing the instances of the four fingers so that each has its own collision shape, the right hand gripped too.
- Why only that one finger did not collide could not be determined. All that was seen is that the import gave a warning for that link only.

### After the fix: both arms

```text
5. Close the gripper  →  finger stopped at 27.0 mm (second finger 27.8 mm): gripped
7. Lift 4 cm · retreat 14 cm  →  100 % · 100 % of the line
   Hand tip height 0.8545 m (goal 0.8550, difference -0.5 mm),  finger 27.0 mm
```

- This is the result of `pick_cup.py right`. The right arm also gripped at 27.0 mm, lifted and pulled back.
- An imported robot that moves is not the same as one that grips. To grip, the contacts must be right.

## 5. Grip Force and Friction

### Formula

- When a finger is blocked and stops, the drive pushes with a force proportional to the difference between the goal and where it stopped. That force is split in half between the two fingers.
- What keeps the cup from sliding down is friction. The friction force cannot exceed the pressing force times the friction coefficient.

### The pressing force matched the formula

| | Formula | Measured |
|---|---|---|
| Force of one finger pressing the cup | 1800 × (0.0271 - 0.012) ÷ 2 = 13.6 N | 13.4 ~ 13.7 N |
| Friction limit of one finger (friction 1.2) | 1.2 × 14.1 = 16.9 N | 16.7 ~ 16.9 N |

- The pressing force is the value in the terminal 1 output of Section 3. Both fingers press with the same force.
- The friction limit was measured while gripping a 2 kg cup. The friction force of one finger did not rise above 16.9 N.

### One side provided almost all the friction

```text
  27.1 s  cup_pink: height 0.815 m, tilt 1°, sideways 0.4 cm   finger press force 13.5 · 13.6 N, friction holding force 0.4 · 9.4 N
  28.9 s  cup_pink: height 0.833 m, tilt 1°, sideways 5.5 cm   finger press force 13.5 · 13.6 N, friction holding force 0.4 · 9.4 N
```

- This is a record of holding a 1 kg cup. Of the 9.8 N weight, one finger holds up 9.4 N and the other 0.4 N.
- The two fingers did not share it half and half. So the condition for holding is closer to μ N than to 2 μ N.
- Which side carries it changed from run to run, and even during a motion.

### Changing the weight and the friction

```bash
~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --cup-mass 1.0 --finger-friction 0.7
python3 43_pl2m_pick/pick_cup.py left --mass 1.0
```

| Cup | Finger friction | Weight ÷ (friction × pressing force) | Result |
|---|---|---|---|
| 0.2 kg | 1.2 | 0.12 | Gripped |
| 1.0 kg | 1.2 | 0.60 | Gripped |
| 0.5 kg | 0.5 | 0.72 | Gripped after slipping 3 cm |
| 1.0 kg | 0.9 | 0.80 | Gripped after slipping 2 cm |
| 1.5 kg | 1.2 | 0.90 | Gripped after slipping 2 cm |
| 0.5 kg | 0.4 | 0.90 | Dropped |
| 1.0 kg | 0.7 | 1.03 | Dropped |
| 2.0 kg | 1.2 | 1.20 | Kept slipping while held |

- The pressing force was taken as 13.6 N. Only when the third column was 0.6 or less did it grip without slipping. The first row is the cup of this lesson.
- Between 0.7 and 0.9 it slipped and then stopped, or dropped. Above 1 it cannot hold.
- Do not use the formula up to its limit. Leave a margin. The 0.2 kg cup of this lesson is at 0.12, so the margin is large.

### Code: reading the force of the fingers on the cup

```python
forces = self.views[name].get_contact_force_matrix(dt)[0]              # 2 fingers × (x, y, z): force normal to the surface
friction, _, counts, starts = self.views[name].get_friction_data(dt)   # friction comes separately: (x, y, z) per contact point
lift = [float(friction[int(starts[0][k]):int(starts[0][k]) + int(counts[0][k]), 2].sum()) for k in range(len(forces))]
return [abs(float(force[1])) for force in forces], lift
```

- It uses the same contact view as the scale of Lesson 40. This time the cup is the "measured body" and the two fingers are the "others", so only the force between them is read.
- The pressing force and the friction force come separately. When only the pressing force was read, the holding force looked like 0.

## 6. Reporting the Weight in the Hand

### The limit of Lesson 40 shows up here

- The gravity compensation of Lesson 40 computes only the weight of the arm. The object in the hand is not in the model.
- When a cup is lifted, the arm sags by that weight. It is the same reason a commercial robot arm needs its payload changed on every pick (Section 13 of Lesson 40).

### Formula

- The object is treated as a point mass at the hand tip. It is like adding one more link to the formula of Lesson 40.
- For each joint, add "weight of the object × horizontal distance from that joint axis to the hand tip".

### Code

```python
up = Gf.Vec3d(0, 0, 1)
for side, mass in self.payload.items():
    if mass <= 0.0:
        continue
    tip = self.world(f"openarm_{side}_hand").Transform(Gf.Vec3d(0, 0, TIP_OFFSET))
    for dof, link, point, axis in self.chain[side]:
        frame = self.world(link)
        arm = Gf.Dot(frame.TransformDir(axis).GetNormalized(), Gf.Cross(tip - frame.Transform(point), up))
        efforts[0, dof] += mass * GRAVITY * arm
```

- This is `PayloadCompensation`, which inherits from `GravityCompensation` of Lesson 40. It adds this torque to the gravity compensation of the arm.
- The weight arrives on the `/payload` topic. `pick_cup.py` sends it in step 6. It corresponds to the "payload setting" command of a real robot.
- The topic borrows JointState. `name` holds the arm and `position` holds the weight [kg].

### Terminal: changing the reported weight while holding

```bash
~/isaacsim/python.sh 43_pl2m_pick/pl2m_pick.py --cup-mass 1.0
python3 43_pl2m_pick/pick_cup.py left --mass 1.0 --compare
```

```text
   Arm joints 1 ~ 7 [°]: 50.1 -149.4 -17.0 133.7 14.9 -31.6 84.3
      told [kg]    height [m]     drop [mm]
           1.00        0.8542           0.0
           0.50        0.8508           3.3
           0.00        0.8474           6.7
           1.00        0.8541           0.0
```

- While holding a 1 kg cup, only the weight reported to the robot was changed: 1.0 → 0.5 → 0 → 1.0 kg. The arm pose stays the same.
- Reported correctly, the hand tip is 0.8 ~ 0.9 mm below the goal; not reported, it drops 6.7 mm further. Reported again, it comes back.
- Doing the same with the 0.2 kg cup of this lesson, it dropped 0.9 mm when not reported. This was measured once.

### As a plot

- The sag is proportional to the weight the robot does not know about. All three runs are straight lines.
- The slope differed from run to run: 4.5 mm, 6.7 mm and 9.7 mm per 1 kg.

### Same hand tip position, different arm shape

- The position and orientation of the hand tip were the same in all three runs. What differed was the arm shape. The arm has 7 joints, so one hand tip pose has many solutions.
- The solution MoveIt chose when going to the approach start pose differed from run to run, and depending on that arm shape the sag differed by a factor of 2 for the same weight.
- At first the sag for 0.5 kg and 1 kg came out similar, and the measurement seemed wrong. The reason became clear only after writing down the arm joint angles as well.

### When the wrong weight is reported

- While pulling back with a 0.5 kg cup that was not reported, the trajectory once ended in failure. The trajectory server said "Did not reach the goal: largest error 2.48°".
- When the cup had slipped out but 1 kg was still reported, the hand tip floated 8.9 mm above the goal. It was holding up a weight that is not there.
- When releasing, the weight must be set back to 0. `pick_cup.py --put-back` does this.

## 7. Putting It Down

### Terminal 4

```bash
python3 43_pl2m_pick/pick_cup.py left --put-back
```

```text
8. Put back in place  →  finger 42.2 mm, weight set back to 0 kg
```

```text
Payload set: left arm 0.00 kg
At exit: cup_pink height 0.795 m · tilt 0° · sideways 0.1 cm,  cup_blue height 0.835 m · tilt 0° · sideways 14.0 cm
```

- After lifting, it goes back along the same path and opens the gripper 4 mm above the table. The pink cup returned to its starting place (height 0.795 m, sideways 0.1 cm).
- After releasing, it tells MoveIt that the cup is detached from the hand, and tells the robot that the weight is 0 kg.
- The blue cup is still held by the right arm from before (height 0.835 m).

## 8. Things to Try

### Change it yourself

- Start with `--soft-mimic` and with `--shared-shape`, and see the two failures of Section 4 for yourself.
- Start with `--cup-mass 1.0 --finger-friction 0.8`, pick, and see which row of the Section 5 table it is close to.
- Run `pick_cup.py left --mass 1.0 --compare` several times, and write down how the angle of arm joint 2 pairs with the sag per 1 kg.
- Change `GRASP["z_offset"]` in `scene.py` to 0.0, and see whether the fingers touch the table.

## 9. Summary

### What to remember

- The pick sequence: open → approach straight from behind → close → report the attachment → lift. The approach and lift paths are made as Cartesian (straight-line) paths.
- The imported robot could not grip as it was. The finger coupling had to be made rigid, and each finger had to get its own collision shape.
- The pressing force of a finger is kp × (where it stopped - goal) ÷ 2, which gives 13.6 N. It did not slip only when the weight was 0.6 times friction × pressing force or less.
- The weight of the held object must be reported to the robot. Without it the arm sags 4.5 ~ 9.7 mm per 1 kg, and the amount depended on the arm shape.
- The causes of the failures showed only in the numbers. They were found by printing the positions of the two fingers, the contact forces and the arm joint angles.

### Limits

- This is the result of picking cups at known positions from a small table on a flat ground. Finding and picking a cup inside the booth was not done.
- Each condition was tried once or twice. How often the pick fails was not counted.
- One finger providing almost all the friction is what was seen in this simulator. Whether a real gripper does the same was not checked.
- The cause of the one right-hand finger not colliding was not found. Only the fact that undoing the instances fixes it was confirmed.
- The arm shape that MoveIt chooses was not fixed. That is why the amount of sag differed from run to run.
- Fixing the arm shape of the approach start pose in advance, and checking the path after the lift before moving, is done in Lesson 46.
- The held cup was not shaken. In Lesson 46 the cup sometimes tilted in the hand while the robot drove around holding it, and this was fixed by adding flat pads to the inside of the fingers (Section 9 of Lesson 46). The scene of this lesson does not have those pads.
- The held object was treated as a point at the hand tip. This may not fit large or long objects.
- These results were confirmed on one lesson PC (Isaac Sim 5.1, ROS 2 Jazzy, MoveIt 2).
