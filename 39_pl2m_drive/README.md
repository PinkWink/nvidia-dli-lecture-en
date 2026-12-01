# 39. Moving PL-2M: Drive Values for the Wheels, Arms and Grippers — Command Sheet

- The terminal commands typed in the video and their expected output, in order. This lesson follows [38. Building the PinkLAB Booth](../38_pl2m_booth/README.md).

| File |
|---|
| [pl2m_drive.py](pl2m_drive.py) |

## 1. The Imported Robot Cannot Move Yet

### Result of this lesson

- The robot folds its arms into the driving pose, drives 1 m straight, turns left, raises its arms into the carry pose, and opens and closes the grippers.
- As imported in Lesson 37, it cannot drive on its wheels and the grippers wobble. In this lesson we measure and fix these one by one.

### What has to be decided

| Part | Problem as imported | What this lesson decides |
|---|---|---|
| Wheels | The robot does not move even when the wheels turn | Caster friction, wheel joint inertia, wheel collision shape, motor values |
| Arms | Strength differs from joint to joint, depending on inertia | Drive values (stiffness, damping), gravity on the arm links |
| Grippers | Too weak, so they wobble | Drive values, max force |

- The URDF has the shape and mass of the robot, but not the strength of the motors. The values in Lesson 37 were set temporarily by the Importer.

### Source of the values

| Part | Values of the original (MuJoCo settings) |
|---|---|
| Wheel motor | Velocity gain 10 N·m·s/rad, max torque 18 N·m |
| Friction | Caster 0.002, wheel 1.2 |
| Arms | kp 500 N·m/rad, kv 35 N·m·s/rad, gravity compensation by joint torque |
| Grippers | kp 1800 N/m, kv 15 N·s/m, max 30 N |

- They are in `src/mobile_openarm_mujoco/config/mujoco.yaml` and `model.py` of the repository `pinklab_robotworld2026`.
- Copying the values is not the end. The physics engine is different, so some of them do not work as they are. Finding those places is most of this lesson.
- The gravity compensation of the arms is not ported in this lesson. Gravity on the arm links is turned off so that we can look at the arm motion only; the next lesson covers it.

## 2. Wheels

### Terminal

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test wheels
```

- Adds the settings one by one and measures straight driving (0.3 m/s) and turning in place (0.7 rad/s) for 3 s each.

### Output

```text
Setting                     fwd 3s[m]   speed@1s turn 3s[°]   speed@1s
(expected)                       0.90       0.30      120.3       40.1
As imported                      0.00       0.00        0.0        0.0
1. caster friction 0.002         0.61       0.25       65.3       26.2
2. + wheel inertia 0.05          0.89       0.30      106.5       35.6
3. + collision width 1 cm        0.89       0.30      118.3       39.6
4. + motor, friction 1.2         0.89       0.30      119.4       40.0
(4 with original gain 10)        0.89       0.30      112.6       38.0
```

- The robot moves as expected only when all four are in. We look at them one by one below.
- The last row is step 4 with only the motor velocity gain set back to the original value 10. See Section 3.

### Step 0: as imported, it does not move

- The 4 casters of PL-2M are not rolling wheels but **fixed balls**. They have to drag along the ground.
- With the default friction the robot stayed in place even when the wheels turned (0.00 m in 3 s).

### Step 1: caster friction 0.002

```python
material = UsdShade.Material.Define(stage, f"/World/PhysicsMaterials/friction_{str(value).replace('.', '_')}")
api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
api.CreateStaticFrictionAttr(value)
api.CreateDynamicFrictionAttr(value)
PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr("min" if value < 0.1 else "max")
for link in links:
    collisions = stage.GetPrimAtPath(f"{ROBOT}/{link}/collisions")
    UsdShade.MaterialBindingAPI.Apply(collisions).Bind(material, UsdShade.Tokens.strongerThanDescendants, "physics")
```

- Create a friction material (Physics Material) and bind it to the collision shapes of the casters. The original also treats the casters as almost frictionless balls.
- Combine Mode is set to `min`. This setting uses the smaller friction of the two bodies in contact. The default (average) was not measured.

### Step 2: wheel joint inertia

```python
for name in WHEEL_JOINTS:
    PhysxSchema.PhysxJointAPI.Apply(joint(stage, name)).CreateArmatureAttr(WHEEL_ARMATURE)
```

- With step 1 alone the speed rises slowly, and the robot covers only 0.61 m in 3 s.
- The wheel mass in the URDF is 0.05 kg. It is too light compared with the 90 kg body, so the computation follows slowly.
- Armature = rotational inertia added to a joint (the inertia of the motor rotor). With 0.05 kg·m² the robot reaches 0.30 m/s within 0.5 s.

### Step 3: thinner wheel collision shape

```python
collisions = stage.GetPrimAtPath(f"{ROBOT}/{link}/collisions")
collisions.SetInstanceable(False)                       # a shared shape (instance) must be released before editing
cylinder = [prim for prim in Usd.PrimRange(collisions) if prim.GetTypeName() == "Cylinder"][0]
UsdGeom.Cylinder(cylinder).GetHeightAttr().Set(WHEEL_WIDTH)
```

- Up to step 2, turning in place reached 89 % of the expected speed (35.6 / 40.1 °/s).
- The collision shape of a wheel is a cylinder 5 cm wide. When turning in place, its inner and outer edges have to roll at different speeds, so it scrubs the ground.
- Reducing the width to 1 cm gives 39.6 °/s. The visible shape (visuals) stays the same.

### Step 4: motor values

```python
set_friction(stage, WHEEL_LINKS, WHEEL_FRICTION)
for name in WHEEL_JOINTS:
    drive(stage, name).GetDampingAttr().Set(MOTOR_GAIN * PER_DEGREE)
    drive(stage, name).GetMaxForceAttr().Set(MOTOR_TORQUE)
```

- For a joint driven by velocity, Damping is "the torque produced per 1 of velocity error". It corresponds to the velocity gain of the motor.
- Revolute joint values in USD are per degree (°). Multiply the per-radian values by π/180 (`PER_DEGREE`).
- The max torque 18 N·m is the original value, but the velocity gain is 100 instead of the original 10. The next section shows why.

## 3. Why the Motor Gain Was Raised from 10 to 100

### Turning in place is 5 % slow

```text
Setting                     fwd 3s[m]   speed@1s turn 3s[°]   speed@1s
4. + motor, friction 1.2         0.89       0.30      119.4       40.0
(4 with original gain 10)        0.89       0.30      112.6       38.0
```

- With velocity gain 10, the speed of turning in place does not rise above 38.0 °/s. That is 95 % of the expected 40.1 °/s.
- With 100 it gives 40.0 °/s. Straight driving is the same for both values.

### Terminal: does the robot hold its place when the arms move

```bash
~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test hold
```

- On an empty ground: drive 1 m straight → turn 90° → stop, then change the arms from the driving pose to the carry pose.
- Measures changing the arm targets **at once** and **over 1 s**, each with gain 10 and gain 100.

### Output

```text
Motor gain Arm move    fwd[m] turn[°] max shoulder[°/s]  push 0-1.5s[mm]  next 4s[mm]
10         at once      0.989    82.6               945              6.4          0.0
100        at once      0.994    87.1               945              9.6          0.0
10         over 1 s     0.989    82.6               200              0.1          0.0
100        over 1 s     0.994    87.1               200              0.0          0.0
```

- What changes the push the most is not the gain but **how the arms are moved**. Changing at once gives 6.4 ~ 9.6 mm; spreading it over 1 s gives less than 0.1 mm.
- When changing at once, the push was actually 3 mm larger with gain 100. The turn is closer to the 90° goal with gain 100 (87.1°).

### Reading the result

- When the targets change at once, the shoulder joint turns at up to 945 °/s. That is close to the velocity limit of 960 °/s written in the URDF.
- The recoil kicks the base backward. It was pushed 9.6 mm even with gain 100, so raising the gain does not make this go away.
- Moving the arms over 1 s lowers the peak shoulder speed to 200 °/s, and the push drops below 0.1 mm.

## 4. Arms

### Terminal

```bash
~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test arms --out work/pl2m/arms_step.json
```

- Changes the targets **at once** from the arms-down pose to the carry pose and watches for 2 s.
- The carry pose is the value in the original `config/drive_poses.yaml`. It is a large motion that turns the shoulder and elbow by 136°.

### Output

```text
Setting                 0.25 s   0.5 s     1 s     2 s                      base pushed   (columns 2-5: largest error among the 14 arm joints [°])
Importer defaults        115.0    76.1     0.3     0.3                           6.7 mm
Orig. (kp 500 · kv 35)   110.2    32.7     0.8     0.8                           0.2 mm
Orig. + no arm gravity   110.6    34.8     0.3     0.3                           3.9 mm
```

### As a graph

- All three settings come close to the target in about 0.8 s.
- With the original values alone, 0.8° remains. This is sag caused by the weight of the arms.
- The 0.3° that remains at the end comes from the limit of joint 6. The target -45.3° exceeds the joint limit of -45°.

### Changing to the original values

```python
for name in ARM_JOINTS:
    drive(stage, name).GetStiffnessAttr().Set(ARM_KP * PER_DEGREE)
    drive(stage, name).GetDampingAttr().Set(ARM_KV * PER_DEGREE)
```

- The Importer defaults differed from joint to joint (shoulder 432, wrist 5.56). The original uses the same value for all 14.
- kp 500 N·m/rad is 8.73 as a USD value, and kv 35 is 0.61.

### Turning off gravity on the arm links

```python
for link in stage.GetPrimAtPath(ROBOT).GetChildren():
    if link.GetName().startswith(("openarm_left", "openarm_right")) and link.HasAPI(UsdPhysics.RigidBodyAPI):
        PhysxSchema.PhysxRigidBodyAPI.Apply(link).CreateDisableGravityAttr(True)
```

- Gravity is turned off **only on the arm links**, to check the arm motion alone. It is the same as Rigid Body > Disable Gravity in Property.
- Gravity on the base, the wheels and any object held in the hand stays as it is.

### Turning off gravity is not gravity compensation

| | Gravity compensation (original) | Gravity off (this lesson) |
|---|---|---|
| What it does | The joints give extra torque equal to the arm weight | Gravity does not act on the arm links |
| Arm sag | None | None |
| Arm weight | Loads the base | Does not load the base |

- The original MuJoCo settings compensate with joint torque (`bias_compensation: true`). Gravity stays on.
- The mass of the arm links is 12.05 kg according to the URDF, 13 % of the 90.15 kg robot. Unlike the original, this weight does not load the wheels and casters.
- The effect of gravity and how to compensate for it are covered in the next lesson.

### A step input is rough

```python
def move_arms(stage, sim, name, seconds):
    begin = [drive(stage, joint_name).GetTargetPositionAttr().Get() or 0.0 for joint_name in ARM_JOINTS]
    end, start = pose_degrees(name), sim.time
    while sim.time - start < seconds:
        sim.app.update()
        set_arm_targets(stage, blend(begin, end, (sim.time - start) / seconds))
```

- When the targets change at once, the arms move at the joint velocity limit, and the recoil pushes the base (Section 3).
- `move_arms` moves the targets little by little over a set time. The demo and the keyboard driving of this lesson use it.
- In practice a trajectory is generated and sent. In a later lesson MoveIt generates that trajectory.

## 5. Grippers

### Terminal

```bash
~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test gripper
```

- Changes the target of the left gripper 44 mm (fully open) → 0 (closed) → 20 mm and watches the positions of both fingers every 0.25 s.

### Output

```text
Importer defaults
  goal[mm]   position of finger 1 / finger 2 every 0.25 s [mm]
        44    14.8 /  14.7    34.4 /  34.5    43.8 /  46.0    42.6 /  43.5
         0    31.7 /  33.1     7.6 /   8.8     0.1 /  -0.9     1.4 /   1.7
        20     7.1 /   7.3    18.1 /  18.5    29.9 /  30.6    37.5 /  38.4
Original values (kp 1800 · kv 15 · 30 N)
  goal[mm]   position of finger 1 / finger 2 every 0.25 s [mm]
        44    44.0 /  42.6    44.0 /  44.0    44.0 /  44.0    44.0 /  44.0
         0     0.0 /   1.7     0.0 /   0.2     0.0 /   0.2     0.0 /   0.2
        20    20.0 /  19.4    20.0 /  20.1    20.0 /  20.1    20.0 /  20.1
```

### Reading the result

- With the defaults (Stiffness 0.51) the fingers do not settle at the target even after 1 s and keep wobbling. For the 20 mm target they overshoot to 37.5 mm.
- The original values reach the target within 0.25 s.
- The second finger has no drive, yet it follows the first. This is the `PhysxMimicJointAPI` seen in Lesson 37 at work. It follows with a difference of 0.1 ~ 0.2 mm.

### Code

```python
for name in FINGER_JOINTS:
    drive(stage, name).GetStiffnessAttr().Set(GRIP_KP)          # linear joints are per meter, so the value goes in as is
    drive(stage, name).GetDampingAttr().Set(GRIP_KV)
    drive(stage, name).GetMaxForceAttr().Set(GRIP_FORCE)
```

- The fingers are joints that move in a straight line, so the values are not multiplied by π/180.
- The max force of 30 N becomes the limit of the grip force on an object. Gripping a cup is checked in a later lesson.

## 6. Putting It All Together

### One function to call

```python
def tune_pl2m(stage):
    """Conclusion of this lesson: later lessons import the robot and then call this one function."""
    tune_wheels(stage)
    tune_arms(stage)
    tune_gripper(stage)
```

- The scripts of later lessons import the robot with `import_pl2m` and then call `tune_pl2m`.

### Terminal: inside the booth

```bash
~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --booth --gui
```

- Builds the booth of Lesson 38 and runs the demo between the consultation tables.
- Without `--booth`, the same demo runs on an empty ground.

### Output

```text
Step                      x[m]    y[m]  yaw[°]   L elbow[°] L finger[mm]
Arms: driving pose      -0.000   0.000     0.0         68.7          0.0
Forward 0.25 m/s         0.994  -0.001    -0.1         68.7          0.0
Turn left 0.5 rad/s      1.001   0.000    87.2         68.7          0.0
Stop, arms: carry pose   1.001   0.000    87.4        135.9          0.0
Open gripper             1.001   0.000    87.4        135.9         44.0
Close gripper            1.001   0.000    87.4        135.9          0.0
```

- The expected value for 4 s of straight driving is 1.00 m, and for the turn 90°. The result was 0.994 m and 87.2°.
- The turn falling 2.8° short appears to come from the time the speed takes to ramp up and down.
- The arms move over 1.5 ~ 2 s with `move_arms`. While changing to the carry pose, the base position did not move even 1 mm.

### Carry pose

- Both hands come together at the same height in front of the body. It is a pose for carrying a cup upright.

### Driving with the keyboard

```bash
~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --booth --gui --keyboard
```

- Click the viewport once, then W (forward) S (back) A (left) D (right). It uses the same Differential Controller graph as Lesson 11.
- The speed limits are those of the original settings: 0.35 m/s and 0.7 rad/s.

## 7. Reference: If the Ground Is Made as a Thin Box

### Terminal

```bash
~/isaacsim/python.sh 39_pl2m_drive/pl2m_drive.py --test slab
```

- Measures the distance driven straight at 0.1 m/s for 6 s, with a plane ground and with a box (expected 0.6 m).
- The box is 9 × 6 m and its top face is 2 cm high. Only the thickness changes. There are two spots: near the center of the box and toward its edge.

### Output

```text
Ground         Spot           dist[m]
plane          near center      0.599
plane          near edge        0.599
box 2 cm       near center      0.598
box 2 cm       near edge        0.336
box 5 cm       near center      0.000
box 5 cm       near edge        0.000
box 10 cm      near center      0.597
box 10 cm      near edge        0.599
box 100 cm     near center      0.598
box 100 cm     near edge        0.595
```

### Reading the result

- On the 2 cm thick box the robot failed to move depending on the spot, and on the 5 cm box at both spots. From 10 cm on it was the same as the plane.
- The original booth has a floor plate 2 cm thick. When it was brought over as a box, the wheels spun in place at some spots during Nav2 driving, which is how this was found.
- The booth of this lesson does not have that floor plate (Lesson 38), and the robot drives on a plane ground. When you make the ground as a box, it is safer to make it thick.

## 8. Things to Try

### Change it yourself

- In `test_hold`, change the arm motion time 1.0 to 0.5 and 3.0, and see how the peak shoulder speed and the push distance change.
- Set `WHEEL_WIDTH` back to 0.05 (the original width) and see how row 4 of `--test wheels` changes.
- Run the demo with `gravity_off=False` in `tune_arms` and see how much the elbow angle of the carry pose changes.
- Drive around the booth with `--keyboard` and go up to the front of the drink stand (7.65, -2.82).

## 9. Summary

### Things to remember

- For an imported robot to move, the drive values and contact settings have to be decided. They are not in the URDF.
- Wheels: caster friction 0.002, wheel joint inertia 0.05, wheel collision width 1 cm, motor gain 100 · max 18 N·m.
- Arms: kp 500 · kv 35 + gravity off on the arm links (not gravity compensation). Grippers: kp 1800 · kv 15 · max 30 N.
- Revolute joint values in USD are per degree. Multiply the per-radian values by π/180.
- Do not change the arm targets at once; move them gradually. Changing them at once pushed the base 6 ~ 10 mm by recoil.
- When you bring values over from another simulator, measure them one by one. The motor gain 10, copied as is, made turning in place 5 % slow.

### Limits

- These results cover only straight driving, turning in place, one pose, and opening and closing, on a flat ground. Curved driving and slopes were not measured.
- The wheel joint inertia 0.05 and the wheel width 1 cm are not in the original; they were chosen by measuring. They were not compared with the real robot.
- Because gravity on the arm links is off, the 12 kg arm weight does not load the base. This differs from the original, and the next lesson covers the effect of gravity and how to compensate for it.
- Why the wheels spin in place on a thin box ground was not traced into PhysX. There are only the results measured with different thicknesses (Section 7).
- Gripping an object with the gripper and moving the arms along a trajectory have not been done yet.
- The physics solver is the default (TGS) and the physics rate is the default (60 Hz). Other settings were not measured.
- These results were checked on one lesson PC (Isaac Sim 5.1).
