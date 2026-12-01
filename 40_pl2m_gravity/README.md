# 40. Gravity on the PL-2M Arms: Effects and Compensation — Command Sheet

- The terminal commands typed in the video and the expected output, collected in order. It follows [39. Moving PL-2M](../39_pl2m_drive/README.md).

| File |
|---|
| [pl2m_gravity.py](pl2m_gravity.py) |

## 1. What Lesson 39 Put Off

### Result of this lesson

- Gravity compensation is added only to the left arm, and both arms move to the same poses. The arm gains are lowered to 1/10 in this demo so the difference is easy to see.
- The right arm, without compensation, sags 13.5°. The left arm, with compensation, stays within 0.4°.

### What Lesson 39 did

- Lesson 39 turned off gravity on the arm links so that only the arm motion could be checked.
- The original MuJoCo settings leave gravity on and make the joints output extra torque equal to the arm weight (`bias_compensation: true`).
- This lesson turns gravity back on, finds the torque that gravity makes with a formula, then adds compensation to one arm only and compares it with the other arm.

### Three ways to handle gravity

- Drive only: the drive outputs force only when the arm has sagged. Sag remains.
- Drive + gravity compensation: the needed force is added in advance. The arm does not sag, and the weight of the arms rests on the base as it should.
- Gravity off on the arm links: the arm does not sag, but the weight of the arms disappears. The force the ground holds up drops from 894 N to 776 N.

### Order of topics

| Section | Question |
|---|---|
| 2 · 3 | How much torque does gravity make at a joint (formula, reading) |
| 4 · 5 | Why does the arm sag with the drive only, and how is compensation added (formula, code) |
| 6 | How do the two arms differ when only one arm is compensated (position, torque) |
| 7 ~ 9 | Comparison with other methods, solver iteration count, common mistakes |
| 10 ~ 12 | Weight resting on the base, while moving, weak-arm demo |
| 13 | Background: how do commercial robot arms handle gravity |

## 2. Formula: The Torque Gravity Makes at a Joint

### One link

- The weight m·g pulls down at the center of mass. The torque the joint has to hold is weight × horizontal distance seen from the joint.
- It is largest when the arm is stretched out horizontally, and 0 when the arm hangs down or stands straight up.

### Several links

- One joint holds up every link attached after it. For each link, compute weight × horizontal distance and add them up.
- The horizontal distance is measured from the joint axis to the center of mass of the link, in the direction perpendicular to the axis. It is signed.
- When the pose changes, the positions of the centers of mass change, so this value is a function of the pose. It is written g(q).

### Terminal: computing with the formula

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test formula
```

- The arms reach forward, and for each link attached after left arm joint 1 the mass and horizontal distance are extracted and added up with the formula above.

### Output: joint 1

```text
Arms reached forward, left arm joint 1
link                       mass[kg]  horiz. dist.[m] m·g·dist [N·m]
openarm_left_link1            1.142            0.000           0.00
openarm_left_link2            0.278           -0.033          -0.09
openarm_left_link3            1.074           -0.157          -1.65
openarm_left_link4            0.635           -0.283          -1.76
openarm_left_link5            0.616           -0.359          -2.17
openarm_left_link6            0.475           -0.436          -2.03
openarm_left_link7            0.466           -0.506          -2.31
openarm_left_right_finger     0.036           -0.560          -0.20
openarm_left_left_finger      0.036           -0.560          -0.20
openarm_left_hand             0.127           -0.538          -0.67
total                         4.884                          -11.08     PhysX value -11.08
```

- 4.88 kg is attached after joint 1. The links near the fingertip are light, but they are far away, so their share is large.
- The sum, -11.08 N·m, is equal to the value PhysX computes.

### Output: three poses, seven joints

```text
forward: left arm joints 1 ~ 7 [N·m]
  formula  -11.08   -0.00    0.05    4.18    0.06   -0.00   -0.53
  PhysX    -11.08   -0.00    0.05    4.18    0.06   -0.00   -0.53
side: left arm joints 1 ~ 7 [N·m]
  formula    0.10  -11.08    0.05   -0.00    0.01    0.53    0.00
  PhysX      0.10  -11.08    0.05   -0.00    0.01    0.53    0.00
carry: left arm joints 1 ~ 7 [N·m]
  formula   -4.95   -1.29   -2.22    0.01    0.38    0.06    0.53
  PhysX     -4.95   -1.29   -2.22    0.01    0.38    0.06    0.53
```

- The 21 joint values of the three poses agree to the second decimal place. This confirms that the value PhysX returns is the value of this formula.

### Code: the formula as it is

```python
for name in after:
    index = names.index(name)
    center = world(stage, name).Transform(Gf.Vec3d(*[float(v) for v in centers[index][:3]]))
    arm = Gf.Dot(axis, Gf.Cross(center - point, up))          # horizontal distance seen from the axis (signed)
    rows.append((name, float(masses[index]), arm, float(masses[index]) * GRAVITY * arm))
```

- `after` is the links attached after the joint, and `axis` and `point` are the joint axis and a point on the axis. They are read from `physics:body1`, `physics:localPos1` and `physics:axis` of the joint Prim.
- The masses and centers of mass are read with `get_masses()` and `get_coms()`. The function name is `gravity_torque`.

## 3. Reading from PhysX

### Terminal

```bash
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test read
```

- There is no need to add things up with the formula every time. PhysX computes the same value. Read it in six poses.

### Output

```text
Number of values 26 = root 6 + joints 20
pose       root up[N]    root pitch[N·m]   left arm joints 1 ~ 7 [N·m]
down            894.2              -0.19      0.11   -0.06   -0.00   -0.04   -0.00    0.06   -0.00
driving         894.2              -8.02     -3.81   -0.06   -0.00    3.88    0.06    0.02   -0.50
carry           894.2             -10.33     -4.95   -1.29   -2.22    0.01    0.38    0.06    0.53
forward         894.2             -22.57    -11.08   -0.00    0.05    4.18    0.06   -0.00   -0.53
backward        894.2              20.32     10.36   -0.02   -0.05   -3.91   -0.06    0.02    0.49
side            894.2              -0.21      0.10  -11.08    0.05   -0.00    0.01    0.53    0.00
```

- With the arms down, the force needed at the joints is almost 0. Reaching forward puts 11.08 N·m on joint 1, and reaching to the side puts 11.08 N·m on joint 2.

### Structure of the values

| Entry | Meaning |
|---|---|
| 0 ~ 2 | Force on the root (x, y, z) |
| 3 ~ 5 | Moment on the root (about the x, y, z axes) |
| 6 ~ 25 | 20 joints (2 wheels · 14 arm joints · 4 fingers) |

- PL-2M is a robot that is not fixed to the ground, so 6 root entries come first. A robot arm fixed to the ground gives only the joint values.
- The upward force on the root, 894.2 N, is the weight of the whole robot (91.15 kg × 9.81).
- The root has no motor. The 6 root entries cannot be compensated; the ground holds them up through the wheels and casters (Section 10).

### Code: reading the values

```python
self.physics = omni.physics.tensors.create_simulation_view("numpy")
self.robot = self.physics.create_articulation_view(ROOT)
self.names = list(self.robot.shared_metatype.dof_names)
self.dofs = np.array([self.names.index(name) for name in joints])
# A robot not fixed to the ground has the root in the first 6 entries (3 forces + 3 moments); the joints come after
self.shift = (0 if self.robot.shared_metatype.fixed_base else 6) if shift is None else shift
```

- `ROOT` is the root of the articulation, `/World/pl2m/base_footprint`. It must be created after Play.
- The values are read with `self.robot.get_gravity_compensation_forces()`. Check the order of the joints with `dof_names`. The left arm and the right arm alternate.

### Why the robot weighs 91.15 kg

- Adding up all the masses written in the URDF gives 90.15 kg. The PhysX value is 1.00 kg more than that.
- The `base_footprint` link, which has no mass in the URDF, had been given 1.0 kg.

## 4. Formula: Why the Arm Sags with the Drive Only

### A position drive is a spring

- The torque a position drive outputs is proportional to the difference from the target. When the difference is 0, the torque is 0 too.
- To output the torque that holds the weight, the arm has to sag by that much. Sag = gravity torque ÷ kp.
- For joint 1 in the forward reach pose the estimate is 1.27°. Section 6 measures it.

## 5. Formula and Code: Gravity Compensation

### Adding g(q) to the drive

- Instead of waiting for the arm to sag, the g(q) found in Section 2 is added to the joints in advance.
- The gravity term of the equation of motion is cancelled. The drive no longer has to hold the weight, and the arm stops exactly at the target.
- The original MuJoCo settings add the C term as well (`qfrc_bias`). The C term appears only when moving. Section 11 measures it.

### Code: adding it every physics step

```python
def _on_step(self, dt):
    efforts = np.zeros((self.robot.count, self.robot.max_dofs), dtype=np.float32)
    if self.enabled:
        needed = self.robot.get_gravity_compensation_forces()
        if self.coriolis:                                     # also the forces that appear when moving (Coriolis, centrifugal)
            needed = needed + self.robot.get_coriolis_and_centrifugal_compensation_forces()
        efforts[:, self.dofs] = needed[:, self.shift + self.dofs]
    self.robot.set_dof_actuation_forces(efforts, self._every)
```

- g(q) is a function of the pose, so it is read again and applied every physics step.
- The torque applied with `set_dof_actuation_forces` is separate from the torque the position drive outputs, and the two are added. The sum is the τ of the formula.
- It is applied only to the joints given in `joints`. The default is the 14 arm joints. The original also compensates only the arm joints, not the fingers.

### Code: having it called every step

```python
self.enabled, self.coriolis = True, coriolis
self._every = np.arange(self.robot.count)
self._sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_step)
```

- This is the event that is called every physics step. It is the same one used by the falling cube of Lesson 3 and by `Sim` in `common/sim.py`.

### How to use it

```python
prepare_pl2m(stage)                      # same as tune_pl2m of Lesson 39, but gravity on the arm links stays on
sim = Sim(app)
sim.play()
sim.run(1.0)
compensation = GravityCompensation()     # create it after Play
```

- To finish, call `compensation.stop()` and then `sim.stop()`.
- The joints can be chosen, as in `GravityCompensation(joints=LEFT_ARM)`. The next section does this.

## 6. Comparing with Compensation on One Arm Only

### Terminal

```bash
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test compare --out work/pl2m/gravity_compare.json
```

- Compensation is added only to the 7 joints of the left arm. The right arm holds with the drive only. Both arms have the same gains (kp 500 · kv 35).
- Both arms move to the same poses in the order forward → side → carry → down, and position and torque are logged every physics step.

### Output

```text
              left arm (drive + comp.)     right arm (drive)      right hand
pose    joint error[°] drive[Nm] comp.[Nm]   error[°] drive[Nm] lower by[mm]
forward     1     0.08      0.00    -11.08       1.66    -11.08         15.4
side        2     0.06     -0.00    -11.08       1.27    -11.08         11.5
carry       1     0.09     -0.00     -4.95       0.73     -4.96          4.5
down        1    -0.00      0.01      0.09      -0.01      0.09          0.0
```

- For each pose, only the one joint that needs the most force is listed. The signs of the right arm values are matched to the left arm.
- In the same pose the right hand is 4.5 ~ 15.4 mm lower than the left hand.

### Comparing position

- The error while moving is similar for the two arms. The difference is the value that remains after stopping.
- The right arm (drive only) stops at 1.66° and 1.27°. The left arm (compensated) returns to 0.08° and 0.06°.

### Comparing torque

- The torque held while stopped is the same for both arms (11.08 N·m). What differs is who outputs it.
- In the right arm the drive outputs 11.08 N·m. To output that torque it sags 1.66°.
- In the left arm the compensation outputs 11.08 N·m, and the torque from the drive is 0.00 N·m. The drive works only when moving.

### Reading the result

- The estimate in Section 4 was 1.27° and the measured value is 1.66°. Section 8 looks at why it sags more.
- The torque from the drive was found by subtracting the torque added as compensation from the total torque the joint is holding. These are `get_dof_projected_joint_forces()` and `get_dof_actuation_forces()`.
- This comparison was measured at one time inside one robot. The motion of the base and the physics settings apply equally to both arms.

## 7. Comparison with Other Methods

### Terminal

```bash
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test sag --out work/pl2m/gravity_sag.json
```

- This time both arms use the same method, and four methods are run one after another. Raising only the gains and the method of Lesson 39 are included.

### Output: joint error

```text
Largest joint error [°]
                      down   driving     carry   forward  backward      side
grav. off (L39)       0.12      0.11      0.28      0.10      0.11      0.06
grav. on, drive       0.15      0.62      0.75      1.69      1.55      1.31
grav. on, kp x4       0.06      0.19      0.28      0.51      0.47      0.32
grav. on + comp.      0.14      0.12      0.28      0.11      0.11      0.06
```

- With compensation, the result equals the gravity-off case within 0.02°.
- The 0.28° in the carry pose comes from the limit of joint 6 seen in Lesson 39. It has nothing to do with gravity.

### Output: distance the hand dropped

```text
Distance the hand dropped [mm] (difference from the gravity-off case)
                      down   driving     carry   forward  backward      side
grav. off (L39)        0.0       0.0       0.0       0.0       0.0       0.0
grav. on, drive       -0.0       5.4       4.7      15.8      15.8      12.0
grav. on, kp x4        0.0       1.4       1.3       4.7       4.4       2.6
grav. on + comp.      -0.0       0.0       0.1       0.1       0.0       0.1
```

### As a figure

- With the drive only, the hand sags 5 ~ 16 mm. The farther the arm reaches, the larger the sag.
- Raising the gain 4 times reduces it to 1.3 ~ 4.7 mm, but it does not become 0. That is because sag = gravity torque ÷ kp.
- With compensation it is 0.1 mm or less.

### Raising only the gains

- Raising kp 4 times (2000) reduces the sag to 1/3 ~ 1/5. It does not go away.
- kv was raised 2 times (70) as well. How far the gains can be raised, and what gets worse when they are raised, was not measured.

## 8. Why the Sag Is Larger than the Estimate

### Terminal

```bash
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test solver
```

- The arms reach forward, and the error of joint 1 is measured while the solver iteration count of the articulation is changed to 4 · 32 · 64 · 255.

### Output

```text
case            iter.   L joint 1 err[°]   force / kp [°]
drive only          4               4.99             1.26
drive only         32               1.69             1.27
drive only         64               1.46             1.27
drive only        255               1.29             1.27
drive + comp.       4               0.69             0.00
drive + comp.      32               0.08             0.00
drive + comp.      64               0.04             0.00
drive + comp.     255               0.01             0.00
```

### Reading the result

- As the iteration count goes up, the error approaches the estimate of 1.27° (1.29° at 255 iterations).
- The imported robot has 32 iterations, and then the error is 1.69°. With too few iterations the drive behaves softer than the kp that was set.
- With compensation the error is 0.08° even at 32 iterations. Almost no force is left for the drive to hold, so the softness of the drive does not show.

### Code: iteration count

```python
PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(ROOT)).CreateSolverPositionIterationCountAttr(iterations)
```

- The attribute name is `physxArticulation:solverPositionIterationCount`. It is on the root Prim of the articulation.
- More iterations mean more computation time. How much slower it gets was not measured. This lesson keeps 32 iterations.

## 9. Two Common Mistakes

### Terminal

```bash
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test wrong
```

- In the forward reach pose, the correct case is compared with two mistakes.

### Output

```text
case                         max error[°]   L joint 1 err[°]  hand z[m]
correct: gravity on                  0.11               0.08      0.828
mistake 1: no root skip            169.84             169.84      0.716
mistake 2: gravity off               1.57              -1.54      0.847
```

### Mistake 1: not skipping the 6 root entries

- If the first 20 of the 26 values are used as the joint values, the weight of the robot, 894.2 N, goes in as the torque of one joint.
- Joint 1 went 169.84° off. The arm goes somewhere completely different from the target.
- In 5.1, `Articulation.get_generalized_gravity_forces()` of `isaacsim.core.prims` returned only 20 values, and the third of them was 894.2. The 6 root entries are mixed into those values. That is why this lesson uses `omni.physics.tensors` directly.

### Mistake 2: compensating with gravity off

- The computation of g(q) does not take Disable Gravity of the links into account. With gravity off as in Lesson 39, the same values come out.
- Adding compensation when there is no gravity pushes the arm up. Joint 1 went up 1.54° and the hand got 19 mm higher.
- Use only one of the two: turn gravity off, or leave it on and compensate.

## 10. Effect of Gravity: Weight Resting on the Base

### Terminal

```bash
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test load --out work/pl2m/gravity_load.json
```

- The forces on the 2 wheels and 4 casters from the ground are measured in each pose. The case with arm gravity off is compared with the case with gravity on and compensated.

### Output

```text
grav. off (L39)
pose     total[N]    → [kg]   wheels front cas.  rear cas.    tilt[°]
down        776.0     79.10    775.1        0.9        0.0     -0.070
driving     776.0     79.10    775.1        0.9        0.0     -0.070
carry       776.0     79.10    775.0        0.9        0.0     -0.070
forward     776.0     79.10    775.1        0.9        0.0     -0.070
backward    776.0     79.10    775.1        0.9        0.0     -0.070
side        776.0     79.10    775.1        0.9        0.0     -0.070
grav. on + comp.
pose     total[N]    → [kg]   wheels front cas.  rear cas.    tilt[°]
down        894.2     91.15    893.6        0.0        0.6      0.066
driving     894.2     91.15    861.7       32.5        0.0     -0.070
carry       894.2     91.15    852.2       42.0        0.0     -0.070
forward     894.2     91.15    802.1       92.1        0.0     -0.070
backward    894.2     91.15    809.5        0.0       84.7      0.070
side        894.2     91.15    893.7        0.5        0.0     -0.070
```

### As a figure

- With gravity off, the force the ground holds up is 776.0 N. The mass of the arm links, 12.05 kg (118 N), is missing.
- With gravity off, the force on the casters stays at 0.9 N wherever the arms reach.
- With gravity on, the front casters take 92 N when the arms reach forward, and the rear casters take 85 N when the arms reach backward.

### Checking against the root moment

| Pose | Root pitch moment (Section 3) | Force on the casters × 0.244 m |
|---|---|---|
| driving | 8.02 N·m | 32.5 × 0.244 = 7.93 |
| carry | 10.33 N·m | 42.0 × 0.244 = 10.25 |
| forward | 22.57 N·m | 92.1 × 0.244 = 22.47 |
| backward | 20.32 N·m | 84.7 × 0.244 = 20.67 |

- The casters are 0.244 m in front of and behind the wheel axis (the URDF value).
- The casters hold up the root moment read in Section 3. The two values, measured separately, agree within 2 %.

### The center of mass of PL-2M is above the wheel axis

- With the arms down, 893.6 N of the 894.2 N weight rests on the two wheels. The casters hold almost nothing.
- The casters take load only when the arms reach out and the center of mass moves. Reaching forward moves the center of mass 25 mm forward (22.57 ÷ 894.2).
- With gravity off this change does not exist. Wherever the arms reach, the base does not notice.

### Code: the scale

```python
@staticmethod
def prepare(stage):
    for link in GROUND_LINKS:                                 # make them report contacts
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(f"{ROBOT}/{link}")).CreateThresholdAttr(0.0)
    # A robot standing still soon goes to sleep, and while asleep the contact force reads 0. Keep it awake
    PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(ROOT)).CreateSleepThresholdAttr(0.0)
```

- The contact forces are read with `get_net_contact_forces(dt)` of the view created with `create_rigid_contact_view`.
- At first the values were always 0. That was because the robot standing still was asleep. Setting `physxArticulation:sleepThreshold` to 0 keeps it awake.
- The check was whether the sum of the values read matches the weight (776.0 N, 894.2 N).

## 11. While Moving

### Terminal

```bash
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --test motion
```

- While moving from the down pose to the forward reach in 1.5 s, the largest gap between the angle and the target is measured.

### Output

```text
case                 max in motion[°]  stop + 2 s[°]
grav. off (L39)                  7.10           0.10
grav. on, drive                  8.10           1.69
grav. on + comp.                 7.09           0.11
comp. incl. motion               7.09           0.11
```

### Reading the result

- The 7° while moving is not caused by gravity. It is the same with gravity off. It appears to be because the -kv·q̇ term of the drive holds back in proportion to the speed (kv ÷ kp = 0.07 s; estimating with a top speed of 90 °/s gives 6.3°).
- Gravity adds 1.0°, and that goes away with compensation.
- Adding the C term of the Section 5 formula (Coriolis · centrifugal) as well made no difference. At this speed g(q) alone is enough.

## 12. Demo: Weak Arms

### Terminal

```bash
~/isaacsim/python.sh 40_pl2m_gravity/pl2m_gravity.py --gui
```

- The arm gains are lowered to kp 50 · kv 11, and both arms move to the same poses with compensation on the left arm only.
- Without `--gui`, only the numbers are printed, with no window.

### Output

```text
pose     L (comp.) err[°]   R (drive) err[°] L hand z[m]  R hand z[m]
forward              0.36              13.54       0.827        0.701
side                 0.20              12.50       0.827        0.711
forward              0.36              13.54       0.827        0.701
down                 0.47               0.29       0.290        0.290
```

### On screen

- The right arm sags 13.54° and its hand is 126 mm lower. The estimate from the Section 4 formula is 11.08 ÷ 50 = 0.22 rad = 12.7°.
- The left arm is at 0.36° even though kp is 1/10.

### Reading the result

- With compensation the drive does not have to hold the weight. So the arm keeps its pose even with lower gains.
- Being able to lower the gains means the arm can be made soft. This lesson did not test a soft arm.

## 13. Background: How Commercial Robot Arms Handle Gravity

### Why the user does not think about gravity

- Users of industrial robot arms and collaborative robots command only positions and paths. They do not handle joint torques directly.
- Holding against gravity is handled inside the controller made by the manufacturer. This was confirmed in the manufacturer documents below.
- Instead, there are two values the user has to enter: the direction the robot is mounted in, and the payload attached to the end effector.

### What the manufacturer documents say

| Robot | What the document says |
|---|---|
| Universal Robots (collaborative robot) | The payload mass and center of gravity settings are used to control the joint motors during Freedrive, jogging and program execution. The mounting setting tells the robot the direction of gravity |
| Franka (collaborative robot for research) | The control interface has "gravity- and friction-compensated joint torque commands" |
| ABB (industrial) | LoadIdentify finds the mass, center of gravity and moments of inertia of the tool and of the gripped object |
| FANUC (industrial) | Payload Identification estimates the payload by moving the robot. It says an accurate payload improves collision detection, speed and positioning |
| KUKA (large industrial, patent) | A configuration that fits a gas or hydropneumatic weight counterbalance system to axis 2, where the largest torque can occur |

- The methods fall into two groups: the controller computes and compensates, or a mechanical device holds up the weight.

### Value to enter 1: mounting direction

- For UR, how the robot is mounted (floor, wall or ceiling) is entered in the settings (floor 0°, wall 90°, ceiling 180°). From this value the robot knows the direction of gravity.
- For a robot standing on the floor, `set_gravity(0.0, 0.0, 9.82)` is applied internally.
- These correspond to ẑ (up) and g in the formula of this lesson.

### Value to enter 2: payload at the end effector

- The UR documents say to always enter the payload mass and center of gravity accurately, and to change them every time an object is picked or placed. They state that wrong values can lead to incorrect motion and protective stops.
- LoadIdentify of ABB and Payload Identification of FANUC are features that let the robot find these values so that the user does not have to measure them.
- In the formula of this lesson, this means one more object, the one in the hand, is added to mᵢ and cᵢ. It is the same problem as the limitation of this lesson (the object in the hand is not in the compensation).

### Holding the weight mechanically

- The KUKA patent document describes an industrial robot with a gas or hydropneumatic weight counterbalance system on the rocker (axis 2). It also mentions devices that use coil springs.
- When the device holds part of the weight, the torque the motor has to output goes down by that much.
- This is a configuration described in one patent. How current products are built was not investigated.

### Compared with this lesson

| | Commercial robot arm | PL-2M in this lesson |
|---|---|---|
| Where gravity is handled | Inside the manufacturer's controller | `GravityCompensation` (added by hand) |
| Information the user gives | Mounting direction, payload at the end effector | Gravity of the scene, masses and centers of mass in the URDF |
| Commands the user sends | Positions and paths | Positions and paths (ROS 2 · MoveIt in the next lessons) |

- The user does not have to think about it not because there is no gravity, but because the controller handles it instead.
- Whoever puts a robot into a simulator directly has to add the work of that controller. `GravityCompensation` in this lesson is that work.
- Whether the computation inside the manufacturers' controllers is the same as the formula of this lesson could not be confirmed. Only what the documents state is reported here.

### Sources

| Content | Document |
|---|---|
| UR: where the payload setting is used, what happens when it is wrong | [How to change payload and center of gravity settings using URScript](https://www.universal-robots.com/articles/ur/programming/how-to-change-payload-and-center-of-gravity-settings-using-urscript/) |
| UR: update the payload on every pick and place | [Important Deployment Points](https://universal-robots.com/articles/ur/robot-care-maintenance/important-deployment-points) |
| UR: mounting direction and direction of gravity | [Power Up the Robot](https://www.universal-robots.com/manuals/EN/HTML/SW10_15/Content/guide-inst_man_g-series/first_boot.htm), [7th axis gravity settings](https://universal-robots.com/articles/ur/programming/7th-axis-gravity-settings) |
| Franka: gravity and friction compensated torque commands | [Franka Control Interface Overview](https://frankarobotics.github.io/docs/overview.html) |
| ABB: LoadIdentify | [OmniCore operating manual 6.9.6 (ManualsLib copy)](https://www.manualslib.com/manual/2131954/Abb-Omnicore.html?page=153) |
| FANUC: Payload Identification | [Payload Identification](https://www.fanucamerica.com/products/software/robot/payload-identification) |
| KUKA: weight counterbalance system | [US20110072930A1 Industrial Robot With A Weight Counterbalance System](https://patents.google.com/patent/US20110072930A1/en) |

- These documents were opened in November 2026. Only what was checked directly against their sentences is listed.

## 14. How Later Lessons Use It

### What changes

| | Lesson 39 (`tune_pl2m`) | This lesson (`prepare_pl2m` + `GravityCompensation`) |
|---|---|---|
| Gravity on the arm links | Off | On |
| Hand sag | None | 0.1 mm or less |
| Force the ground holds up | 776 N | 894 N |
| Work done every physics step | None | Read g(q) and add it to the joints |

- Later lessons use the method of this lesson. It is the same method as the original, and the weight of the arms rests on the base.

### Code

```python
from pl2m_gravity import GravityCompensation, prepare_pl2m

robot = import_pl2m(stage, find_urdf(DEFAULT_URDF))
prepare_pl2m(stage)
sim = Sim(app)
sim.play()
sim.run(1.0)
compensation = GravityCompensation()
```

- Whether it can be used together with a graph that moves the joints from ROS 2 has not been checked yet. The next lesson checks it.

## 15. Things to Try

### Change it yourself

- Add one more pose to `REACH` and check with `--test formula` whether the formula value and the PhysX value agree.
- In `test_compare`, change the compensated arm to `RIGHT_ARM` and see whether the lines of the two graphs swap.
- Raise `STIFF_KP` to 5000 and see how the third row of `--test sag` changes.
- Lower `SOFT_KP` to 20 and run the demo to see how far the arm without compensation goes down.

## 16. Summary

### Things to remember

- The torque gravity makes at a joint = the sum of weight × horizontal distance over every link attached after it. It is a function of the pose, g(q).
- Holding with the position drive only, the arm sags by gravity torque ÷ kp. With too few solver iterations it sags more.
- Gravity compensation = adding g(q) to the drive. The torque held stays the same, and the compensation outputs it instead of the drive. The hand sag goes from 15.8 mm to 0.1 mm.
- For a robot not fixed to the ground, the first 6 entries of the values are the root. The joint values come after them.
- Turning gravity off is not compensation. The arm weight of 118 N disappears, and the base does not notice when the arms reach out.

### Limitations

- The compensation is computed from the masses of the model. The weight of an object in the hand is not included. The sag while holding an object is covered in a later lesson.
- Even with gravity off, an error of around 0.1° remains. It was seen to shrink with more iterations, but the cause was not isolated.
- The arms were moved at one speed only (90° in 1.5 s). Whether the C term is needed for faster motion was not measured.
- These results were measured on flat ground with the default physics solver (TGS) and the default physics rate (60 Hz). They were not compared with values from the real robot.
- These results were checked on one lesson PC (Isaac Sim 5.1).
