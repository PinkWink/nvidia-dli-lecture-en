# 37. Importing PL-2M: A Mobile Dual-Arm Robot into Isaac Sim — Command Sheet

- The terminal commands typed in the video and their expected output, collected in order. This follows [36. Controlling the Simulator with ROS 2](../36_auto_test/README.md).

| File |
|---|
| [import_pl2m.py](import_pl2m.py) |
| [prepare_pl2m.sh](prepare_pl2m.sh) |

## 1. PL-2M

### PinkLAB's Mobile Dual-Arm Robot

- PL-2M is PinkLAB's mobile dual-arm robot. Two arms and grippers sit on a base that moves on wheels.
- Repository (the source of the URDF used in this lesson): [https://github.com/PinkWink/pinklab_robotworld2026](https://github.com/PinkWink/pinklab_robotworld2026)
- This repository moved the PinkLAB booth of Robot World 2026 into MuJoCo. From this lesson on, the same robot and booth are moved into Isaac Sim.

### Parts of the Robot

| Part | Description package | Contents |
|---|---|---|
| Base | `vicpinky_description` | 2 drive wheels + 4 casters, a place for the lidar |
| Dual arms | `openarm_description` | 2 arms with 7 joints each (OpenArm v1.0) |
| Gripper | `openarm_description` | 2 parallel grippers, each with two fingers that move facing each other |
| Combined | `mobile_openarm_description` | The plate that joins the two above, 4 camera mounts, the logo |

- It is 0.66 m wide, 0.50 m deep and 1.11 m tall, and its mass is 90.2 kg (from the URDF).
- `openarm_description` and `mobile_openarm_description` are under the Apache-2.0 license.

### What Comes from Lesson 37 On

| Lesson | Contents |
|---|---|
| 37 (this one) | Build the URDF, import it into Isaac Sim and stand it on the ground |
| Next | Drive on the wheels, and set drive values so the arms and grippers move properly |
| After that | Build the booth environment → plan arm paths with ROS 2 and MoveIt → pick up objects |

- The order is the same as for Pinky Pro in Lesson 11. The differences are that there are now 20 joints and that the robot has arms.
- The order of the later lessons may change along the way.

## 2. Building the URDF

### Terminal: Prepare Everything with the Script

```bash
cd ~/nvidia-dli-lecture
git pull
bash 37_pl2m_import/prepare_pl2m.sh
```

- You need: ROS 2 Jazzy from Lesson 7, and `git` · `colcon` · `xacro` installed in Lesson 11.
- It clones the repository → builds the description packages → builds the URDF, all in one go.

### Output

```text
[1/3] Cloning the repository: /home/student/pinklab_robotworld2026
Cloning into '/home/student/pinklab_robotworld2026'...
[2/3] Building the description packages: vicpinky_description openarm_description mobile_openarm_description
...
Summary: 3 packages finished [1.31s]
[3/3] xacro → URDF
  47 links, 46 joints

Ready: /home/student/nvidia-dli-lecture/work/pl2m/pl2m.urdf
```

- `/home/student` is the home folder of the lesson PC. Your own home folder appears there.
- The cloned repository is in `~/pinklab_robotworld2026`. On the lesson PC it took 564 MB after the build (most of it is mesh files).

### By Hand ①: Clone the Repository

```bash
git clone --depth 1 https://github.com/PinkWink/pinklab_robotworld2026.git ~/pinklab_robotworld2026
```

- `--depth 1` = download only the current state, without the past history.

### By Hand ②: Build Only the Three Description Packages

```bash
cd ~/pinklab_robotworld2026
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vicpinky_description openarm_description mobile_openarm_description
source install/setup.bash
```

- The repository also has MuJoCo · Nav2 · MoveIt packages, but the three description packages are enough to build the URDF.

### By Hand ③: xacro → URDF

```bash
mkdir -p ~/nvidia-dli-lecture/work/pl2m
xacro src/mobile_openarm_description/urdf/mobile_openarm.urdf.xacro ros2_control:=false \
  | sed "s|package://\([A-Za-z0-9_]*\)/|$HOME/pinklab_robotworld2026/src/\1/|g" > ~/nvidia-dli-lecture/work/pl2m/pl2m.urdf
```

- `sed` rewrites the mesh file locations from `package://package/...` to real folder paths. With three packages, Isaac Sim may fail to find the locations.
- `ros2_control:=false` = leave out the motor control settings of the real robot and take only the robot's shape and joints.

## 3. Reading the URDF

### Terminal

```bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --read-only
```

### Output: Counts per Part

```text
Robot name: mobile_openarm, 47 links, 46 joints (20 moving joints), total mass 90.2 kg
Part  Links Mass[kg]   Moving
base     12     64.2        2
arms     18     25.5       14
hands     8      0.4        4
camera    9      0.0        0
```

- Most of the mass (64.2 kg) is in the base. The heavy base keeps the robot from tipping over even when an arm is stretched out.
- The 9 camera links are placeholders with no mass and no shape.

### Output: The 20 Moving Joints

```text
Moving joint                 Type        Axis     Range             Effort  Note
left_wheel_joint             continuous  0 0 1    no limit               -
right_wheel_joint            continuous  0 0 -1   no limit               -
openarm_left_joint1          revolute    0 0 1    -200 ~ 80°            40
openarm_left_joint2          revolute    -1 0 0   -190 ~ 10°            40
openarm_left_joint3          revolute    0 0 1    -90 ~ 90°             27
openarm_left_joint4          revolute    0 1 0    0 ~ 140°              27
openarm_left_joint5          revolute    0 0 1    -90 ~ 90°              7
openarm_left_joint6          revolute    1 0 0    -45 ~ 45°              7
openarm_left_joint7          revolute    0 -1 0   -90 ~ 90°              7
...
openarm_left_finger_joint1   prismatic   0 -1 0   0 ~ 44 mm            333
openarm_left_finger_joint2   prismatic   0 1 0    0 ~ 44 mm            333  follows openarm_left_finger_joint1
```

- The right arm (`openarm_right_...`) has the same layout, so it is left out.
- Among the arm joints, the shoulder side (40 N·m) is strong and the wrist side (7 N·m) is weak.
- The fingers are joints that move in a straight line (prismatic). The second finger is a joint that **follows** the first one (mimic).

## 4. Importing into Isaac Sim

### Preparation

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- The order is the same as Section 4 of Lesson 11. Only the file name and the joint table are different.

### New Scene with File > New

### Click File > Import

### Type ~/nvidia-dli-lecture/work/pl2m/ in the Path Field at the Top → Enter

- Write your own home folder in place of `~` (e.g. `/home/myname/nvidia-dli-lecture/work/pl2m/`).

### Click pl2m.urdf — the Options Appear on the Right

### Select Links: Moveable Base

- The robot moves on wheels, so it is not fixed to the ground.

### left_wheel_joint in the Joint Table: Click the Target Cell and Choose Velocity

### left_wheel_joint = Velocity

- Wheels are driven by velocity, not by angle. Leave the arms and fingers at Position.

### Scroll the Joint Table Down

- The table shows only five rows at a time. `right_wheel_joint` is on the twentieth row.

### right_wheel_joint = Velocity

### Click Import

### Save Location Confirmation Window → Yes

- It confirms that the import result (USD) will be saved in the `pl2m` folder next to the URDF.

### /World/mobile_openarm Appears

- The name follows the robot name in the URDF (`mobile_openarm`).
- There is no ground and no light yet, so it looks dark.

## 5. Putting It on the Ground

### Create > Environments > Flat Grid

### Turn Off the Eye Icon of Environment in the Stage

- Flat Grid contains a light, so the default light of the new scene is turned off (same as Lesson 11).

### Select mobile_openarm → Translate Z = 0.05

### Play for 3 Seconds — It Stays Standing

- It settles from 5 cm up and stands with `base_link` at a height of 0.087 m.
- The physics solver stays at the default (TGS). The "standing still but slowly turning" behavior seen with Pinky Pro did not appear in 5 seconds (moved 0.0 mm, rotated 0.00°).

## 6. Reading the Import Result

### Terminal: The Same Thing in Code

```bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py
```

- It does with commands what Sections 4 · 5 did in the window. After the import it prints the result as tables and checks that the robot stays standing for 5 seconds.
- In the code the robot is renamed to `/World/pl2m`.

### Output: Rigid Bodies and Joints

```text
Imported robot: /World/pl2m
33 rigid-body links (total mass 90.2 kg), 10 empty links that did not become rigid bodies
32 joints = 20 moving joints + 12 fixed joints, Articulation Root = base_footprint
```

- Of the 47 links in the URDF, the empty links with no mass do not become rigid bodies and come in as Xforms under the parent link (same as Lesson 11).
- The total mass of 90.2 kg is the same as in the URDF.

### Output: Drive Values of the Joints

```text
Moving joint                 Axis Stiffness   Damping  Max Force  Note
left_wheel_joint             Z         0.00     2.151   no limit
openarm_left_joint1          Z       432.07     0.173       40.0
openarm_left_joint2          X       388.68     0.155       40.0
openarm_left_joint3          Z       380.71     0.152       27.0
openarm_left_joint4          Y       250.83     0.100       27.0
openarm_left_joint5          Z        85.22     0.034        7.0
openarm_left_joint6          X        31.11     0.012        7.0
openarm_left_joint7          Y         5.56     0.002        7.0
openarm_left_finger_joint1   Y         0.51     0.000      333.0
openarm_left_finger_joint2   Y            -         -          -  follows openarm_left_finger_joint1 (PhysxMimicJointAPI:rotY)
...
right_wheel_joint            Z         0.00     2.151   no limit
```

- These are the same values as the result imported through the window (all 20 joints compared on the lesson PC).
- Max Force is the effort limit of the URDF, brought in as it is.

### Who Decided the Stiffness

- The URDF has no drive strength. The Importer sets it with the **Natural Frequency** mode: Stiffness = inertia the joint turns × 25².
- That is why the shoulder (432), which turns something heavy, is large, and the light wrist (5.56) and finger (0.51) are small.
- These are defaults that make the robot "at least move". Values matched to the real motors are set in the next lesson.

### Joints That Follow Another Joint

- The second finger joint has no Drive; `PhysxMimicJointAPI` is applied to it instead.
- Moving only the first finger joint makes the second one follow, so the two fingers open and close together.
- This lesson only checked that it came in. Whether it really follows is checked in the next lesson.

## 7. Bending the Elbow

### Click joints > openarm_left_joint4

- Expand mobile_openarm > joints in the Stage to see the 32 joints. `openarm_left_joint4` is the left elbow.

### Property: Drive Target Position = 90

- Below it you can see the Stiffness 250.83 and Damping 0.100 set by the Importer.

### Play for 3 Seconds — the Left Arm Bends Forward

- The actual joint angle was 90.0°. The base stayed in place and only its heading changed by 0.1°.

### In Code

```bash
~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --elbow 90 --seconds 6
```

```text
 Time[s]     x[m]     y[m]     z[m]   Yaw[°]  L. elbow[°]
     0.0    0.000    0.000    0.087      0.0          0.0
     1.0    0.000    0.000    0.087      0.0         90.0
...
     6.0    0.000    0.000    0.087      0.0         90.0
Result: over 6 s, moved 0.1 mm, rotated -0.00°, left elbow 90.0°.
```

## 8. Reading the Code

### Import

```python
_, robot = omni.kit.commands.execute("URDFParseFile", urdf_path=urdf_path, import_config=config)
for name in robot.joints:
    joint = robot.joints[name]
    if joint.type == _urdf.UrdfJointType.JOINT_FIXED:
        continue
    drive = joint.drive
    drive.set_drive_type(_urdf.UrdfJointDriveType.JOINT_DRIVE_FORCE)             # Drive Type: Force (window default)
    drive.strength = interface.compute_natural_stiffness(robot, name, drive.natural_frequency)
    if name in WHEEL_JOINTS:
        drive.set_target_type(_urdf.UrdfJointTargetType.JOINT_DRIVE_VELOCITY)    # wheels: Target = Velocity
    else:
        drive.damping = 2 * joint.inertia * drive.natural_frequency * drive.damping_ratio
```

- This is `import_pl2m` in `37_pl2m_import/import_pl2m.py` (only part of it is shown). It writes out the same calculation the joint table of the window does.
- Drive Type must be set to Force first to get the same values as the window. If you leave it out, every joint comes in with Stiffness 625 (checked on the lesson PC).

### Other Ways to Run

```bash
~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --gui                              # watch in a window
~/isaacsim/python.sh 37_pl2m_import/import_pl2m.py --save work/pl2m/pl2m_scene.usd    # save the scene
```

- The saved scene was 112 MB on the lesson PC.

## 9. Summary

### Key Points

- PL-2M is imported by building a single URDF from three description packages (base · dual arms · combined).
- The import order is the same as for Pinky Pro: Moveable Base, Velocity for the wheels only, Position for the rest.
- Of the 47 links, 33 become rigid bodies, and there are 20 moving joints (2 wheels + 14 arm + 4 finger).
- The drive values are defaults that the Importer sets in proportion to inertia. The wrists and fingers are very weak.
- With the default solver (TGS) it stayed standing for 5 seconds.

### Limits

- Only standing and a single left elbow were checked. Driving on the wheels, the other joints and the grippers have not been moved yet.
- The 4 casters are fixed spheres in the URDF. How their friction with the ground affects driving is checked in the next lesson.
- Standing was watched for only 5 ~ 6 seconds. Longer times were not checked.
- These are results checked on one lesson PC (Isaac Sim 5.1).
