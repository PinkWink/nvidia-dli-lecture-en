# 8. Importing a URDF Robot: Reading carter.urdf · URDF Importer — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. In Lessons 4 ~ 7 the robot was built by hand; here it is imported from a blueprint file (URDF).

## 1. Preparing the Carter URDF

- Copy the URDF of Carter, an example robot that ships with Isaac Sim, into the work folder.

```bash
cd ~/nvidia-dli-lecture
git pull
mkdir -p work
cp -r ~/isaacsim/exts/isaacsim.asset.importer.urdf/data/urdf/robots/carter work/
ls work/carter work/carter/urdf work/carter/meshes
```

```text
work/carter:
meshes  urdf

work/carter/meshes:
caster_wheel.obj  chassis.obj  pivot.obj  side_wheel.obj

work/carter/urdf:
carter.urdf
```

## 2. Reading the URDF

```bash
grep -n "<link\|<joint" work/carter/urdf/carter.urdf
```

```bash
~/isaacsim/python.sh 08_urdf_import/import_carter.py --read-only
```

- This prints the tables of 7 links and 6 joints (the same as the first part of the output in section 4 below). It finishes right away because Isaac Sim is not started.

## 3. Click Order on Screen

```bash
cd ~/isaacsim
./isaac-sim.sh
```

| Step | Action | Value |
|---|---|---|
| 1 | `File > New` | If it asks whether to save, Don't Save |
| 2 | `File > Import` | |
| 3 | Type in the path field at the top → Enter | `~/nvidia-dli-lecture/work/carter/urdf/` |
| 4 | Click `carter.urdf` | Options appear on the right |
| 5 | Links | `Moveable Base` |
| 6 | Joint Configuration | `Natural Frequency` (default) |
| 7 | Target in the joint table | `left_wheel` · `right_wheel` = `Velocity`, `rear_axle` · `rear_pivot` = `None` |
| 8 | `Import` → window that confirms the save location | `Yes` |
| 9 | Expand `carter` → `joints` in the Stage | 6 joints |
| 10 | `File > Save As` | `~/nvidia-dli-lecture/work/carter_gui.usd` |

- The import result is also saved as `work/carter/urdf/carter/carter.usd`.

## 4. The Same Import in Code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 08_urdf_import/import_carter.py
```

```text
URDF: /home/pw/nvidia-dli-lecture/work/carter/urdf/carter.urdf
Robot name: carter, 7 links, 6 joints
Link               Mass[kg]  Collision shape
chassis_link          45.88  box (.55 .40 .54 m)
left_wheel_link    4.195729  cylinder (radius 0.240 m, width 0.1 m)
right_wheel_link   4.195729  cylinder (radius 0.240 m, width 0.1 m)
rear_pivot_link    0.579519  box (.09 .08 .12 m)
rear_wheel_link        1.25  cylinder (radius 0.076 m, width 0.04 m)
com_offset             20.0  box (.25 .25 .1 m)
imu                      .1  box (.1 .1 .1 m)
Joint        Type        Parent → child                       Axis    Position (x y z)
com_joint    fixed       chassis_link → com_offset            0 1 0   -.3 0 0
imu_joint    fixed       chassis_link → imu                   0 1 0   0 0 0
left_wheel   continuous  chassis_link → left_wheel_link       0 1 0   0 0.31420517 0
right_wheel  continuous  chassis_link → right_wheel_link      0 1 0   0 -0.31420517 0
rear_pivot   continuous  chassis_link → rear_pivot_link       0 0 1   -0.31613607 0 -.0758
rear_axle    continuous  rear_pivot_link → rear_wheel_link    0 1 0   -.03809695 0 -.08961022
Imported robot: /World/carter, 7 links (rigid bodies): chassis_link, com_offset, imu, left_wheel_link, rear_pivot_link, rear_wheel_link, right_wheel_link
Articulation Root: /World/carter/chassis_link
Joint        USD type               Axis Body 0 → Body 1                      Stiffness   Damping
com_joint    PhysicsFixedJoint      -    chassis_link → com_offset                    -         -
imu_joint    PhysicsFixedJoint      -    chassis_link → imu                           -         -
left_wheel   PhysicsRevoluteJoint   Y    chassis_link → left_wheel_link             0.0     307.9
rear_pivot   PhysicsRevoluteJoint   Z    chassis_link → rear_pivot_link             0.0       0.0
rear_axle    PhysicsRevoluteJoint   Y    rear_pivot_link → rear_wheel_link          0.0       0.0
right_wheel  PhysicsRevoluteJoint   Y    chassis_link → right_wheel_link            0.0     307.9
 time[s]      body z[m]
     0.0          0.300
     0.5          0.240
     1.0          0.240
     1.5          0.240
     2.0          0.240
Result: It stands on the ground on its wheels. Body height 0.24 m = wheel radius.
```

- Log lines such as `[Warning]` appear before and after these tables. This is normal.

- Wheel Damping 307.9 = the square of Natural Frequency 25 (625) × the inertia turned by the joint (0.493). It is the same value shown in Property on screen.

## 5. Try Changing It

```bash
~/isaacsim/python.sh 08_urdf_import/import_carter.py --fixed-base
~/isaacsim/python.sh 08_urdf_import/import_carter.py --gui
~/isaacsim/python.sh 08_urdf_import/import_carter.py --save work/carter_scene.usd
```

| Option | Result |
|---|---|
| (none) Moveable Base | Falls from 0.3 m and stands on its wheels (body height 0.24 m) |
| `--fixed-base` Static Base | The body is fixed at 0.30 m |
| `--gui` | Watch in a window (close the window to finish) |
| `--save PATH` | Saves the scene before Play as USD |

## Troubleshooting

| Symptom | Fix |
|---|---|
| `URDF file not found` | Run the `cp -r` command in section 1 first |
| `carter.urdf` does not show in the Import window | Type the path field through the final `/` and press Enter. Check that the file type at the bottom right is All Supported Files |
| The imported robot floats with no ground | Normal. The ground is added in Lesson 9 |
| A window asks whether to overwrite (URDF Confirm Overwrite) | It has been imported before → `Yes` |

## All Options

| Option | Meaning |
|---|---|
| `--urdf PATH` | URDF to import (default: `work/carter/urdf/carter.urdf`) |
| `--read-only` | Only reads the URDF and finishes |
| `--fixed-base` | Imports as Static Base |
| `--seconds S` | Time to simulate (default 2) |
| `--gui` | Opens a window |
| `--save USD` | Saves the scene before Play |

- Next: [9. Driving the Imported Robot](../09_carter_drive/README.md)
