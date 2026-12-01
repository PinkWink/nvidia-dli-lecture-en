# 11. Importing Your Own Robot: Pinky Pro (Building the URDF · Import · Motors) — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It repeats the steps practiced with the Carter in Lessons 8 ~ 10, this time with PinkLAB's educational robot **Pinky Pro**.

- Official Pinky Pro repository (source of the URDF): https://github.com/pinklab-art/pinky_pro
- Required: ROS 2 Jazzy installed in Lesson 7 (used to convert the xacro files into a URDF)

## 1. Preparing the Pinky Pro URDF

- Do only one of Method A and Method B.

### Method A: All at Once with the Script

```bash
sudo apt install -y git python3-colcon-common-extensions ros-jazzy-xacro
cd ~/nvidia-dli-lecture
git pull
bash 11_pinky_import/prepare_pinky.sh
```

- It is done when the last line shows `Ready: .../work/pinky_description/urdf/pinky.urdf`.

### Method B: Line by Line by Hand

- ① Install the tools

```bash
sudo apt install -y git python3-colcon-common-extensions ros-jazzy-xacro
```

- ② Clone the official repository

```bash
mkdir -p ~/pinky_pro/src
cd ~/pinky_pro/src
git clone https://github.com/pinklab-art/pinky_pro.git
```

- ③ Build only the `pinky_description` package

```bash
cd ~/pinky_pro
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pinky_description
source install/setup.bash
```

- ④ Copy to the work folder and convert xacro → URDF

```bash
mkdir -p ~/nvidia-dli-lecture/work/pinky_description
cp -r src/pinky_pro/pinky_description/. ~/nvidia-dli-lecture/work/pinky_description/
xacro src/pinky_pro/pinky_description/urdf/robot.urdf.xacro > ~/nvidia-dli-lecture/work/pinky_description/urdf/pinky.urdf
grep -c "<link" ~/nvidia-dli-lecture/work/pinky_description/urdf/pinky.urdf
```

- `18` is the correct output (18 links).

- ⑤ Face images to show on the screen (used in Lesson 13, one frame per GIF)

```bash
~/isaacsim/python.sh ~/nvidia-dli-lecture/11_pinky_import/make_faces.py src/pinky_pro/pinky_emotion/emotion ~/nvidia-dli-lecture/work/pinky_faces
```

- If your shell is zsh, use `setup.zsh` instead of `setup.bash`.

## 2. Reading the URDF

```bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 11_pinky_import/import_pinky.py --read-only
```

```text
URDF: /home/pw/nvidia-dli-lecture/work/pinky_description/urdf/pinky.urdf
Robot name: pinky, 18 links, 17 joints
Link                 Mass[kg]  Shape
base_footprint              -  none (empty placeholder link)
base_link                 0.8  base_link.dae
l_wheel                   0.2  main_wheel.dae, collision = sphere (radius 0.028 m)
r_wheel                   0.2  main_wheel.dae, collision = sphere (radius 0.028 m)
caster_mount_link         0.1  caster_mount.dae
caster_roate_link        0.05  caster_rotate.dae
caster_wheel             0.05  caster_wheel.dae, collision = sphere (radius 0.0065 m)
robot_lamp               0.01  robot_lamp.dae
rplidar_mount            0.11  rplidar_c1.dae
rplidar_link                -  none (empty placeholder link)
front_camera_mount       0.01  camera_assy.dae
front_camera_link           -  none (empty placeholder link)
screen_mount             0.01  screen_assy.dae
ultrasonic_link             -  none (empty placeholder link)
ir_mid_link                 -  none (empty placeholder link)
ir_l_link                   -  none (empty placeholder link)
ir_r_link                   -  none (empty placeholder link)
imu_link                    -  none (empty placeholder link)
Joint                            Type        Parent → Child                           Axis
base_link_fixed_joint            fixed       base_footprint → base_link               -
l_wheel_joint                    continuous  base_link → l_wheel                      0 1 0
r_wheel_joint                    continuous  base_link → r_wheel                      0 1 0
caster_mount_fixed_joint         fixed       base_link → caster_mount_link            -
caster_rotate_joint              continuous  caster_mount_link → caster_roate_link    0 0 1
caster_wheel_joint               continuous  caster_roate_link → caster_wheel         0 1 0
robot_lamp_mount_fixed_joint     fixed       base_link → robot_lamp                   -
rplidar_mount_fixed_joint        fixed       base_link → rplidar_mount                -
rplidar_link_fixed_joint         fixed       rplidar_mount → rplidar_link             -
front_camera_mount_fixed_joint   fixed       base_link → front_camera_mount           -
front_camera_fixed_joint         fixed       front_camera_mount → front_camera_link   -
screen_mount_fixed_joint         fixed       base_link → screen_mount                 -
ultrasonic_fixed_joint           fixed       base_link → ultrasonic_link              -
ir_mid_fixed_joint               fixed       base_link → ir_mid_link                  -
ir_l_fixed_joint                 fixed       base_link → ir_l_link                    -
ir_r_fixed_joint                 fixed       base_link → ir_r_link                    -
imu_fixed_joint                  fixed       base_link → imu_link                     -
```

## 3. Click Order on Screen: Import

```bash
cd ~/isaacsim
./isaac-sim.sh
```

| Step | Action | Value |
|---|---|---|
| 1 | `File > New` | Don't Save if it asks whether to save |
| 2 | `File > Import` | |
| 3 | Type in the path box at the top → Enter | `~/nvidia-dli-lecture/work/pinky_description/urdf/` |
| 4 | Click `pinky.urdf` | The options appear on the right |
| 5 | Links | `Moveable Base` |
| 6 | Joint Configuration | `Natural Frequency` (default) |
| 7 | Target in the joint table | `l_wheel_joint` · `r_wheel_joint` = `Velocity`, `caster_rotate_joint` · `caster_wheel_joint` = `None` |
| 8 | `Import` → window confirming the save location | `Yes` |

## 4. Click Order on Screen: Ground · Motors

| Step | Action | Value |
|---|---|---|
| 9 | `Create > Environments > Flat Grid` | |
| 10 | Turn off the eye icon of `Environment` in the Stage | |
| 10-1 | Select `physicsScene` → Solver Type in Property | `PGS` |
| 11 | Select `pinky` → Translate Z | `0.05` |
| 12 | ▶ Play for 2 s → ■ Stop | It stands level (`base_link` height 0.028 m) |
| 13 | Click `pinky > joints > l_wheel_joint`, `Ctrl` + click `r_wheel_joint` → Target Velocity of Drive | `360` |
| 14 | ▶ Play for 2 s → ■ Stop → both Target Velocity | About 0.35 m forward → `0` |
| 15 | `Tools > Robotics > OmniGraph Controllers > Differential Controller` | Table below → OK |
| 16 | Select `Graphs > differential_controller > DifferentialController` in the Stage → maxLinearSpeed | `0.2` |
| 17 | maxAngularSpeed | `2.0` |
| 18 | ▶ Play → click the viewport → W · A · S · D → ■ Stop | About 0.6 m in 3 s of W |
| 19 | `File > Save As` | `~/nvidia-dli-lecture/work/pinky_gui.usd` |

### Values for the Differential Controller Window

| Field | Value |
|---|---|
| Robot Prim | `/World/pinky` |
| wheel radius | `0.028` |
| distance between wheels | `0.0961` |
| Right Joint Name | `l_wheel_joint` |
| Left Joint Name | `r_wheel_joint` |
| Use Keyboard Control (WASD) | Checked |

- **Why Solver Type is changed to PGS**: With the default solver TGS, the heading of this robot drifts 0.26° per second even while it stands still (measured on the lesson PC; 0 with PGS). The difference between the two solvers is in section 6 of the lesson article. The code (`import_pinky.py`) uses PGS automatically.

- **Caution (Isaac Sim 5.1)**: Put `l_wheel_joint` in the Right field and `r_wheel_joint` in the Left field. If you follow the field names, the turning direction is reversed (the same problem as in Lessons 5 · 9).

## 5. The Same Thing in Code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 11_pinky_import/import_pinky.py
```

```text
Imported robot: /World/pinky, 11 rigid links
Rigid link           Sensor frames under it (Xform)
base_footprint       -
base_link            imu_link, ir_l_link, ir_mid_link, ir_r_link, ultrasonic_link
caster_mount_link    -
caster_roate_link    -
caster_wheel         -
front_camera_mount   front_camera_link
l_wheel              -
r_wheel              -
robot_lamp           -
rplidar_mount        rplidar_link
screen_mount         -
Revolute joint        Axis Stiffness   Damping
caster_rotate_joint    Z        0.00     0.000
caster_wheel_joint     Y        0.00     0.000
l_wheel_joint          Y        0.00     0.443
r_wheel_joint          Y        0.00     0.443
 Time[s]     x[m]     y[m]     z[m]   Yaw[°]
     0.0    0.000    0.000    0.028      0.0
     0.5    0.041    0.000    0.028     -0.1
     1.0    0.090    0.000    0.028     -0.1
     1.5    0.140    0.000    0.028     -0.1
     2.0    0.190    0.000    0.028     -0.1
     2.5    0.240    0.000    0.028     -0.1
     3.0    0.290   -0.001    0.028     -0.1
Result: v = 0.1 m/s, ω = 0 rad/s for 3 s → moved (0.290, -0.001) m, turned -0.1°.
```

- The URDF tables of section 2 are printed first, before this.

## 6. Try Changing Things

```bash
~/isaacsim/python.sh 11_pinky_import/import_pinky.py --wheels 360 360 --seconds 2
~/isaacsim/python.sh 11_pinky_import/import_pinky.py --linear 0 --angular 1
~/isaacsim/python.sh 11_pinky_import/import_pinky.py --linear 1
~/isaacsim/python.sh 11_pinky_import/import_pinky.py --keyboard
```

| Option | Result |
|---|---|
| (none) v = 0.1 m/s | 0.290 m in 3 s, heading change -0.1° |
| `--wheels 360 360 --seconds 2` | 0.337 m in 2 s (calculation: one turn per second = 2π × 0.028 m × 2 = 0.352 m) |
| `--linear 0 --angular 1` | 166.3° to the left in 3 s (calculation 171.9°) |
| `--linear 1` | Limited to 0.2 m/s, so 0.580 m in 3 s |
| `--keyboard` | Opens a window and drives with W A S D |

## Troubleshooting

| Symptom | Fix |
|---|---|
| `URDF file not found` | Run section 1 first |
| `ROS 2 Jazzy not found` | Section 1 of Lesson 7 (installing ROS 2) |
| `colcon: command not found` · `xacro: command not found` | `sudo apt install` in ① of section 1 |
| Error at `source` (zsh) | `setup.zsh` instead of `setup.bash` |
| The imported robot looks too small | Its real size is about the size of a palm (wheel diameter 5.6 cm). Select `pinky` in the Stage and press the `F` key in the viewport |
| Pressing A turns it to the right | Check that the Right · Left fields of the controller window are filled in swapped |
| The heading drifts little by little while standing (about 16° per minute) | Solver Type of `physicsScene` is the default TGS → change to `PGS` (step 10-1) |

## All Options

| Option | Meaning |
|---|---|
| `--urdf PATH` | URDF to import (default: `work/pinky_description/urdf/pinky.urdf`) |
| `--read-only` | Only reads the URDF and exits |
| `--wheels L R` | Target Velocity of the left · right wheels without the controller [°/s] |
| `--linear V` · `--angular W` | Linear velocity [m/s] · angular velocity [rad/s] |
| `--seconds S` | Time to simulate (default 3) |
| `--keyboard` | Opens a window and drives with W A S D |
| `--gui` | Opens a window |
| `--save USD` | Saves the scene before Play |

- Next: [12. Pinky Pro Sensors](../12_pinky_sensors/README.md)
