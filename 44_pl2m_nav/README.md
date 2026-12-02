# 44. Moving Around the Booth with Nav2: Lidar · Wheel Odometry · Arrival Error — Command Sheet

- This sheet collects the terminal commands typed in the video and their expected output, in order. It follows [43. Picking Up a Cup](../43_pl2m_pick/README.md).

| File |
|---|
| [booth.py](booth.py) |
| [go_to.py](go_to.py) |
| [make_map.py](make_map.py) |
| [nav2.launch.py](nav2.launch.py) |
| [pl2m_nav.py](pl2m_nav.py) |

## 1. The Arm Has to Get There Before It Can Work

### Result of This Lesson

- The PL-2M takes a destination inside the booth and goes there by itself. It goes around the front of the drink station, the front of the consultation tables, and the start position.
- Up to Lesson 43 the robot stood in one place. To pick up a cup and carry it, it first has to go to the drink station.

### Plan for the Three Lessons

| Lesson | What it does | What the robot looks at to move |
|---|---|---|
| 44 (this one) | Move to the front of a station with Nav2 | The map and the lidar |
| 45 | Look at an ArUco marker and stand exactly at the table (docking) | The marker seen by the camera |
| 46 | Pick up a cup and carry it to another table | The two above + the arm |

- The robot moves in a different way at each stage of the job. These lessons call that stage a mode.
- The question of this lesson: can Nav2 alone make the robot stand accurately enough to pick up a cup?

### What We Make

| File | Where it runs | What it does |
|---|---|---|
| `booth.py` | Both | Station positions, the start position, the booth area |
| `make_map.py` | Terminal | Makes the map Nav2 uses |
| `pl2m_nav.py` | Isaac Sim | Booth + PL-2M + lidar + wheel odometry |
| `nav2.launch.py` · `nav2_params.yaml` | ROS 2 | Launches Nav2 |
| `go_to.py` | ROS 2 | Gives a destination and measures the arrival error |

- We use three terminals: Isaac Sim, Nav2, and one for typing commands.

## 2. The Map

### Terminal: Make the Map (Only Once)

```bash
cd ~/nvidia-dli-lecture
git pull
python3 44_pl2m_nav/make_map.py
```

```text
Original map: 240 × 180 cells, 5 cm per cell, 5428 occupied cells
Drew the border of the booth: 5914 occupied cells (+486)
Saved: /home/student/nvidia-dli-lecture/work/booth/booth_map.yaml
```

- The original repository includes a map of the booth. The original made it directly from its own MuJoCo scene. We take that map instead of making one with SLAM as in Lesson 17.
- We draw the border of the booth on it as walls.

### The Map and the Stations

- Gray is occupied. It has the walls · furniture · pillars, and no people.
- The orange points are what the robot sees with the lidar from the start position. They overlap the front faces of the furniture. The points that are not on the map are the human figures.
- A table is on the map with its whole tabletop occupied. The lidar sees only the legs and the marker board below it.

### Code: Blocking the Border of the Booth

```python
x0, y0, x1, y1 = AREA
top, left = cell(x0, y1 + resolution)          # draw on the cells just outside the border: nothing inside the booth is erased
bottom, right = cell(x1 + resolution, y0 - resolution)
grid[top, left:right + 1] = 0
grid[bottom, left:right + 1] = 0
grid[top:bottom + 1, left] = 0
grid[top:bottom + 1, right] = 0
```

- The sides of the booth without walls open straight onto the aisle. The lidar does not see that boundary.
- The robot works only inside the booth. So we draw the border on the map as walls so that Nav2 does not plan paths toward the aisle.

### Code: Station Positions

```python
STATIONS = {
    "drinks":    {"goal": (7.65, -2.82, math.pi / 2), "edge": (7.65, -1.80), "top": 0.75, "label": "drink station"},
    "consult_1": {"goal": (4.96, -1.90, 0.0),         "edge": (5.98, -1.90), "top": 0.72, "label": "consultation table 1"},
    "consult_2": {"goal": (5.06, -4.43, 0.0),         "edge": (6.08, -4.43), "top": 0.72, "label": "consultation table 2"},
    "home":      {"goal": SPAWN,                      "edge": None,          "top": None, "label": "start position"},
}
```

- `goal` is the position and heading Nav2 goes to. It is 1 m from the table edge, facing the table. The values are the original's.
- It is not a position right against the table. Getting right against it is the job of docking in the next lesson.

## 3. The Lidar

### Terminal 1: Isaac Sim

```bash
source /opt/ros/jazzy/setup.bash
~/isaacsim/python.sh 44_pl2m_nav/pl2m_nav.py
```

```text
Ready: start position (5.30, -3.20), /odom = computed from the wheels, lidar 260°. Press Ctrl+C to quit
```

- We put the PL-2M in the booth of Lesson 38 and mounted a lidar on it. The arms start in the pose for moving (transport).
- Add `--gui` to watch in a window.

### Code: Mounting the Lidar

```python
omni.kit.commands.execute(
    "RangeSensorCreateLidar", path="/Lidar", parent=LASER_LINK, min_range=LIDAR_RANGE[0], max_range=LIDAR_RANGE[1],
    horizontal_fov=360.0 if full else LIDAR_FOV, horizontal_resolution=1.0, vertical_fov=1.0, vertical_resolution=1.0,
    rotation_rate=0.0, high_lod=False, yaw_offset=0.0 if full else 180.0,      # +X of laser_link points back, so turn 180° to center the front
    draw_points=False, draw_lines=draw, enable_semantics=False)
```

- It is the same PhysX lidar as on the Pinky Pro in Lesson 12. We attach it at the `laser_link` of the URDF.
- It fires over the front 260° at 1° spacing. `/scan` is published 10 times a second.

### The Back Is Its Own Torso

- When it fires over 360°, the rays in the back 90° are blocked at 9 ~ 13 cm. The torso that carries the arms is right behind the lidar.
- If we gave that to Nav2 as is, there would always be an obstacle right behind the robot. So it fires only over the front 260°.
- Start it with `--full-lidar` to see it fire over 360°.

## 4. Wheel Odometry

### Differences from Lesson 41

| | Lesson 41 | This lesson |
|---|---|---|
| `/odom` | The ground truth the simulator knows | A value computed from how far the wheels turned |
| Compared with the real robot | Different | The same (encoders) |
| Ground truth | `/odom` is the ground truth | Published separately as `/ground_truth` |

- A real robot does not know the ground truth of its position. It only computes it from how far the wheels have turned. The original simulator does the same.
- `/ground_truth` is used only for scoring. The programs that move the robot do not look at it.

### The Formula

- The average of the distances the two wheels rolled is the forward motion, and the difference is the turn.
- When a wheel slips, the result is off by that much. The errors add up.

### Code

```python
def step(self, dt):
    now = self.view.get_dof_positions()[0][self.dofs]
    turned = (now - self.before + math.pi) % (2.0 * math.pi) - math.pi   # the joint angle wraps past one turn: use only the change in one step
    left, right = turned * WHEEL_RADIUS                              # distance the two wheels rolled [m]
    self.before = now.copy()
    forward, turn = (left + right) / 2.0, (right - left) / WHEEL_DISTANCE
    middle = self.yaw + turn / 2.0                                   # the middle heading during this step
    self.x += forward * math.cos(middle)
    self.y += forward * math.sin(middle)
    self.yaw += turn
```

- Every physics step it reads the wheel joint angles and computes the formula above as is.
- At first the second line was not there. The robot went 0.8 m and the odometry said -0.25 m. That happened because the wheel joint angle wraps when it goes past one turn.

### Check: Compare with the Ground Truth

| Motion | Ground truth | Computed from the wheels |
|---|---|---|
| Straight at 0.2 m/s for 4 s | 0.796 m | 0.797 m |
| Turn in place at 0.5 rad/s for 4 s | 112.9° | 113.1° |
| Curve at 0.2 m/s · -0.3 rad/s for 4 s | -67.5° | -67.3° |

- These were measured by sending `/cmd_vel` directly from the start position. All three cases agree within 1 mm, 0.2°.
- A single short motion agrees well. Over a long run this small difference adds up (section 6).

## 5. Launching Nav2

### Terminal 2: Nav2 and RViz

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
ros2 launch 44_pl2m_nav/nav2.launch.py
```

```text
[lifecycle_manager-9] [INFO] [lifecycle_manager]: Managed nodes are active
```

- When `Managed nodes are active` appears, it is ready. The RViz window opens with it.
- The nodes and settings follow the navigation package of the original.

### Nodes It Launches

| Node | What it does |
|---|---|
| `robot_state_publisher` | The `/tf` between links (the lidar position comes from here) |
| `map_server` · `amcl` | Publish the map, and estimate the position on the map with the lidar |
| `planner_server` | Finds the path to the destination |
| `controller_server` | Publishes the `/cmd_vel` that follows the path |
| `behavior_server` | What to do when blocked (spin in place · back up) |
| `bt_navigator` | Takes the `/navigate_to_pose` action and runs the ones above in order |

- It is the same Nav2 we used on the Pinky Pro in Lesson 18. The values tuned to the robot's size and speed are different.

### Values to Look at in the Settings

```yaml
goal_checker:
  plugin: nav2_controller::SimpleGoalChecker
  xy_goal_tolerance: 0.08
  yaw_goal_tolerance: 0.15
  stateful: true
```

- Nav2 says it has arrived once it is within 8 cm and 0.15 rad (8.6°) of the goal. This value decides the results of section 6.
- The robot footprint is set to ±0.38 m front-back and ±0.32 m left-right. Obstacles are inflated by 0.55 m around them.

### The RViz Screen

- Dark purple is the occupied part of the map. The sky blue and pink around it are the costmap with the obstacles inflated. The robot travels only through the white area.
- The green rectangle in the middle is the robot footprint, and the thin line extending from it is the planned path. The small magenta points on the obstacles are what the lidar sees.

## 6. Giving a Destination

### Terminal 3

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
python3 44_pl2m_nav/go_to.py drinks
```

```text
Gave Nav2 a destination: drink station (7.65, -2.82, 90°)
  →  arrived (11.6 s)
                        x[m]    y[m]  heading[°]
    Goal               7.650  -2.820        90.0
    Estimate (AMCL)    7.579  -2.843        83.6
    Ground truth       7.522  -2.856        81.7
    Arrival error (ground truth - goal): distance 13.3 cm, heading -8.3°
    Estimate error (estimate - ground truth): distance 5.9 cm, heading +1.9°
```

- We told it to go to the front of the drink station. It arrived 11.6 s later, and the script shows the goal · estimate · ground truth side by side.
- The estimate is where AMCL believes the robot is. The ground truth is the position only the simulator knows. The robot is standing 13.3 cm from the goal.

### Code: Giving Nav2 a Destination

```python
goal = NavigateToPose.Goal()
goal.pose.header.frame_id = "map"
goal.pose.header.stamp = self.get_clock().now().to_msg()
goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
sent = self.nav.send_goal_async(goal)
```

- It sends the position and heading in map coordinates to the `/navigate_to_pose` action. It waits until the result comes.
- If Nav2 aborts, it sends the goal once more. It is the same position, so resending is fine. The original does the same.

### Measuring over Three Laps

```bash
python3 44_pl2m_nav/go_to.py --tour 3
```

```text
 Lap Destination  Result     Time[s]  Arrival error[cm]  Heading[°]  Estimate error[cm]  Heading[°]
   1 drinks       arrived       11.3               12.0        -7.7                 5.8        +2.5
   1 consult_1    arrived       45.1                2.5        +6.8                 6.9        +0.2
   1 consult_2    arrived       15.3               11.8        -6.8                 5.5        -0.3
   1 home         arrived        9.5                4.3        +6.8                 1.5        +0.2
   2 drinks       arrived       11.6               15.5        -6.2                 8.2        +1.4
   2 consult_1    arrived       18.0                9.0        +7.6                 4.8        -0.6
   2 consult_2    arrived       15.4               12.1        -5.1                 3.1        -0.3
   2 home         arrived        9.9                6.2        +5.3                 1.4        +0.7
   3 drinks       arrived       11.3               19.7        -8.7                11.7        +0.8
   3 consult_1    arrived       18.4                7.2        +6.9                 3.2        -0.7
   3 consult_2    arrived       14.4               11.3        -5.9                 4.3        -0.4
   3 home         arrived       38.6                2.4        +6.6                 3.4        -0.1
Arrived 12 / 12 times.  Arrival error: distance mean 9.5 cm · max 19.7 cm, heading max 8.7°
```

- It goes drink station → consultation 1 → consultation 2 → start position for three laps. It arrived all 12 times. Ten legs took 10 ~ 18 s each, and two took 39 s · 45 s.
- The arrival positions were off the goal by 9.5 cm on average and 19.7 cm at most.

### Sometimes It Circles Near the Goal

| Three-lap run | Arrived on time (within 20 s) | Took long | Did not finish within 180 s |
|---|---|---|---|
| First (the table above) | 10 | 2 (39 s · 45 s) | 0 |
| Second | 11 | 0 | 1 |
| Third (up to the middle of the second lap) | 3 | 2 (41 s · 135 s) | 1 |

- These are the results of running the same three laps three times.
- It also happened in the run recorded for the video (December 2, 2026, `--tour 1`): drinks 0.1 s (the robot was already there), consult_1 17.9 s, consult_2 **timed out at 180 s** standing 7.4 cm from the goal with the heading 71.9° off, home 8.2 s. Arrived 3 / 4. A first take of the same lap arrived 4 / 4 (mean 8.0 cm). The third ran out of the set time (420 s) and did only six legs.
- On the legs that took long, the robot was standing about 9 cm past the goal. That is outside the 8 cm tolerance, so it had not arrived, and it kept turning in place trying to go back. Nav2 printed `Failed to make progress`.
- We did not fix this in this lesson. The docking of Lesson 45 cancels the goal and moves on to the mode that looks at the marker when Nav2 does not advance near the goal.

### Arrival Error

- Left: with the goal in the center, we plotted where the robot really stood. At each station it is always off to the same side. In front of the drink station it is off by 12 ~ 20 cm.
- Right: the heading error. At each station it is always turned 5 ~ 9° to the same side.

### Why It Exceeds 8 cm

- Nav2 judges arrival by the position it estimates. If the estimate differs from the ground truth, the robot is off by that much more. The estimate error in the table above is 1 ~ 12 cm.
- One reason the estimate is wrong: the map has the tabletops as occupied, but the lidar sees only the legs below them. The human figures are not on the map either.
- For the heading, it stops as soon as it is inside the 8.6° tolerance. So 5 ~ 8° always remains to one side. When the estimate was off by 0.8°, it became 8.7°.

### How Far Did the Odometry Drift?

- After driving 26 m over three laps, the difference between the odometry and the ground truth was 23 cm, 5°. That is about 1 % of the distance driven.
- In the short test of section 4 it agreed within 1 mm · 0.2°. The small differences added up while it kept turning and stopping. In this run the robot turned more than 3000° in total.
- AMCL corrects the gradual drift of the odometry with the lidar and the map (map → odom in `/tf`).

## 7. Is This Enough to Pick Up a Cup?

### Accuracy Needed for Picking

| | Value |
|---|---|
| Gripper opening width | 8.8 cm (4.4 cm per finger) |
| Cup diameter | 5 cm |
| Allowed sideways error | ±1.9 cm |
| Nav2 arrival error | 9.5 cm on average · 19.7 cm at most, heading 8.7° at most |

- If the fingertips are off the cup sideways by more than 1.9 cm, a finger pushes the cup away.
- The Nav2 arrival error is 5 ~ 10 times that. If the heading is off by 7°, the fingertips 0.5 m ahead go 6 cm to the side.
- So Nav2 only takes the robot to 1 m in front of the table, and the last leg is done another way. That is the docking of the next lesson.

## 8. Things to Try

### Change It Yourself

- Give a position on the map directly, as in `go_to.py 6.0 -3.0 90`.
- Start with `--true-odom` to publish `/odom` as the ground truth, and see whether the arrival error changes.
- Start with `--full-lidar` and see in RViz what happens to the costmap behind the robot.
- Reduce `yaw_goal_tolerance` in `nav2_params.yaml` to 0.05 and measure the heading error again.

## 9. Summary

### Things to Remember

- We went to the front of the stations in the booth with Nav2. We used the original's map and drew the border of the booth, which the lidar cannot see, on the map.
- We used only the front 260° of the lidar so that it does not see its own torso.
- We changed `/odom` to be computed from the wheels. It drifted 23 cm · 5° over 26 m of driving, and AMCL corrects that.
- The Nav2 arrival error was 9.5 cm on average, with a heading error of 5 ~ 9°. It is the tolerance (8 cm · 8.6°) and the estimate error combined. That is not enough to pick up a cup.

### Limits

- These are results from driving inside a flat booth, between human figures that do not move. There were no moving people.
- Nav2 stopped a little past the goal and then circled in place on 6 of 30 legs, and 2 of those did not finish within 180 s. We did not try to fix it by changing the settings.
- We used the map the original made as is. We did not try making one with SLAM in this scene.
- We drew the border of the booth on the map as walls. Nav2 also has a way to give no-go areas separately (keepout), but we did not try it.
- These are results checked on one lesson PC (Isaac Sim 5.1, ROS 2 Jazzy).
