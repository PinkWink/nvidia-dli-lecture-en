# 45. Docking with ArUco Markers: Switching Between Nav2 Mode and Docking Mode — Command Sheet

- The terminal commands typed in the video and their expected output, in order. This follows [44. Moving Around the Booth with Nav2](../44_pl2m_nav/README.md).

| File |
|---|
| [aruco_node.py](aruco_node.py) |
| [dock.launch.py](dock.launch.py) |
| [dock.py](dock.py) |
| [markers.py](markers.py) |
| [pl2m_dock.py](pl2m_dock.py) |

## 1. The Last 1 m

### Result of This Lesson

- The robot goes to the front of the drink station with Nav2, and from there it watches the markers on the table and stops at a fixed position. When the work is done it backs away and moves around with Nav2 again.
- The text at the top of the screen is the current mode. This lesson covers when the mode changes and what is checked before it changes.

### The Problem Left from Lesson 44

| | On arrival with Nav2 | To pick up a cup |
|---|---|---|
| Position | off by 10.6 cm on average · 19.0 cm at most | within ±1.9 cm sideways |
| Heading | off by 6 ~ 10° | within 2.2° (1.9 cm at 0.5 m ahead) |

- Nav2 estimates the position from the map and the lidar. That is enough to move around the room but not enough to pick up a cup.
- In front of a table, the robot can look at the table itself instead of the map. Markers are attached to the table and seen with a camera.

### Modes

| Mode | What it does | What it moves by | Who publishes `/cmd_vel` |
|---|---|---|---|
| NAV2 | To 1 m in front of the station | Map + lidar | Nav2 |
| SETTLE | Checks that Nav2 has finished and the robot has stopped | Goal status of Nav2, odometry speed | This program (0 only) |
| SEARCH | Finds the two markers | Camera | This program |
| ALIGN | Sideways move if far off to the side | Odometry | This program |
| SERVO | Approaches by the markers | Camera | This program |
| BLIND | Straight after the markers leave the image | Odometry | This program |
| DOCKED | Standing (the arm's turn to work) | | Nobody |
| UNDOCK | Backs away | Odometry | This program |

- Only one mode is on at a time. Each mode measures the position by a different reference.
- Broadly there are two. NAV2 mode, where Nav2 drives the robot, and docking mode (SETTLE ~ UNDOCK), where the program of this lesson drives it.

### Conditions for Changing the Mode

- The text on each arrow is the condition for moving to the next mode. If the condition is not met, the mode does not change.
- The procedure and values follow the docking code of the original. Here it is written out one mode at a time.

### What We Make

| File | Where it runs | What it does |
|---|---|---|
| `markers.py` | Both | Where the markers are attached, the docking values |
| `pl2m_dock.py` | Isaac Sim | Scene of Lesson 44 + 6 markers + front camera |
| `aruco_node.py` | ROS 2 | Finds the markers in the image and publishes their positions in the robot frame |
| `dock.launch.py` | ROS 2 | Starts the node above |
| `dock.py` | ROS 2 | Docks while switching modes |

- Four terminals are used. Isaac Sim, Nav2, the marker-finding node, and one for typing commands.

## 2. Markers and the Camera

### Terminal 1: Isaac Sim

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 45_pl2m_dock/pl2m_dock.py
```

```text
Ready: start position home (5.300, -3.200, 0.0°), 6 markers, camera 640 × 480. Press Ctrl+C to quit
```

- This is the scene of Lesson 44 with 6 markers and a front camera added. Add `--gui` to see it in a window.

### Terminal 2: Nav2

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
ros2 launch 44_pl2m_nav/nav2.launch.py
```

- Same as Lesson 44. Wait until `Managed nodes are active` appears.

### Terminal 3: The Marker-Finding Node

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
ros2 launch 45_pl2m_dock/dock.launch.py rsp:=false
```

- This node uses a message type of the original. So it sources the install folder of the original built in Lesson 42.
- `rsp:=false` is because the Nav2 side has already started `robot_state_publisher`.

### Code: Where the Markers Are Attached

```python
MARKERS = {
    0: ("drinks",    (7.82, -1.805),  -math.pi / 2, -0.17),
    1: ("drinks",    (7.48, -1.805),  -math.pi / 2, +0.17),
    2: ("consult_1", (5.985, -2.05),  math.pi,      -0.15),
    3: ("consult_1", (5.985, -1.75),  math.pi,      +0.15),
    4: ("consult_2", (6.085, -4.58),  math.pi,      -0.15),
    5: ("consult_2", (6.085, -4.28),  math.pi,      +0.15),
}
```

- Each station has two. They are on the front face of the table, 0.3 m above the floor, spread to the left and right. One side of the black square is 15 cm.
- The fourth value is the distance off to the side from the station axis. Left is + as seen by the docked robot.

### Code: The Marker Plates and the Camera

```python
png = os.path.join(folder, f"aruco_{marker}.png")
cv2.imwrite(png, marker_image(marker))
material = make_booth.make_material(stage, f"aruco_{marker}", texture=png, roughness=0.9)
plate = make_booth.add_quad(stage, f"/World/Markers/aruco_{marker}", PLATE_SIZE / 2, PLATE_SIZE / 2)
make_booth.place(plate, (x, y, MARKER_HEIGHT), make_booth.rotation_from_axes([-math.sin(facing), math.cos(facing), 0.0, 0.0, 0.0, 1.0]))
UsdShade.MaterialBindingAPI.Apply(plate).Bind(material)
```

- The marker picture is made with OpenCV and saved as a PNG, and a square plate with that picture is stood up. This is the same method used to put pictures on the walls in Lesson 38.
- The plates have no collider. The lidar does not see them; only the camera does.
- The camera is mounted at `base_camera_link` of the URDF. 640 × 480, vertical field of view 65°, 10 images per second.

### The Markers Seen by the Camera

- This is what the front camera sees when standing in front of the drink station. Outlines and numbers are drawn on the found markers. The left one is number 1 and the right one is number 0.
- `aruco_node.py --save markers.png` saves one image like this.

### Terminal: Print the Found Markers

```bash
python3 45_pl2m_dock/aruco_node.py --print
```

```text
[     6.5s] 10 images, delay 17 ms, markers:  0 at forward 1.023 · left -0.171 · height 0.283 m, normal -180.0°,  1 at forward 1.022 · left +0.173 · height 0.283 m, normal +178.4°
```

- This is the output while standing in front of the drink station. It says the two markers are 1.02 m ahead of the robot and ±0.17 m to the left and right.
- It takes 17 ms from capturing an image until the result comes out.

### Code: Four Corners in the Image → Position in the Robot Frame

```python
half = MARKER_SIZE / 2.0
square = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], np.float32)   # clockwise from the top left
ok, rotation, position = cv2.solvePnP(square, corners, matrix, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
```

- Since one side of the marker is known to be 15 cm, where the four corners land in the image gives the position and orientation seen from the camera.
- The values in the camera frame are converted to the robot frame (`base_footprint`) with `/tf`. Where the camera is mounted on the robot is in the URDF.
- It uses only the image, the lens values, and where the camera is mounted. It does not use the simulator's ground truth, so the same code runs on a real robot.

## 3. Three Values Measured with Two Markers

### The Picture

- Docking needs three things. The distance to the marker face, the distance off to the side from the station axis, and the angle off the axis.
- The axis is the line through the middle of the two markers, perpendicular to the table. The position where the robot should stand is on this axis, 0.43 m from the face.

### The Formula

- The key is to get the direction from the line joining the two markers. It is not taken from the tilt of a single marker.

### Code

```python
a, b = seen[0], seen[-1]
ux, uy = fixes[b][0] - fixes[a][0], fixes[b][1] - fixes[a][1]              # right marker → left marker
length = math.hypot(ux, uy)
ux, uy = ux / length, uy / length
scale = length / (offsets[b] - offsets[a])                                 # measured spacing ÷ real spacing (should be close to 1)
ox, oy = fixes[a][0] - ux * offsets[a] * scale, fixes[a][1] - uy * offsets[a] * scale   # the point where the axis meets the marker face
nx, ny = -uy, ux                                                               # normal of the marker face (pointing toward the robot)
return -(ox * nx + oy * ny), ox * ux + oy * uy, -math.atan2(ny, -nx)
```

- This is the formula written as code. The returned values are along · side · turn.

### Why Two Markers Are Used

```bash
python3 45_pl2m_dock/dock.py drinks --measure 100
```

```text
Over 100 images (standing still).   to face [mm]         axis [mm]         angle [°]
  ground truth                            1015.0               0.0               0.0
  two-marker: mean ± spread       1021.6 ± 1.0        -9.6 ± 5.9         0.6 ± 0.3  
  one-marker: mean ± spread       1023.7 ± 1.8         1.5 ± 9.0        -0.1 ± 0.5  
```

- This is 100 images measured while standing 1 m in front of the drink station. With only one marker, the side distance spreads by ±9 mm and the angle by ±0.5°. With two it is ±6 mm and ±0.3°.
- The tilt of a single marker comes from tiny differences between its four corners. The marker is about 80 pixels in the image, so one or two pixels shake it a lot.
- The distance comes out 7 ~ 9 mm too far in both cases. The side distance measured with two markers is also biased by 10 mm on average. The cause was not identified. This bias is included in the results of Section 6.

## 4. The Modes One by One

### Terminal 4: Go, Dock, and Back Away

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
cd ~/nvidia-dli-lecture
python3 45_pl2m_dock/dock.py drinks --nav --undock
```

```text
[    10.7s] IDLE   → NAV2   (Nav2 driving)  drink station front (7.65, -2.82, 90°) is the goal
            Nav2: arrived (11.8 s). Arrival error 11.2 cm · -8.2° (scored with ground truth)
[    22.7s] NAV2   → SETTLE (stop check)  Check that Nav2 has finished and the base has stopped
            Stopped: took 0.5 s
[    23.8s] SETTLE → SEARCH (marker search)  Markers [0, 1]: searching
            Markers [0, 1]: face at 1.064 m, axis to the left by -0.102 m, angle to turn +8.1°
[    23.8s] SEARCH → ALIGN  (sideways move)  Off the axis by 10.2 cm (limit 5 cm): sideways move
[    40.4s] ALIGN  → SEARCH (marker search)  Measure again after the sideways move
            Markers [0, 1]: face at 1.063 m, axis to the left by -0.013 m, angle to turn +0.1°
[    40.6s] SEARCH → SERVO  (approach by markers)  By the markers until the face is at 0.80 m
[    43.5s] SERVO  → BLIND  (straight by odometry)  Face at 0.794 m. Last measured: face 0.794 m · axis -0.002 m · angle +0.1°. Since then 1.3 cm already driven, so 35.1 cm goes by odometry
[    50.8s] BLIND  → DOCKED (docked)  Face taken as 0.43 m away, axis to the left by -0.001 m, angle to be parallel to the axis +0.1°
Score (ground truth - docking position): front-back +0.3 mm, left-right +3.4 mm, heading -0.38°
     What the robot knows:               left-right +0.8 mm, heading -0.14°   (difference from ground truth -2.6 mm, +0.25°)
[    51.0s] DOCKED → UNDOCK (backing away)  Back 0.75 m by odometry
[    61.9s] UNDOCK → IDLE   (waiting)  Backed away. Nav2 can now be given the next destination
```

- One line is printed each time the mode changes. It shows the time, previous mode → new mode, and why it changed. The video at the top was recorded by running the same command (the values differ a little from run to run).
- With Nav2 it arrived 11.2 cm · 8.2° off. The position after docking is 0.3 mm front-back · 3.4 mm left-right · 0.38° in heading.
- The numbers change from run to run. In the run recorded for the video (December 2, 2026): drink station, Nav2 16.3 cm · 9.9° off → docked at +1.2 mm front-back · -2.8 mm left-right · -1.33°; consultation table 1, Nav2 11.5 cm · 7.4° off → +2.0 mm · +2.7 mm · -0.00°. Both made one sideways move.

### NAV2 → SETTLE: Checking That It Has Stopped

```python
start = since = self.now()
while self.now() - start < timeout:
    self.command(0.0, 0.0)
    self.spin(0.05)
    linear, angular = self.speed()
    if abs(linear) > STILL_LINEAR or abs(angular) > STILL_ANGULAR:
        since = self.now()
    elif self.now() - since >= STILL_TIME:
        return self.now() - start
raise DockError("The robot does not stop")
```

- Right after Nav2 says it has arrived, the robot may still be rolling. The position must not be measured from an image captured while moving.
- It does not wait for a fixed time. It checks that the odometry speed stays close to 0 for 0.5 s.

### One More Condition for Ending NAV2

```python
NEAR = (0.25, 5.0)                                             # if Nav2 makes no progress for 5 s within 25 cm of the goal, count it as arrived: the range docking can accept
```

- Nav2 says it has arrived only when it is within 8 cm of the goal. But sometimes it stopped about 10 cm past the goal and stayed there, neither arrived nor advancing. It arrived only after 20 s, through a recovery behavior. A leg that usually takes 11 ~ 19 s became 39 ~ 106 s.
- Docking can start from a wider range than that. There is the sideways move, and it only needs to see the two markers. So if the estimated position stays within 25 cm of the goal without advancing even 2 cm for 5 s, the Nav2 goal is canceled and the next mode begins. If the heading is off by more than 10°, it is turned by odometry.
- The condition for ending a mode is set not by that mode's own standard (8 cm) but by the range the next mode can accept.

### Checking That Condition

```text
[    22.6s] ALIGN  → NAV2   (Nav2 driving)  drink station front (7.65, -2.82, 90°) is the goal
            Nav2 is 6 cm from the goal (estimate) and has not advanced for 5 s: canceling the goal
            Nav2: stopped near (7.4 s). Arrival error 11.9 cm · -2.6° (scored with ground truth)
```

- The same goal was given again to a robot standing 12 cm from the goal. Nav2 did not advance for 5 s, and the goal was canceled by this condition. It was also checked that Nav2 had no unfinished goal after the cancel.
- In the six drives made after adding this condition (Section 6), Nav2 arrived in 11.6 ~ 18.1 s every time, so this condition was not used.
- It was seen being used on its own once, while recording the mission of Lesson 46. Nav2 stopped 18 cm (estimate) in front of the consultation table, and after 19.1 s it moved on to docking and finished the mission.

### SETTLE → SEARCH: Only Images Captured After Stopping Are Used

```python
stamp, found, _ = self.markers
if self.now() - stamp > max_age or (since is not None and stamp < since):
    return {}
```

- The marker message contains the time the image was captured. Images captured before the stop (`since`) and images older than 0.8 s are dropped.
- If the markers are not visible, it turns in place 36° to the left and 72° to the right to find them. If they are still not there, it fails.

### SEARCH → ALIGN: Sideways Move If Far Off to the Side

```python
def sidestep(self, lateral):
    """Moves sideways by lateral [m] (+ left): turns 90°, drives straight, and turns back 90°."""
    sign = 1.0 if lateral >= 0 else -1.0
    self.turn(sign * math.pi / 2)
    self.drive(abs(lateral))
    self.turn(-sign * math.pi / 2)
```

- If it is more than 5 cm off the axis, it first moves sideways. A two-wheeled robot cannot go sideways, so it turns · drives · turns back.
- During this it does not look at the markers and moves by odometry. When done, it returns to SEARCH and measures again.
- Only 1 m is left, so the amount it can shift sideways while approaching is small. That is why it aligns first.

### Standing Aside from the Axis

```bash
python3 45_pl2m_dock/dock.py drinks --aim -0.12
```

| Start (left-right · heading) | Left-right after docking (target +120 mm) | What the robot knows | Heading |
|---|---|---|---|
| 0 cm · 0° | +118.6 mm | +115.2 mm | -1.64° |
| +5 cm · +4° | +119.3 mm | +120.2 mm | +0.84° |
| -6 cm · -5° | +120.0 mm | +119.8 mm | -1.04° |

- `--aim` moves the standing position sideways from the axis. -0.12 is the position where the axis is 12 cm to the robot's right, that is, the robot stands 12 cm to the left of the axis.
- In this case the limit of the side error is reduced to 2 cm. All three runs made a sideways move (one of them made two) and stopped within 1.4 mm of the target.
- It is used when an object is outside the arm's reach. In Lesson 46 the robot stands like this to pick up the cup in the middle of the drink station.

### SERVO: Approaching by the Markers

- The two above are the speed commands during the approach. It moves forward in proportion to the remaining distance, and turns so that it steers toward the axis and becomes parallel to it.
- The third line is the distance to go by odometry in BLIND mode.

### SERVO: Code

```python
linear = min(DOCK["max_speed"], max(0.03, DOCK["gain"] * (along - DOCK["target_dx"])))
angular = DOCK["lateral_gain"] * side / max(along, 0.3) + DOCK["heading_gain"] * turn
angular = max(-0.3, min(0.3, angular))
self.command(linear, angular)
```

- Each time an image arrives, the three values are measured again and the speed is set. That is 10 times per second.
- If an image arrives in which the two markers are not both visible, it stands and waits for the next image. If they are still not visible after waiting 5 s, it ends in failure.

### SERVO → BLIND: Closing Its Eyes at 0.80 m

```bash
python3 45_pl2m_dock/dock.py drinks --visual-end 0.45
```

```text
[     7.4s] SEARCH → SERVO  (approach by markers)  By the markers until the face is at 0.45 m
            Markers no longer all visible: last measured distance to the face 0.628 m
[    16.8s] SERVO  → FAILED (failed)  Markers not all visible for 5 s (last measured distance to the face 0.628 m)
```

- It was told to go to 0.45 m by the markers. At 0.63 m the two markers were no longer both visible, and the robot stood, waited 5 s, and gave up.
- When it gets close, the markers spread to the left and right go out of the image. The 0.80 m of the original leaves a margin over that.

### BLIND: The Remaining Distance by Odometry

```python
travelled = math.hypot(x - last_pose[1], y - last_pose[2]) if last_pose else 0.0     # distance already driven since that image was captured
remaining = along - travelled - DOCK["target_dx"]
if abs(turn) > 0.02:                                   # if off by more than 1.1°, turn in place to stand parallel to the axis
    self.turn(turn)
self.drive(remaining, DOCK["blind_speed"])
self.wait_still()
```

- It starts from the values of the last image in which the markers were seen. The distance already driven since that image was captured has to be subtracted. That is why the odometry at the moment of capture was looked up.
- If it is off by more than 1.1°, it first turns in place, then drives the remaining distance straight.

### BLIND: Accounting for the Movement While Its Eyes Were Closed

```python
dx, dy = x - last_pose[1], y - last_pose[2]
ahead = dx * math.cos(last_pose[3]) + dy * math.sin(last_pose[3])        # distance moved forward · left in the robot frame at capture time
left = -dx * math.sin(last_pose[3]) + dy * math.cos(last_pose[3])
side = side - (-ahead * math.sin(turn) + left * math.cos(turn))        # driving while skewed from the axis (-turn) shifted it sideways by this much
turn = turn - angle_difference(yaw, last_pose[3])                         # subtract what it turned meanwhile
```

- The side · turn measured from the last image are the values at the moment that image was captured. After that the robot turned and drove 0.36 m more.
- The odometry knows how much it moved meanwhile. The odometry at the moment of capture is compared with the odometry now, and the values are corrected by the amount shifted sideways and the amount turned.
- Driving straight while slightly skewed also shifts it sideways. Driving 0.36 m while 1° off gives 6 mm. A slight change of heading while driving straight is also caught here.

### DOCKED: Values Handed to the Next Mode

| Value | Meaning | In the run above |
|---|---|---|
| 0.43 m | Distance to the marker face | Ground truth 0.430 m |
| side | Distance the axis is off to the robot's left | What the robot knows -0.8 mm, ground truth -3.4 mm |
| turn | Angle to turn to be parallel to the axis | What the robot knows +0.1°, ground truth +0.38° |

- Docking does not remove all of the sideways offset. Instead it knows how far off it is standing.
- These three values are what docking mode hands to the arm. The arm uses them to work out the position of the cup (Lesson 46).

### Record of One Run

- This is a docking that started 12 cm to the right of the axis and turned 7° to the left. The colored bands are the modes, the black line is the ground truth, and the orange dots are the values the robot measured with the markers.
- In ALIGN it turns 90°, reduces the side distance from 12.8 cm to 0.4 cm, and turns back. The distance to the face becomes 0.80 m in SERVO and 0.43 m in BLIND.
- The orange dots are only in SEARCH and SERVO. In the other modes the robot does not look at the markers.

## 5. Only One Side Publishes `/cmd_vel` at a Time

### Code: Not Published in Nav2 Mode

```python
def command(self, linear, angular):
    """This program publishes /cmd_vel. Not called in Nav2 mode."""
    if self.mode == "NAV2":
        raise DockError("This program does not publish /cmd_vel in Nav2 mode")
    self.publish(linear, angular)
    if (float(linear), float(angular)) != (0.0, 0.0):
        self.pending.append((float(linear), float(angular)))
```

- Nav2 and this program drive the robot through the same topic, `/cmd_vel`. If both publish together, the robot receives the two commands alternately.
- So they are separated by mode. In NAV2 mode this program does not publish, and in docking mode Nav2 is not given a destination.

### Code: Noticing Commands Published by Others

```python
value = (msg.linear.x, msg.angular.z)
if value == (0.0, 0.0):
    return
if value in self.pending:
    self.pending.remove(value)
else:
    self.foreign += 1
```

- This program also listens to `/cmd_vel`. A non-zero command that it did not publish itself means another node is moving the robot.
- When docking starts, it only listens for 0.5 s. If such a command is heard, it publishes nothing and gives up. It also gives up if one is heard during docking.

### Code: Asking Whether Nav2 Has Finished

```python
def nav_busy(self, wait=2.0):
    """Does Nav2 still have an unfinished goal? The status of a goal that just finished may come late, so wait up to wait seconds."""
    busy = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
    end = time.monotonic() + wait
    while True:
        self.spin(0.05)
        if not any(status in busy for status in self.nav_goals):
            return False
        if time.monotonic() > end:
            return True
```

- The action server of Nav2 reports the status of the goals it received on `/navigate_to_pose/_action/status`. If there is an unfinished goal, docking does not start.
- Listening to `/cmd_vel` alone was not enough. That is because it is quiet when Nav2 has received a goal but has not started moving yet.

### Try It: Starting Docking While Nav2 Is Moving

```text
[    12.6s] IDLE   → SETTLE (stop check)  Check that Nav2 has finished and the base has stopped
[    14.2s] SETTLE → FAILED (failed)  Nav2 has an unfinished goal: dock after Nav2 has finished
```

- `dock.py drinks` was run right after giving `go_to.py home` in another terminal. The docking program published no command and gave up after 1.6 s. Nav2 arrived at the start position in 17.0 s.
- On another try it sometimes ended with `Another node is publishing /cmd_vel (11 in 0.5 s)`. Which of the two checks catches it first differs from run to run.
- It was different before this check was added. The docking program published 0 to stop and Nav2 published commands to go, and after 10 s it ended with `The robot does not stop`.
- At that time the robot was at a position 1.0 ~ 1.2 m along the 2.4 m (tried twice). When two programs publish to one topic together, neither gets what it wants.

## 6. How Accurate Is It?

### Changing the Start Position

| Test | Start (left-right · heading) | Sideways move | Front-back after docking | Left-right | Heading | What the robot knows - ground truth |
|---|---|---|---|---|---|---|
| 1 | 0 cm · 0° | No | +2.8 mm | +1.0 mm | +0.13° | -2.0 mm · +0.20° |
| 2 | +3 cm · +4° | No | +2.2 mm | +33.7 mm | +0.39° | +0.8 mm · -0.18° |
| 3 | -4 cm · -6° | No | +1.6 mm | -40.5 mm | +0.44° | +1.5 mm · -0.29° |
| 4 | +8 cm · -8° | Yes | +3.6 mm | +15.2 mm | +0.67° | +2.5 mm · -0.37° |
| 5 | +10 cm · 0° | Yes | +1.7 mm | +0.8 mm | -0.20° | -3.5 mm · +0.35° |
| 6 | -12 cm · +7° | Yes | +2.9 mm | -2.2 mm | -0.81° | -0.2 mm · -0.06° |

- These are the results of docking in front of the drink station with only the start position changed (`pl2m_dock.py --start drinks --offset 0.10 0`). The values are the ground truth minus the docking position.
- Front-back is within 4 mm in all of them, and heading is within 0.9°. Left-right stays as it is if the start is within 5 cm, and beyond that the sideways move brings it within 1.6 cm.
- The rightmost column is how much the values the robot hands over (side · turn) differ from the ground truth. All six are within 3.5 mm · 0.37°.

### As a Picture

- The blue dots are the start and the orange dots are after docking. For tests that started inside the gray band, left-right is almost unchanged.
- With the sideways move turned off (`--no-align`), a run that started 10 cm off ended with 7.5 cm still remaining.

### Nav2 → Docking Six Times

```bash
python3 45_pl2m_dock/dock.py --tour 2
```

```text
  lap 1 drinks     Nav2 arrival error  15.1 cm ·  -9.7°   →   after docking front-back   +2.2 mm · left-right  -17.1 mm (robot knows  -19.6) · heading -0.94° (knows -0.66)
  lap 1 consult_1  Nav2 arrival error   9.0 cm ·  +6.4°   →   after docking front-back   +2.3 mm · left-right   -3.7 mm (robot knows   -2.9) · heading -0.45° (knows -0.56)
  lap 1 consult_2  Nav2 arrival error  11.6 cm ·  -7.0°   →   after docking front-back   +1.7 mm · left-right  +24.5 mm (robot knows  +24.1) · heading +0.72° (knows +0.71)
  lap 2 drinks     Nav2 arrival error  23.4 cm ·  -8.3°   →   after docking front-back   +2.6 mm · left-right   +2.0 mm (robot knows   +3.5) · heading -0.40° (knows -0.60)
  lap 2 consult_1  Nav2 arrival error  12.6 cm ·  +5.1°   →   after docking front-back   +2.2 mm · left-right  -22.6 mm (robot knows  -25.6) · heading -0.61° (knows -0.29)
  lap 2 consult_2  Nav2 arrival error  10.7 cm ·  -6.1°   →   after docking front-back   +3.0 mm · left-right  -17.6 mm (robot knows  -19.1) · heading -0.53° (knows -0.35)
```

- The robot went around the three stations for two laps, repeating Nav2 → docking → backing away. It docked all six times.
- The values in parentheses are what the robot knows (side · turn). They agree with the ground truth within 3.0 mm left-right and 0.32° in heading. The arm uses these values in the next lesson.
- This is similar to the six runs above that started standing (3.5 mm · 0.37°). The values handed over come from the last image, and the side distance measured from that image spreads by ±6 mm (Section 3).

### Errors in the Same Drives

- The squares are on arrival with Nav2 and the circles are after docking. The position error went from 9 ~ 23 cm down to 0.3 ~ 2.5 cm, and the heading from 5 ~ 10° down to within 1.0°.
- What is left after docking is mostly left-right. That is because no sideways move is made within 5 cm. The robot knows that value.

## 7. Back to Nav2

### If Nav2 Is Called Without Backing Away

| | Straight from the docked position (3 times) | After backing away 0.75 m (2 times) |
|---|---|---|
| Time taken to the front of consultation table 1 | 30 s · about 95 s · about 104 s | about 17 s · about 174 s |
| `No valid trajectories` of Nav2 | 57 times · 31 times · 583 times | 0 times · 0 times |

- The docked position is 13 cm from the table. In the costmap of Nav2 it is inside the inflated area around the obstacle, so no drivable trajectory is found. It gets out only after repeating the behaviors for when it is stuck.
- After backing away, that output did not appear even once. The one run that took 174 s was a matter of the arrival, not the departure. It circled past the goal in front of the consultation table (Section 6 of Lesson 44).
- So docking mode ends after backing away by itself. Backing away does not use the map; it is done by odometry.

### If the Markers Are Not Found

```text
[    10.0s] SETTLE → SEARCH (marker search)  Markers [0, 1]: searching
            Markers [0, 1] not visible: turning in place to find them
[    26.4s] SEARCH → FAILED (failed)  Markers [0, 1] not found (try 1/2)
[    31.1s] FAILED → NAV2   (Nav2 driving)  drink station front (7.65, -2.82, 90°) is the goal
            Nav2 is 12 cm from the goal (estimate) and has not advanced for 5 s: canceling the goal
            Nav2: stopped near (7.1 s). Arrival error 19.9 cm · -7.3° (scored with ground truth)
[    39.4s] SETTLE → SEARCH (marker search)  Markers [0, 1]: searching
            Markers [0, 1] not visible: turning in place to find them
[    55.9s] SEARCH → FAILED (failed)  Markers [0, 1] not found (try 2/2)
```

- This was tried without attaching the markers (`pl2m_dock.py --no-markers`). It turns left and right in place to find them and ends in failure.
- On failure it backs away 30 cm, returns to NAV2 mode, stands in front of the station again, and tries once more. If the second try also fails, it gives up.
- Having somewhere to return to on failure is the benefit of separating the modes. Wherever it fails, it backs away and starts again with Nav2.

## 8. The Docking Server of Nav2

### The Same Order

| Mode in this lesson | State of the Nav2 docking server (feedback of the `DockRobot` action) |
|---|---|
| NAV2 | `NAV_TO_STAGING_POSE` |
| SEARCH | `INITIAL_PERCEPTION` |
| SERVO · BLIND | `CONTROLLING` |
| DOCKED | `WAIT_FOR_CHARGE` |
| Again after a failure | `RETRY` |
| UNDOCK | `UndockRobot` action |

- Nav2 in ROS 2 Jazzy includes a docking server (`opennav_docking`). The state names written in the action definition are in the same order as the modes of this lesson.
- The names on the right are copied from the installed file `/opt/ros/jazzy/share/nav2_msgs/action/DockRobot.action`.
- This lesson did not use that server. The procedure of the original was written by hand to look at the conditions for changing the mode one by one. That server was not tried on the PL-2M.

## 9. Things to Try

### Change It Yourself

- Start with `pl2m_dock.py --start drinks --offset 0.04 5` and run only `dock.py drinks`, to add one more row to the table of Section 6.
- Dock using only one marker with `dock.py drinks --single`, and compare the heading error with the two-marker case.
- Dock while watching the camera image in a window with `ros2 launch 45_pl2m_dock/dock.launch.py rsp:=false window:=true`.
- Reduce `max_lateral_error` in `markers.py` to 0.02 and see how often the sideways move happens.
- Stand aside to the other side with `dock.py drinks --aim 0.10`. See how close it gets to the person model standing to the right of the drink station.

## 10. Summary

### Things to Remember

- Nav2 goes to 1 m in front of the station, and the last leg goes by the markers. Each mode measures the position by a different reference: map, camera, odometry.
- Check before changing the mode: has it stopped, was the image captured after stopping, are the two markers visible, is no other node moving the robot.
- The direction comes from the line joining the two markers. The last leg, where the markers leave the image, goes by odometry.
- Docking hands where it stands to the next mode as three values (distance · side · turn). The movement after the last image is worked in from odometry.
- The standing position does not have to be on the axis. The robot can stand aside so that the object comes within the arm's reach (`--aim`).
- When the work is done, it backs away before returning to Nav2. Without backing away, Nav2 could not find a path and wandered.

### Limits

- The wheels in this simulator hardly slipped. The legs driven by odometry (sideways move · last straight · backing away) will be less accurate on a real robot.
- Images were processed in 17 ms. The original checks the capture time to prepare even for images that arrive several seconds late. Such a delay was not created here.
- The markers are in evenly lit places and were not covered. Cases where a person covers them or the lighting smears were not looked at.
- The reason the distance is measured 7 ~ 9 mm too far was not found.
- The values handed over come from a single last image. In the six runs that started standing and the six runs that went with Nav2, they differed from the ground truth by up to 3.5 mm · 0.4°. Collecting several images and averaging them was not done.
- Docking was tried with six start positions, six drives, and three runs of standing aside. How often it fails was not counted.
- These are results checked on one lesson PC (Isaac Sim 5.1, ROS 2 Jazzy).
