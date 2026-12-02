# 42. Planning Arm Paths with MoveIt: Give Only a Goal and It Finds a Collision-Free Path — Command Sheet

- The terminal commands typed in the video and their expected output, in order. This follows [41. Connecting PL-2M to ROS 2](../41_pl2m_ros2/README.md).

| File |
|---|
| [add_obstacle.py](add_obstacle.py) |
| [move_arm.py](move_arm.py) |
| [moveit.launch.py](moveit.launch.py) |
| [obstacle.py](obstacle.py) |
| [pl2m_moveit.py](pl2m_moveit.py) |
| [prepare_moveit.sh](prepare_moveit.sh) |

## 1. What MoveIt Does

### The result of this lesson

- The left arm goes from the lowered pose to the pose raised forward. A post and a cup stand on the path of the fingertip.
- Left: MoveIt does not know about the obstacle. The arm hits the cup and knocks it off.
- Right: MoveIt is told about the obstacle. The goal is the same, but it finds a path around and does not touch the cup.

### How this differs from Lesson 41

- In Lesson 41 we built the trajectory "joints to these angles" by hand and sent it (`send_pose.py`). It only joined the current pose and the goal with a straight line.
- MoveIt takes only a goal. It considers the shape of the robot and its surroundings to find a collision-free path, then adds timing that fits the joint velocity limits to make a trajectory.
- The goal can also be given as a fingertip position. MoveIt finds the joint angles that reach it.

### What goes in and out

- In: the goal, the robot configuration, the obstacles, and the current pose of the robot (`/joint_states`, `/tf`).
- Out: a trajectory. It goes to the trajectory server of Lesson 41, and from there everything is the same as in Lesson 41.
- MoveIt outputs only a position trajectory. Gravity compensation and goal interpolation are still done by the simulator.

### The configuration is used as it is in the original

| File | Contents |
|---|---|
| `mobile_openarm.srdf` | Groups of joints (left_arm, right_arm, both_arms), named poses, and pairs of links that are allowed to touch |
| `kinematics.yaml` | How inverse kinematics is solved (KDL) |
| `joint_limits.yaml` | Joint velocity and acceleration limits used when planning |
| `ompl_planning.yaml` | Settings of the planner that finds the path (OMPL) |
| `moveit_controllers.yaml` | Names of the actions the trajectory is sent to. The trajectory server of Lesson 41 receives under these names |

- They are in the `mobile_openarm_moveit_config` package of the original repository. This lesson builds and uses the configuration without changing it.
- Only the launch file is new. The original launch file also starts a node that adds obstacles from topics published by the MuJoCo simulator.

### Four terminals

| Terminal | What it runs |
|---|---|
| 1 | Isaac Sim (`pl2m_moveit.py`) |
| 2 | Trajectory server (`trajectory_server.py` of Lesson 41) |
| 3 | MoveIt and RViz (`moveit.launch.py`) |
| 4 | Sending goals (`move_arm.py`), reporting the obstacle (`add_obstacle.py`) |

## 2. Preparation

### Terminal: install MoveIt

```bash
sudo apt install -y ros-jazzy-moveit
```

- 42 packages were installed on the lesson PC (MoveIt 2.12.4). If it is already installed, skip this.

### Terminal: build the MoveIt configuration

```bash
cd ~/nvidia-dli-lecture
git pull
bash 42_pl2m_moveit/prepare_moveit.sh
```

- This builds the MoveIt config package in the repository `~/pinklab_robotworld2026` cloned in Lesson 37. You only need to do it once.
- If MoveIt is not installed, the script shows the install command and stops.

### Output

```text
Summary: 6 packages finished [10.1s]
  Read the configuration: planner ompl, 4 controllers (left_joint_trajectory_controller, left_gripper_controller, right_joint_trajectory_controller, right_gripper_controller)

Ready. In each terminal that uses MoveIt, run these first.
  source /opt/ros/jazzy/setup.bash
  source ~/pinklab_robotworld2026/install/setup.bash
```

- 6 packages are built, including the ones the config package depends on. The first build took about 10 seconds; later ones about 2 seconds.
- The names of the 4 controllers are the same as the 4 actions offered by the trajectory server of Lesson 41.

## 3. Starting Everything

### Terminal 1: simulator

```bash
source /opt/ros/jazzy/setup.bash
~/isaacsim/python.sh 42_pl2m_moveit/pl2m_moveit.py
```

- It loads and reuses the ROS 2 graph, interpolator and gravity compensation of Lesson 41 unchanged. The only difference is `--obstacle`, which places an obstacle.
- It is ready when `Ready: gravity compensation = both. Press Ctrl+C to quit` appears.

### Terminal 2: trajectory server

```bash
source /opt/ros/jazzy/setup.bash
python3 41_pl2m_ros2/trajectory_server.py
```

### Terminal 3: MoveIt

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
ros2 launch 42_pl2m_moveit/moveit.launch.py
```

- It is ready when the RViz window opens and `You can start planning now!` appears in the terminal.
- To start without RViz, add `rviz:=false` at the end.

### The launch file

```python
def setup(context):
    params = parameters()                                  # URDF, SRDF, kinematics, joint limits, OMPL, controllers (action names)
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": params["robot_description"], "use_sim_time": True}]),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[params]),
    ]
```

- `parameters()` is a function of the original config package. It reads the configuration files of Section 1 and returns them as one bundle.
- `move_group` is the core of MoveIt. It plans and sends the trajectory through an action.
- `robot_state_publisher` publishes the `/tf` between links from `/joint_states`. RViz uses it to draw the robot.

### How MoveIt knows the current pose of the robot

| What | From where |
|---|---|
| Joint angles | `/joint_states` published by Isaac Sim |
| Base position | odom → base_footprint in `/tf` published by Isaac Sim |
| Link positions | `/tf` published by `robot_state_publisher` |
| Time | `/clock` published by Isaac Sim (`use_sim_time`) |

- All of these are topics we started publishing in Lesson 41. Nothing on the simulator side was changed for MoveIt.
- The SRDF describes the robot as floating in a plane on odom. That is why odom → base_footprint is needed.

## 4. Joint Goal: To a Named Pose

### Terminal 4

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinklab_robotworld2026/install/setup.bash
python3 42_pl2m_moveit/move_arm.py both ready
python3 42_pl2m_moveit/move_arm.py left carry --plan-only
python3 42_pl2m_moveit/move_arm.py both carry
python3 42_pl2m_moveit/move_arm.py both home
```

- The first argument is the arm (left, right, both). The second is the name of a pose written in the SRDF (home, transport, ready, carry, hands_up).
- `--plan-only` only plans and does not move.

### Output

```text
both_arms: ready pose  →  success
  62 trajectory points, trajectory length 6.00 s, velocities at every point
left_arm: carry pose  →  success
  86 trajectory points, trajectory length 8.42 s, velocities at every point, planning time 0.04 s
both_arms: carry pose  →  success
  86 trajectory points, trajectory length 8.40 s, velocities at every point
both_arms: home pose  →  success
  86 trajectory points, trajectory length 8.41 s, velocities at every point
```

- Both arms are planned at once and move together. MoveIt splits the trajectory into two actions, one for the left arm and one for the right.
- MoveIt decides the length of the trajectory. This is the value when moving at 0.3 times the joint velocity and acceleration limits (`--speed`).
- Every point contains velocities. The trajectory server of Lesson 41 joins points that have velocities with cubic (3rd-order) curves.

### Code: building the request

```python
request.group_name = group
request.allowed_planning_time = 8.0
request.num_planning_attempts = 5
request.max_velocity_scaling_factor = speed           # fraction of the joint velocity limits to move at
request.max_acceleration_scaling_factor = speed
request.start_state.is_diff = True                    # start from the current pose
request.goal_constraints = [constraints]
goal.planning_options.plan_only = plan_only
```

- The request is sent to the `/move_action` action (moveit_msgs/action/MoveGroup). It says which group to move, to what goal, and how fast.
- MoveIt plans and then executes in one go. The result contains whether it succeeded and the planned trajectory.

### Code: joint goal

```python
return [JointConstraint(joint_name=j.get("name"), position=float(j.get("value")), tolerance_above=0.01, tolerance_below=0.01, weight=1.0)
        for j in state.findall("joint")]
```

- A goal is written as "constraints". Each joint gets the constraint "within 0.01 rad of this angle".
- The angles are read from `group_state` in the SRDF. They are the same values as the poses of Lesson 39.

## 5. Pose Goal: By Fingertip Position

### Terminal 4

```bash
python3 42_pl2m_moveit/move_arm.py left --xyz 0.50 0.152 0.78
python3 42_pl2m_moveit/move_arm.py left --shift 0.10 0 0.05
```

- `--xyz` sends the fingertip (tcp) to that position relative to the base. x is forward, y is left, z is up, and the unit is m.
- `--shift` moves it by that much from where it is now. In both cases the fingertip keeps its current orientation.
- Try this after raising the arms to the `ready` pose. From the lowered pose many positions are out of reach.

### Code: pose goal

```python
where = PositionConstraint(link_name=tip(side), weight=1.0)
where.header.frame_id = BASE
where.constraint_region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])], primitive_poses=[center])
facing = OrientationConstraint(link_name=tip(side), orientation=orientation, weight=1.0,
                               absolute_x_axis_tolerance=0.02, absolute_y_axis_tolerance=0.02, absolute_z_axis_tolerance=0.02)
```

- Position constraint: the fingertip link must be inside a sphere of radius 1 mm centered on the goal.
- Orientation constraint: the orientation of the fingertip must be within 0.02 rad of the given orientation.
- MoveIt finds joint angles that satisfy these constraints by inverse kinematics (KDL). The arm has 7 joints, so there can be several answers.

### Gravity compensation on one arm only, same position for both

```bash
~/isaacsim/python.sh 42_pl2m_moveit/pl2m_moveit.py --compensate left
```

```bash
python3 42_pl2m_moveit/move_arm.py both ready
python3 42_pl2m_moveit/move_arm.py left --xyz 0.50 0.152 0.78
python3 42_pl2m_moveit/move_arm.py right --xyz 0.50 -0.152 0.78
```

- Restart Terminal 1 so that only the left arm is compensated, and send the two fingertips to mirrored positions on the left and right.

### Output

```text
left_arm: fingertip to (0.500, 0.152, 0.780)  →  success
  23 trajectory points, trajectory length 2.13 s, velocities at every point
  fingertip reached (0.499, 0.153, 0.779),  difference from goal x -1.1 · y +0.7 · z -0.9 mm  (distance 1.6 mm)
right_arm: fingertip to (0.500, -0.152, 0.780)  →  success
  24 trajectory points, trajectory length 2.22 s, velocities at every point
  fingertip reached (0.497, -0.151, 0.768),  difference from goal x -3.4 · y +0.6 · z -12.4 mm  (distance 12.9 mm)
```

- The compensated left arm stops 1.6 mm from the goal, and the uncompensated right arm stops 12.9 mm away. The right hand is 12.4 mm low.
- MoveIt says "success" for both. The joint errors are within the range the trajectory server accepts as arrived.
- "fingertip reached" is a value read from `/tf`. It is the fingertip position computed from the measured joint angles.

### Reading the result

- MoveIt considers only geometry. It does not know the weight of the arm. Whether the arm is actually at the planned joint angles depends on the robot side.
- To pick up a cup the fingertip must get within a few mm. This is where the gravity compensation of Lesson 40 becomes necessary.

## 6. Moving with the Marker in RViz

### The screen

- With the MotionPlanning panel of the RViz started in Terminal 3, you move the arm without typing commands.
- The panel is on the left, the 3D view of RViz in the middle, and Isaac Sim on the right.

### Steps

| Step | What you do | What happens on screen |
|---|---|---|
| 1 | Set Planning Group to `left_arm` in the Planning tab | A marker with arrows and rings appears at the tip of the left hand |
| 2 | Drag an arrow | The fingertip moves in that direction. The blue arm is the goal pose |
| 3 | Drag a ring (wheel) | The fingertip orientation turns about that axis |
| 4 | Click Plan & Execute | A path from the current pose to the goal is planned |
| 5 | Wait | The arms in RViz and Isaac Sim move along the planned trajectory |

- While you drag the marker, inverse kinematics is solved continuously, and the arm shape that matches that fingertip pose is shown as the blue arm.
- This is the same as giving the pose goal of Section 5 with the mouse. Arrows change the position, rings change the orientation.

### Good to know

- If the blue arm is somewhere other than the real arm, select `<current>` for Goal State again. The goal returns to the current pose.
- Dragging an empty area of the 3D view rotates the viewpoint. Turn it so the marker is easy to see before you start.
- Velocity Scaling in the panel is 0.10. The arm moves slower than the 0.3 of `move_arm.py`.

## 7. Obstacle

### Terminal 1: start with the post and the cup

```bash
~/isaacsim/python.sh 42_pl2m_moveit/pl2m_moveit.py --obstacle
```

- A post 0.47 m tall stands in front of the left arm with a cup (0.2 kg) on top of it. This is where the fingertip passes when the left arm goes from `home` to `ready`.
- `Ready: gravity compensation = both, obstacle present. Press Ctrl+C to quit` appears. Restart Terminals 2 and 3 as well.

### When MoveIt does not know about the obstacle

```bash
python3 42_pl2m_moveit/move_arm.py left ready
```

```text
left_arm: ready pose  →  success
  61 trajectory points, trajectory length 5.99 s, velocities at every point
Cup moved: 2.8 cm
Cup moved: 6.0 cm
Cup moved: 13.1 cm
Cup moved: 27.1 cm
Cup moved: 54.3 cm
Cup moved: 108.6 cm
Distance the cup moved from its starting position: 1486.7 mm
```

- The first two lines appear in Terminal 4, and "Cup moved" in Terminal 1. The last line appears when you end Terminal 1 with Ctrl+C.
- MoveIt says "success", because the arm reached the goal. It did not know the cup was there.
- This is the run recorded for the video (December 2, 2026): the cup fell off the post and rolled 1.49 m before the simulator was stopped. In an earlier run it was 487.0 mm. How far it rolls depends on how it is hit and on when you stop.

### Terminal 4: reporting the obstacle

```bash
python3 42_pl2m_moveit/add_obstacle.py
python3 42_pl2m_moveit/move_arm.py left ready
```

```text
Obstacle post_and_cup added: center (0.38, 0.15, 0.29), size (0.08, 0.08, 0.58)
left_arm: attempt 1 failed (INVALID_MOTION_PLAN), planning again
left_arm: ready pose  →  success
  65 trajectory points, trajectory length 6.32 s, velocities at every point
Distance the cup moved from its starting position: 0.0 mm
```

- Restart Terminal 1 to put the cup back in place. This time report the obstacle first and then send the same goal.
- In the recorded run the first plan failed and the script planned again (Section 8). The trajectory is longer than without the obstacle (5.99 s → 6.32 s; in an earlier run 6.02 s → 8.44 s). OMPL finds a different path around every time. The cup moved 0.0 mm.

### The path of the fingertip

- Orange: without knowing about the obstacle. It goes straight through where the cup is.
- Blue: after being told. Seen from above, it moves about 8 cm to the left and goes around the box.
- From the side the two paths look similar, because the direction it moved aside is into the screen.

### Code: reporting the obstacle

```python
box = CollisionObject(id="post_and_cup")
box.header.frame_id = "odom"                             # relative to where the robot started
box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(BOX_SIZE))]
box.primitive_poses = [pose]
box.operation = CollisionObject.ADD
scene = PlanningScene(is_diff=True)
scene.world.collision_objects = [box]
done = client.call_async(ApplyPlanningScene.Request(scene=scene))
```

- One box that encloses the post and the cup together is added to MoveIt's planning scene. It is 1 cm wider than the cup on each side and 2 cm taller.
- The position and size are written in `obstacle.py`, and both the simulator and this script read them.
- Add `--remove` to take it out.

### The planning scene shown in RViz

- The green box is the obstacle MoveIt knows about. This is all of the world that MoveIt sees.
- MoveIt cannot see inside the simulator. Someone has to tell it what is where. In a later lesson the table and the drink stand of the booth are added this way.

## 8. When Planning Fails

### It failed once

- With the obstacle added, planning sometimes fails with `INVALID_MOTION_PLAN`. It happened in the run recorded for the video, and once before that. Sending the same request again succeeded.
- OMPL searches for a path randomly. The same request gives a different trajectory every time (72, 71, 77, 80, 86 points), and sometimes it fails.
- So `move_arm.py` plans again when it fails. The default is up to three times (`--tries`).

### Code

```python
for attempt in range(1, args.tries + 1):
    result = arm.move(group, constraints, args.plan_only, args.speed)
    code = result.error_code.val
    if code == MoveItErrorCodes.SUCCESS:
        break
    print(f"{group}: attempt {attempt} failed ({ERRORS.get(code, str(code))})" + (", planning again" if attempt < args.tries else ""))
```

- The reason for a failure comes as an error code. If you give a position that cannot be reached, it fails again on retry.

## 9. Things to Try

### Change it yourself

- Run `move_arm.py left ready --speed 0.6` and see how the trajectory length changes.
- From the `ready` pose, give a position that cannot be reached, such as `move_arm.py left --shift 0.5 0 0`, and see which error code comes out.
- In `BOX_SIZE` of `obstacle.py`, increase the side margin to make the box 0.20 m wide, and watch in RViz how the path of the fingertip changes.
- In RViz, change Planning Group to `right_arm` and move the right arm with the marker.

## 10. Summary

### What to remember

- You give MoveIt only a goal. There are two kinds: a joint goal (angles) and a pose goal (fingertip position and orientation).
- MoveIt finds a collision-free path, adds timing to make a trajectory, and sends it to the trajectory server of Lesson 41.
- MoveIt avoids only what it has been told about. It hit the cup it did not know (it rolled 1.49 m), and went around once it was told (0.0 mm).
- MoveIt does not know the weight of the arm. Sent to the same position, the compensated arm was off by 1.6 mm and the uncompensated arm by 12.9 mm.
- Planning sometimes fails. The script is set to plan again.

### Limits

- The obstacle is a single box written in by hand. Detecting obstacles with a camera or lidar was not done.
- This was not tried inside the booth. Adding the table and the drink stand to the planning scene is done in a later lesson.
- A failure was seen twice. How often it fails was not counted.
- The fingertip error is a value computed from `/tf`. The hand position inside the simulator was not measured directly.
- Moving the gripper with MoveIt and picking up an object are not done yet.
- These results were checked on one lesson PC (Isaac Sim 5.1, ROS 2 Jazzy, MoveIt 2).
