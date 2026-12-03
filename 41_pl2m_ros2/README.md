# 41. Connecting PL-2M to ROS 2: Trajectories from ROS 2, Gravity Compensation Inside the Robot — Command Sheet

- The terminal commands typed in the video and their expected output, in order. This follows [40. Gravity on the PL-2M Arms](../40_pl2m_gravity/README.md).

| File |
|---|
| [check_ripple.py](check_ripple.py) |
| [pl2m_ros2.py](pl2m_ros2.py) |
| [send_pose.py](send_pose.py) |
| [trajectory_server.py](trajectory_server.py) |

## 1. Where Does Gravity Compensation Go

### Result of this lesson

- When another terminal sends trajectories over ROS 2, PL-2M in the booth moves both arms and the grippers.
- ROS 2 sends only the joint target positions. The torque that holds the weight of the arms is added inside the simulator.

### The question

- MoveIt, used in the next lesson, sends only trajectories that say "which joint, when, to where". It sends no torque.
- So who does the gravity compensation of Lesson 40? The ROS 2 side, or the simulator side?

### Three options

| Method | What it needs | Decision in this lesson |
|---|---|---|
| Compensate inside the simulator | `GravityCompensation` from Lesson 40 as is | This one is used |
| Compute the torque on the ROS 2 side and send it | A ROS 2 node that computes g(q) of the robot, a graph that receives torque commands | Not built |
| Turn off gravity on the arm links | Nothing | As seen in Lesson 40, the arms lose their weight |

- The original MuJoCo simulator uses the first method. The simulator node receives the trajectory and compensates inside.
- It is also the same structure as the commercial robot arms seen in the background of Lesson 40. The user sends positions, and the robot's controller handles gravity.

### Division of roles

- The ROS 2 side decides where to go. It turns the trajectory into target positions and sends them to `/joint_command` at an interval it chooses itself (50 Hz).
- The Isaac Sim side plays the role of the robot's controller. It connects the received targets at its own rate (the interpolator), the position drive follows, and `GravityCompensation` adds the torque for the weight.

### What this lesson builds

| File | Where it runs | What it does |
|---|---|---|
| `pl2m_ros2.py` | Isaac Sim | Three ROS 2 graphs + interpolator + gravity compensation |
| `trajectory_server.py` | ROS 2 | Receives trajectory actions and publishes `/joint_command` |
| `send_pose.py` | ROS 2 | Sends trajectories to preset poses (doing MoveIt's job by hand) |
| `check_ripple.py` | Terminal | Reads from a log whether the target and torque changed evenly |

- The action names are the same as in the original. This is so the next lesson can use the original MoveIt configuration unchanged.

## 2. The Isaac Sim Side

### Terminal 1: simulator

```bash
cd ~/nvidia-dli-lecture
git pull
source /opt/ros/jazzy/setup.bash
~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py
```

- Run `source` before Isaac Sim. This is the same as in Lesson 14.
- It is ready when `Ready: gravity compensation = both, targets = interpolated. Press Ctrl+C to quit` appears. Add `--gui` to see it in a window, and `--booth` to run inside the booth.

### Topics in and out

| Direction | Topic | Content |
|---|---|---|
| In | `/joint_command` | Joint target positions (sensor_msgs/JointState) |
| In | `/cmd_vel` | Base velocity (geometry_msgs/Twist) |
| Out | `/joint_states` | Joint positions, velocities and efforts |
| Out | `/odom`, `/tf` | Base position seen from the start point (odom → base_footprint) |
| Out | `/clock` | Simulation time |

- The graphs for `/cmd_vel` and for publishing the state have the same layout as for Pinky Pro in Lesson 14. The new one is `/joint_command`.

### Graph: receiving /joint_command

```python
nodes = [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
         ("Context", "isaacsim.ros2.bridge.ROS2Context"),
         ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState")]
values = [("SubscribeJointState.inputs:topicName", "joint_command")]
connects = [("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
            ("Context.outputs:context", "SubscribeJointState.inputs:context")]
```

- The ROS2 Subscribe JointState node receives the message. Applying the received values to the joints is done by the interpolator, not by the graph (Section 6).
- Only the positions in the message are used. The velocity and effort fields are not used. Section 7 shows why.

### Interpolator and gravity compensation come after Play

```python
sim.play()
sim.run(1.0)
joints = {"both": ARM_JOINTS, "left": LEFT_ARM, "none": []}[args.compensate]
compensation = GravityCompensation(joints=joints)    # compensation runs inside the simulator. ROS 2 sends positions only
interpolator = None if direct else JointCommandInterpolator(sim)   # interpolate between received targets every physics step
```

- Both are Python code that runs every physics step. One sets the joint target positions, and the other sets the torque added to the joints.
- `--compensate left` runs with the left arm only, and `none` runs without compensation. They are used for comparison.

### Update once after enabling the extensions

```python
def enable_ros2(app):
    enable_extension("isaacsim.ros2.bridge")
    enable_extension("isaacsim.robot.wheeled_robots")
    app.update()                                         # create the graphs only after the extensions have fully loaded (otherwise it crashed at Play)
```

- When the graphs were created without `app.update()`, Isaac Sim crashed the moment Play started. Lesson 14 uses the same order.

## 3. Trajectory Server

### Terminal 2: trajectory server

```bash
cd ~/nvidia-dli-lecture
source /opt/ros/jazzy/setup.bash
python3 41_pl2m_ros2/trajectory_server.py
```

- `Trajectory server ready: 2 arms, 2 grippers (sending at 50 Hz)` appears.

### Terminal 3: check the topics and actions

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 action list
ros2 topic hz /joint_states
```

### Output

```text
/clock
/cmd_vel
/joint_command
/joint_states
/odom
/tf
/left_gripper_controller/gripper_cmd
/left_joint_trajectory_controller/follow_joint_trajectory
/right_gripper_controller/gripper_cmd
/right_joint_trajectory_controller/follow_joint_trajectory
average rate: 59.776
```

- The six topics come from Isaac Sim, and the four actions come from the trajectory server. `/parameter_events` and `/rosout` are left out.
- `/joint_states` comes about 60 times per second. That is once per physics step.

### The four actions

| Action | Type | Joints |
|---|---|---|
| `/left_joint_trajectory_controller/follow_joint_trajectory` | FollowJointTrajectory | 7 left arm joints |
| `/right_joint_trajectory_controller/follow_joint_trajectory` | FollowJointTrajectory | 7 right arm joints |
| `/left_gripper_controller/gripper_cmd` | GripperCommand | Left hand fingers |
| `/right_gripper_controller/gripper_cmd` | GripperCommand | Right hand fingers |

- These are the same names as in the original `moveit_controllers.yaml`. MoveIt sends trajectories to these names.
- In the original, the simulator node provides these actions itself. Here a separately started ROS 2 node provides them.

### Code: getting one point of the trajectory

```python
i = int(np.searchsorted(self.times, t, side="right")) - 1
dt = self.times[i + 1] - self.times[i]
u = (t - self.times[i]) / dt
a, b = self.positions[i], self.positions[i + 1]
if self.velocities is None:
    return a + (b - a) * u
```

- A trajectory is a set of points that say "which pose at how many seconds". For a time between two points, the target is found by connecting them.
- If the points have no velocities they are connected with a straight line, and if they do, with a cubic curve. This is the same method as the original `trajectory.py`.

### Code: sending targets at a fixed interval

```python
def wall_loop(self, period):
    """Calls step every period. Fixes the next due time and sleeps until then, so it does not drift."""
    due = time.perf_counter()
    while rclpy.ok():
        self.step()
        due += period
        time.sleep(max(0.0, due - time.perf_counter()))
```

- Every 0.02 s (50 Hz) it computes the target at the current time and sends `/joint_command` once. The interval can be changed, as in `--rate 20`.
- It does not care at how many Hz the simulator runs. The receiving side fills that gap (Section 6).
- The targets of the two arms and the grippers are sent together in one message. The message holds the positions and which time of the trajectory the target belongs to (`header.stamp`).

### Code: checking whether it has finished

```python
if t >= trajectory.times[-1] and not state["done"].is_set():
    error = np.abs(actual - trajectory.positions[-1])
    if all(error[i] <= state["tolerance"].get(name, GOAL_TOLERANCE) for i, name in enumerate(order)):
        state["outcome"] = ("succeed", "")
        state["done"].set()
    elif t > trajectory.times[-1] + state["timeout"]:
        state["outcome"] = ("abort", f"Did not reach the goal: largest error {math.degrees(error.max()):.2f}°")
        state["done"].set()
```

- It succeeds when the trajectory time is over and every joint is within 0.035 rad (2°) of the goal. It fails if they are not within that in 3 seconds.
- The two values are `goal_tolerance` and `goal_time_tolerance` from the original configuration.

## 4. Sending Poses

### Terminal 3

```bash
python3 41_pl2m_ros2/send_pose.py forward
python3 41_pl2m_ros2/send_pose.py side
python3 41_pl2m_ros2/send_pose.py carry
python3 41_pl2m_ros2/send_pose.py down
```

- It builds a 3-second trajectory (20 points) from the current pose of both arms to the preset pose and sends it to the two actions.
- When done, it prints the difference between the positions read from `/joint_states` and the goal.

### Output

```text
Arm    Result   Max error[°] Joint 1 err[°] Joint 2 err[°]
Left   success          0.11           0.09          -0.06
Right  success          0.10           0.05           0.06
Arm    Result   Max error[°] Joint 1 err[°] Joint 2 err[°]
Left   success          0.06          -0.05           0.06
Right  success          0.03          -0.03           0.01
Arm    Result   Max error[°] Joint 1 err[°] Joint 2 err[°]
Left   success          0.28           0.08           0.13
Right  success          0.28           0.05          -0.07
Arm    Result   Max error[°] Joint 1 err[°] Joint 2 err[°]
Left   success          0.15           0.01          -0.05
Right  success          0.09           0.02           0.01
```

- All four poses end within 0.3°. The 0.28° of the carry pose is the limit of joint 6 seen in Lesson 39.
- The ROS 2 side sent positions only. The arms do not sag thanks to the compensation inside the simulator. The next section checks this by turning it off on one side.

## 5. Comparing with Compensation on One Arm Only

### Terminal 1: compensate the left arm only

```bash
~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py --compensate left --log work/pl2m/ros2_left.json
```

- Stop terminals 1 and 2 with Ctrl+C, then run terminal 1 again with the command above and terminal 2 with the command from Section 3.
- Send the four poses of Section 4 again from terminal 3. `--log` saves the positions and torques to a file when you quit with Ctrl+C.

### Output

```text
Arm    Result   Max error[°] Joint 1 err[°] Joint 2 err[°]
Left   success          0.11           0.08          -0.06
Right  success          1.66           1.66           0.05
Arm    Result   Max error[°] Joint 1 err[°] Joint 2 err[°]
Left   success          0.06          -0.05           0.06
Right  success          1.27          -0.12           1.27
Arm    Result   Max error[°] Joint 1 err[°] Joint 2 err[°]
Left   success          0.28           0.07           0.13
Right  success          0.71           0.71           0.12
```

- The same trajectories were sent, but the right arm without compensation is left with 1.66° when reaching forward and 1.27° when reaching to the side.
- These are the same values as in Lesson 40, when the arms were moved directly inside the simulator. The compensation works the same through ROS 2.

### Comparison graph

- Top: after stopping, the right arm (drive only) is at 1.66° and the left arm (drive + compensation) at 0.08°.
- Bottom: the holding torque of 11 N·m comes from the drive on the right arm and from the compensation on the left arm. The torque from the left arm's drive is near 0.
- On the right arm the torque spikes when a new trajectory starts. The trajectory starts from "the pose measured now", so the target changes all at once by the amount the arm had sagged.

### Reading it

- Only positions came over ROS 2. The green line in the graph (compensation torque) is nowhere in the ROS 2 messages. The simulator computed it from the pose and added it.
- So MoveIt does not need to know about gravity. Making the arm actually be at the planned pose is the robot's job.

## 6. Interpolating the Received Targets

### The send interval and the robot's rate are different

- The trajectory server sends at 50 Hz and the simulator runs at 60 Hz. The two were not matched.
- The sender should not need to know at how many Hz the robot runs inside. That is also true when sending commands to a real robot.
- The receiving side, that is the robot's controller, has to fill that gap. The interpolator connects the received targets at its own rate.

### What happens when they are applied as is

- The left side is the case where the received values go straight into the Articulation Controller (`--direct`). In 39 of 179 steps there was no new target, so it stayed the same, and the change came all at once in the next step.
- A position drive produces a large torque when the target changes suddenly. The torque from the drive swung between -6.7 and 3.8 N·m.
- The right side is the interpolated case. The target changes evenly every step, and the torque is -0.6 to 1.6 N·m.

### Changing the send frequency did not solve it

- Even with only the send frequency matched to 60 Hz and no interpolation, the torque change was about 6 times that of the interpolated case. The two clocks run separately, so it is not exactly one message per step.
- Sending faster made it worse. This is because the subscribe node of Isaac Sim takes out one message per frame. When 5 targets were sent at once, they were applied one after another over five frames.
- Sending one each time `/joint_states` arrives from the simulator makes it even. But that ties the sender to the robot's rate, so it was not used.

### Real controllers connect the targets on the receiving side

| Controller | What the documentation says |
|---|---|
| joint_trajectory_controller of ros2_control | It interpolates between trajectory points over time, so the spacing between points does not matter. The interpolation methods are `none` and `spline` |
| `servoj` of Universal Robots | `lookahead_time` (0.03 to 0.2 s, default 0.1 s) smooths the trajectory. It says that when the target is updated at a low frequency, a high gain or a short lookahead can cause oscillation |
| FCI of Franka | An interface that sends real-time control values at 1 kHz |

- In an interface that receives trajectories or target positions, the receiving side connects the points. So the user does not care about the robot's rate.
- There are also low-level interfaces, like the FCI of Franka, where values are fed in directly at the robot's rate (1 kHz). Here the sender matches the rate.
- The Subscribe JointState node and the Articulation Controller node of Isaac Sim had no setting for interpolation. So it was built in code.

### Principle: follow slightly late and connect the points

- The received targets are stored as (time, value). Those are the dots.
- A time slightly before now is taken as the "playback time", and the value at that time is taken from the straight line between the points before and after it. That is the blue line.
- Because it follows late, the "next target" has already been received. That is why the points can be connected. This is an example drawn by calculation.

### How long a delay

- The default is 0.1 s, and when the send interval is long it grows to 2 × the interval + 2 steps. Sending at 20 Hz gave 0.127 s.
- The longer the delay, the better it holds when messages come late. In return it follows that much later.
- The send interval is estimated from the time difference of the received messages. The user does not need to give it.

### Code: receiving

```python
when = stamp if stamp > 0.0 else now                       # if the sender wrote no stamp, use the time of arrival
gap = when - self.newest
fresh = self.play is None or gap >= 0.3                    # first message, or resumed after a break
if 0.0 < gap < 0.3:                                        # arriving continuously: estimate the send interval
    self.period += 0.1 * (gap - self.period)
    self.delay = max(self.DELAY, 2.0 * self.period + 2.0 * dt)
if fresh:
    self.play = when - self.delay                          # go from the current target to the first target over delay
```

- Every physics step it reads the output of the subscribe node (joint names, positions, time), and if it is a new message it stores (time, value) for each joint.
- On the first message, or when messages resume after a break of more than 0.3 s, it inserts a start point so that it goes from the current target to the new target over `delay`. The target does not jump all at once.

### Code: playback every step

```python
behind = (now - self.delay) - self.play                    # if playback is behind, catch up 5 % faster
step = min(self.play + dt * (1.05 if behind > dt else 1.0), now - self.delay, self.newest)
self.play = max(step, self.play)
for name, points in self.points.items():
    value = points[-1][1]                                  # everything received has been played: hold the last value
    for (t0, v0), (t1, v1) in zip(points, list(points)[1:]):
        if self.play < t1:
            value = v0 if self.play <= t0 else v0 + (v1 - v0) * (self.play - t0) / (t1 - t0)
            break
    targets[0, self.names.index(name)] = value
self.robot.set_dof_position_targets(targets, self._every)
```

- The playback time moves forward by one step every step. It does not pass the time of the last received target.
- The value is found by connecting the two points before and after the playback time with a straight line, and it is set as the joint target position.
- When the trajectory ends, it arrives at the last target and stops. It does not go beyond what was received.

### When messages come late

- When there is nothing left to play, it stops there and waits. When messages resume, it continues from where it stopped. It does not skip the backlog all at once.
- The time it fell behind is caught up slowly by playing 5 % faster.
- On the right of the figure above, near 2.5 s, there is a mark of one stalled step. Such stalls happened occasionally, and there were 0 in the runs of Sections 4 and 5.

### Terminal: measuring with different intervals

```bash
python3 41_pl2m_ros2/trajectory_server.py --rate 20
python3 41_pl2m_ros2/check_ripple.py work/pl2m/ros2_direct50.json work/pl2m/ros2_rate20.json work/pl2m/ros2_rate50.json work/pl2m/ros2_rate100.json work/pl2m/ros2_rate250.json work/pl2m/ros2_sync.json
```

- Run the simulator with `--compensate left --log FILE`, and send `send_pose.py forward` while changing `--rate` of the trajectory server to 20, 50, 100 and 250.
- `direct50` in the first row is a log from running the simulator with `--direct`, without interpolation. The last row is from running the server with `--sync`, sending each time `/joint_states` arrives.

### Output

```text
Log                          Target unchanged  Max step[°]   Drive torque[N·m] Mean step diff Max err[°]
ros2_direct50.json                   39 / 179         2.09       -6.7 ~ 3.8              1.20       3.48
ros2_rate20.json                      0 / 181         0.78       -0.7 ~ 0.7              0.10       3.66
ros2_rate50.json                      1 / 180         0.75       -0.6 ~ 1.6              0.08       3.58
ros2_rate100.json                     3 / 180         0.78       -1.2 ~ 1.2              0.09       3.74
ros2_rate250.json                     0 / 180         0.75       -0.5 ~ 0.7              0.06       3.58
ros2_sync.json                        0 / 180         0.75       -0.7 ~ 0.7              0.07       3.58
```

- With interpolation, the torque change is 0.06 to 0.10 whether sending at 20 Hz or at 250 Hz. That is 1/12 or less of the case applied as is (1.20).
- The sender can choose the interval freely. There is no difference from the case matched to the robot's rate (`sync`).

### What was gained and what it cost

- Gained: the motion is even without the sender knowing the robot's rate.
- Cost: it follows late by the set delay (0.1 s). How much later it finishes was not measured separately.
- The error after stopping does not change (left arm 0.08°, right arm 1.66°).

## 7. Common mistakes: Wiring the effort Field Erases the Compensation

### Terminal 1

```bash
~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py --compensate left --wire-effort
```

- `--wire-effort` wires the received message to the Articulation Controller, including the effort field, which is the wrong wiring. Send `send_pose.py forward` from terminal 3.

### Output

```text
Arm    Result   Max error[°] Joint 1 err[°] Joint 2 err[°]
Left   success          1.69           1.69          -0.06
Right  success          1.65           1.65           0.05
```

- The left arm, which has compensation, also sagged 1.69°. It became the same as the right arm without compensation.

### Why

```python
if wire_effort:      # wired like this, the message's effort goes in as joint force
                     # and overwrites the force added for gravity compensation
    connects += [("SubscribeJointState.outputs:effortCommand", "ArticulationController.inputs:effortCommand")]
```

- It appears that the Articulation Controller rewrites the torque added as compensation every frame. The order in which this happens inside was not checked.
- It was erased even though the trajectory server sent the effort field empty. Wiring the field is enough to cause it.
- Following an example that wires all three fields (position, velocity, effort) as is makes the compensation disappear. The interpolator of this lesson uses only the position.

## 8. Grippers and Wheels

### Terminal 3: grippers

```bash
python3 41_pl2m_ros2/send_pose.py transport --grip 0.03
```

```text
Left gripper: position 29.7 mm, reached yes
Right gripper: position 29.7 mm, reached yes
```

- After moving the arms to the driving pose, it opens the grippers 30 mm. This is sent with the GripperCommand action.
- It has arrived when within 2 mm of the goal. If it does not move for 1 second, it is treated as stalled and the action ends. Gripping an object is checked in a later lesson.

### Terminal 3: wheels

```bash
timeout 4 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}}"
ros2 topic echo /odom --once --field pose.pose.position
```

```text
x: 1.0282757470313753
y: -0.0005499790782695639
z: -0.0007087199110743307
```

- Sending 0.25 m/s for about 4 seconds makes `/odom` show 1.03 m. The sending time was not exactly 4 seconds.
- The robot keeps the last velocity it received. After `timeout` ends the publisher it **keeps driving** until a zero command arrives, so read `/odom` right away or stop it first with `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`. In the run recorded for the video (December 2, 2026), `/odom` was read about 10 seconds later and already showed 3.56 m.
- The robot was set to start almost touching the ground (2 mm). When it was dropped from 5 cm, the z of `/odom` was off at -0.033.

## 9. Next Lesson

### Getting ready to attach MoveIt

- The action names are the same as in the original MoveIt configuration. When MoveIt starts, it will send trajectories to this trajectory server.
- `send_pose.py` in this lesson sent trajectories without velocities. Trajectories with velocities, which MoveIt sends, are checked in the next lesson.
- For MoveIt to know the robot's current pose, it needs `/joint_states` and the `/tf` between the links. `/tf` currently publishes only odom → base_footprint. The rest is added in the next lesson.

## 10. Things to Try

### Change it yourself

- Run with `--compensate none` and send `send_pose.py forward` to see whether both arms sag about 1.7°.
- Start the trajectory server with `--rate 10` and read the log with `check_ripple.py` to see what happens to the interpolator's delay and the torque change.
- Reduce `JointCommandInterpolator.DELAY` to 0.03 and run with `--rate 50` to see how many stalled steps occur.
- Use `ros2 topic echo /joint_command --once` to see whether the message holds only positions and the time.

## 11. Summary

### What to remember

- The ROS 2 side (MoveIt, trajectory server) sends positions only. Gravity compensation is placed inside the simulator, on the robot side. The original and commercial robot arms have the same structure.
- The sender can send at its own interval. Connecting the received targets at the robot's rate is the receiver's job, and Isaac Sim has no setting for it, so the interpolator was built in code.
- Principle of the interpolation: store the received targets as (time, value), and take the value at a playback time 0.1 s late from the straight line between two targets.
- Applying the received values as is made the drive torque swing between -6.7 and 3.8 N·m. With interpolation it is even at any send interval.
- Wiring the effort field of `/joint_command` to the Articulation Controller erases the compensation.

### Limitations

- MoveIt is not attached yet. Trajectories with velocities, trajectory cancellation and error checks along the path were not verified.
- The interpolation connects two targets with a straight line. A method that also matches velocities was not built.
- The interpolator's delay of 0.1 s is a chosen value. Whether it can be shorter, and how much is needed on a PC separated by a network, was not measured.
- What was taken from the documentation of real controllers is only the fact that "the receiving side interpolates". Whether the calculation inside is the same as the interpolator of this lesson could not be confirmed.
- Computing the torque on the ROS 2 side and sending it was not tried.
- These are results checked on one lesson PC (Isaac Sim 5.1, ROS 2 Jazzy).

### Sources

| Content | Document |
|---|---|
| Interpolation in joint_trajectory_controller | [userdoc](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html), [trajectory](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html) |
| lookahead_time and gain of UR `servoj` | [Servoj command](https://www.universal-robots.com/articles/ur/programming/servoj-command/) |
| 1 kHz of Franka FCI | [Franka Control Interface Overview](https://frankarobotics.github.io/docs/overview.html) |

- These documents were opened in November 2026. Only statements checked directly against the text are listed.
