# 36. Controlling the Simulator with ROS 2: Automated Autonomous Driving Tests — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [35. Two Pinky Pros in Pink City](../35_two_pinkys/README.md).

| File |
|---|
| [nav_test.py](nav_test.py) |

## 1. Automating the Tests Done by Hand

### What this lesson does

- In Lessons 18 · 35 the goal was given by hand, and arrival was checked by eye.
- This time **one script** places the robot at the start point, gives the goal, and judges the arrival. This is repeated many times to get a **pass rate**.
- For that, the simulator must be controllable over ROS 2. The **Simulation Interfaces** services of Isaac Sim are used.

### The order of one trial

- Steps 1 · 4 are done to the simulator, and steps 2 · 3 to Nav2.
- The judgment uses the **true position** known to the simulator, not what Nav2 says.

### What you need

- The Pinky Pro setup of Lesson 11 (`prepare_pinky.sh`) and the map of Lesson 17 (`work/pink_city/pink_city_map.yaml`)
- The `pinky_navigation` package built in Lesson 18
- The ROS 2 package `simulation_interfaces` (checked below)

### Checking the simulation_interfaces package

```bash
source /opt/ros/jazzy/setup.bash
ros2 interface list | grep -c simulation_interfaces
```

```text
38
```

- It is a standard ROS 2 set meant for controlling any kind of simulator with the same messages. Isaac Sim implements this standard.
- If `0` appears, install it with `sudo apt install ros-jazzy-simulation-interfaces`. It was already on the lesson PC (1.5.1).

## 2. Starting the Simulator: One More Line This Time

### Terminal 1: Pink City + Pinky Pro

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
source common/isaac_ros_env.sh
~/isaacsim/python.sh 16_pink_city/pink_city.py --ros2 --sim-control --gui
```

- It differs from Lesson 18 in two places: the line `source common/isaac_ros_env.sh` and the option `--sim-control`.
- `--sim-control` = turns on the simulator control services.

### Output

```text
Using the ROS 2 (jazzy) bundled with Isaac Sim. ROS_DOMAIN_ID = 0
...
ROS 2 connected: ROS_DOMAIN_ID = 0, start position (-1.05, -0.5) heading 90.0°
Pink City: 3.0 × 3.0 m, road width 0.4 m, block 0.65 m
```

- The first line is printed by `isaac_ros_env.sh`.
- If you have set `ROS_DOMAIN_ID`, that number appears.

### Why one more line is needed

| | Python | Simulator control services |
|---|---|---|
| System ROS 2 (`/opt/ros/jazzy`) | 3.12 | Isaac Sim cannot load it |
| ROS 2 inside Isaac Sim | 3.11 | Works |

- The topics so far (`/scan`, `/odom`, etc.) do not go through Python, so they also worked with the system ROS 2.
- The control services are written in Python (`rclpy`), so one that matches the Python 3.11 of Isaac Sim is needed.

### What isaac_ros_env.sh does

- **Only in this terminal**, it removes the paths of the system ROS 2 and makes the ROS 2 Jazzy bundled inside Isaac Sim be used.
- `ROS_DOMAIN_ID` is left as it is. Communication with the `ros2` commands · Nav2 · RViz2 of the other terminals works as before.
- The `ros2` command can no longer be used in this terminal. That is fine because this terminal only runs the simulator.

### If you leave it out

```text
--sim-control uses the ROS 2 inside Isaac Sim. Run this first in the same terminal:  source common/isaac_ros_env.sh
There was an error running python
```

- The script tells you and exits. Run the line as instructed and start again.
- When they were mixed without this check on the lesson PC, the services did not come up or Isaac Sim crashed.

## 3. Controlling the Simulator with ROS 2 Services

### Terminal 2: service list

```bash
source /opt/ros/jazzy/setup.bash
ros2 service list | grep -E "entit|simulat|world"
```

```text
/delete_entity
/get_available_worlds
/get_current_world
/get_entities
/get_entities_states
/get_entity_info
/get_entity_state
/get_simulation_state
/get_simulator_features
/load_world
/reset_simulation
/set_entity_state
/set_simulation_state
/spawn_entity
/step_simulation
/unload_world
```

### Services used in this lesson

| Service | Role |
|---|---|
| `/get_simulation_state` · `/set_simulation_state` | Read · change the play · pause state |
| `/get_entity_state` | Read the position · velocity of an object |
| `/set_entity_state` | Move an object to the desired place |
| `/reset_simulation` | Return to the initial state |

- entity = one object in the scene. Its name is the Prim path shown in the Stage window.

### Pause and play

```bash
ros2 service call /set_simulation_state simulation_interfaces/srv/SetSimulationState "{state: {state: 2}}"
ros2 service call /set_simulation_state simulation_interfaces/srv/SetSimulationState "{state: {state: 1}}"
```

```text
simulation_interfaces.srv.SetSimulationState_Response(result=simulation_interfaces.msg.Result(result=1, error_message=''))
```

- 1 = play, 2 = pause. `result=1` in the response means success.
- While paused, `/clock` stops, and on play it is published 60 times per second again (lesson PC: 59.7).

### Reading the robot position

```bash
ros2 service call /get_entity_state simulation_interfaces/srv/GetEntityState "{entity: '/World/pinky/base_footprint'}"
```

```text
... result=1 ... position=geometry_msgs.msg.Point(x=-1.0500000715255737, y=-0.5000000596046448, z=1.1622901041619116e-07) ...
```

- This is the **true position** known to the simulator (city coordinates). It has neither sensor noise nor estimation error.
- The response is long, so only the position part is shown.

### Read with the body (base_footprint)

| Name read | Initial (x, y) | After driving straight for 4 seconds (x, y) |
|---|---|---|
| `/World/pinky` | (-1.05, -0.50) | (-1.05, -0.50) |
| `/World/pinky/base_footprint` | (-1.05, -0.50) | (-1.05, -0.09) |

- `/World/pinky` is the top Prim that contains the robot, so its value stays the same while driving.
- What actually moves is the body `base_footprint` under it.

### Moving the robot

```bash
ros2 service call /set_entity_state simulation_interfaces/srv/SetEntityState "{entity: '/World/pinky/base_footprint', state: {pose: {position: {x: 1.05, y: 0.5}, orientation: {z: -0.7071, w: 0.7071}}}}"
```

```text
... result=1, error_message='Successfully set state for entity: /World/pinky/base_footprint. Position, orientation, and velocities set successfully.'
```

- The robot teleports to city coordinates (1.05, 0.5). `orientation` is the heading that faces -90°.
- If no velocity is written, it goes in as 0 and the robot is moved while stopped.

### Move with the body as well

| Name moved | True position of the body after the move | Difference from the target (1.05, 0.5) |
|---|---|---|
| `/World/pinky` | (1.048, 0.083) | 42 cm |
| `/World/pinky/base_footprint` | (1.049, 0.495) | 0.5 cm |

- Measured with a robot that had driven 0.41 m. Moving `/World/pinky` places the robot off by as much as it has driven so far.
- A robot that has never driven is placed at the same spot either way, so this difference is easy to miss if you try only once.

### Returning to the start: /reset_simulation

```bash
ros2 service call /reset_simulation simulation_interfaces/srv/ResetSimulation
```

- The robot returns to the place of `/World/pinky` (the initial place) and `/odom` also starts again from 0.
- On the lesson PC `/clock` did not return to 0 and kept going (38 s → 42 s).
- The tests of this lesson change the start place, so **moving** is used instead of resetting.

## 4. Using It Together with Nav2

### Terminal 3: robot_state_publisher

```bash
source /opt/ros/jazzy/setup.bash
ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=true \
    -p robot_description:="$(cat ~/nvidia-dli-lecture/work/pinky_description/urdf/pinky.urdf)"
```

- The same command as terminal 2 of Lesson 18.

### Terminal 4: Nav2

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
ros2 launch pinky_navigation bringup_launch.xml \
    map:=$HOME/nvidia-dli-lecture/work/pink_city/pink_city_map.yaml \
    params_file:=$HOME/nvidia-dli-lecture/18_pinky_nav2/nav2_params.yaml use_sim_time:=True
```

- The same command as terminal 3 of Lesson 18. It is ready when `Managed nodes are active` appears twice.

### Terminal 5: RViz2

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
rviz2 -d ~/nvidia-dli-lecture/18_pinky_nav2/rviz/nav2.rviz --ros-args -p use_sim_time:=true
```

- It is not needed for the test. It is started to see what happens.

### If only the robot is moved: Nav2 does not know

- In Isaac Sim on the left, the robot is across from the headquarters (the top right road).
- Nav2 in RViz2 on the right does not know it was moved. The costmap made from the lidar (thick lines) does not match the walls of the map and lies skewed on it.

### After telling it the new position

- The same thing as `2D Pose Estimate` in RViz2 is done with the topic `/initialpose`.
- The robot model moves to the top right, and the costmap overlaps the walls again.

### Converting coordinates: map ↔ city

```python
def map_to_city(x, y, yaw_deg=0.0):
    """Map coordinates → simulator (city) coordinates. Lesson 18: map (x, y) = city (Y + 0.5, -X - 1.05)."""
    return -y - 1.05, x - 0.5, yaw_deg + 90.0


def city_to_map(x, y):
    return y + 0.5, -x - 1.05
```

- Nav2 speaks in map coordinates, and the simulator in city coordinates. The test script is written in map coordinates and converts when needed.
- (0, 0) of the map coordinates is the place where the map building started in Lesson 17.

## 5. Reading the Test Script

### Routes to test

```python
BODY = "/World/pinky/base_footprint"
# Routes to test: name, start (x, y, heading[deg]), goal (x, y). All in map coordinates [m]
ROUTES = [("Start → Across from HQ", (0.0, 0.0, 0.0), (1.0, -2.1)),
          ("Across from HQ → Start", (1.0, -2.1, 180.0), (0.0, 0.0)),
          ("Start → Intersection", (0.0, 0.0, 0.0), (0.5, -1.05))]
```

- This is the beginning of `36_auto_test/nav_test.py`. It cycles through the three routes.
- To add a route, add one line to this table.

### 1. Move

```python
request = SetEntityState.Request(entity=BODY)
request.state.pose.position.x, request.state.pose.position.y = city_x, city_y
request.state.pose.orientation.z = math.sin(math.radians(city_yaw) / 2)
request.state.pose.orientation.w = math.cos(math.radians(city_yaw) / 2)
answer = self.call(self.set_state, request)
if answer.result.result != 1:
    raise RuntimeError(f"Teleport failed: {answer.result.error_message}")
self.wait(1.0)
if math.dist(self.true_position(), (x, y)) > 0.05:
    raise RuntimeError("The robot was teleported but is not at that place.")
```

- The `/set_entity_state` called from the terminal in section 3 is called from Python.
- It checks `result` of the response, and after the move reads the position again to check that it is really that place.

### 2. Tell

```python
self.estimate, end = None, self.now() + 10.0
while self.now() < end:
    if self.estimate is not None and math.dist(self.estimate, (x, y)) < 0.10:
        break
    self.initial.publish(message)
    self.wait(0.5)
else:
    return False
for client in self.clear:
    self.call(client, ClearEntireCostmap.Request())
```

- It sends `/initialpose` and checks until the estimated position of Nav2 (`/amcl_pose`) moves to the new place. It does not wait for a fixed time.
- After that it clears the costmaps, because the obstacle traces seen from the place before the move remain.

### 3. Drive

```python
sent = self.nav.send_goal_async(goal)
rclpy.spin_until_future_complete(self, sent, timeout_sec=10.0)
handle = sent.result()
start, result = self.now(), handle.get_result_async()
while not result.done() and self.now() - start < limit:
    rclpy.spin_once(self, timeout_sec=0.05)
if not result.done():
    handle.cancel_goal_async()
    return "timeout", self.now() - start
return STATUS.get(result.result().status, str(result.result().status)), self.now() - start
```

- This is what was done with `ros2 action send_goal` in Lesson 18 (only part is shown).
- When it ends, it returns the status (arrived · aborted) and the time taken. Beyond `--limit` seconds it cancels and records "timeout".

### 4. Judge

```python
error = math.dist(self.true_position(), (goal_x, goal_y))
estimate_error = math.dist(self.true_position(), self.estimate) if self.estimate else float("nan")
passed = status == "arrived" and error <= tolerance
```

- `true_position()` = the true position read with `/get_entity_state`, converted to map coordinates.
- Pass = Nav2 said "arrived", and the **true position** is within `--tolerance` (default 10 cm) of the goal.
- Estimate error = the distance between the position Nav2 believes and the true position. It is not used for the judgment, only recorded.

## 6. Running It

### Terminal 6: 12 trials

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
python3 36_auto_test/nav_test.py --trials 12 --out work/nav_test_result.json
```

- It goes through the three routes four times.

### Output

```text
Trials: 12, pass criterion: arrived + within 10 cm of the goal
  1  Start → Across from HQ arrived   17.9 s  to goal   8.6 cm  estimate error  6.1 cm  →  pass
  2  Across from HQ → Start arrived   22.6 s  to goal   3.6 cm  estimate error  7.8 cm  →  pass
  3  Start → Intersection   arrived    9.1 s  to goal   9.0 cm  estimate error  1.8 cm  →  pass
...
 12  Start → Intersection   arrived    9.3 s  to goal  10.0 cm  estimate error  3.3 cm  →  fail
Passed 11/12 (92%)
  Start → Across from HQ passed 4/4  arrived 4/4  mean 16.5 s  mean to goal 7.1 cm
  Across from HQ → Start passed 4/4  arrived 4/4  mean 24.4 s  mean to goal 4.8 cm
  Start → Intersection   passed 3/4  arrived 4/4  mean 9.2 s  mean to goal 9.5 cm
Result saved: work/nav_test_result.json
```

### In motion

- The robot can be seen teleporting when the route changes. A person presses nothing.

### Reading it

- This is the run recorded for the video (December 2, 2026). In all 12 trials Nav2 said "arrived". Of those, trial 12 stopped just over 10 cm away (printed as 10.0 cm) and was judged a fail.
- In an earlier run it was trial 9, at 11.0 cm. Which trial fails changes from run to run; in both runs the Intersection route stopped the farthest on average.
- The goal tolerance of Nav2 is 8 cm. Nav2 judges arrival by **the position it estimates**, so the true position can be off by the estimate error on top of that.
- This is a failure that does not show when trying once or twice by hand.

### All results on the lesson PC (settings as in Lesson 18)

| Condition | Trials | Nav2 arrived | Passed (within 10 cm) | True distance to the goal |
|---|---|---|---|---|
| Start position fixed | 45 | 45 | 43 | 3.2 to 11.0 cm |
| Start position shifted by up to 5 cm | 18 | 18 | 18 | 2.9 to 8.9 cm |

- The 45 fixed trials = three runs of 12 (the last one is the run of the video) + three runs of 3 (one of those runs with a window open).
- No trial was aborted or timed out.

### Shifting the start position

```bash
python3 36_auto_test/nav_test.py --trials 6 --jitter 0.05 --seed 1
```

- The start position is shifted by up to 5 cm each time. This is to avoid testing exactly the same condition every time.
- With the same `--seed` it is shifted in the same sequence. A failed trial can be tried again.

## 7. Changing One Setting

### The value to change: goal tolerance

```bash
cd ~/nvidia-dli-lecture
sed 's/xy_goal_tolerance: 0.08/xy_goal_tolerance: 0.14/' 18_pinky_nav2/nav2_params.yaml > work/nav2_params_test.yaml
```

- `xy_goal_tolerance` = the distance that Nav2 accepts as "arrived". In Lesson 18 the official value 0.25 was reduced to 0.08.
- Stop terminal 4 (Nav2) with Ctrl+C and start it again with `params_file:=$HOME/nvidia-dli-lecture/work/nav2_params_test.yaml`. Leave the simulator as it is.

### Changing it to 0.14

```text
Passed 4/12 (33%)
  Start → Across from HQ passed 1/4  arrived 4/4  mean 13.8 s  mean to goal 10.6 cm
  Across from HQ → Start passed 3/4  arrived 4/4  mean 20.4 s  mean to goal 8.6 cm
  Start → Intersection   passed 0/4  arrived 4/4  mean 8.6 s  mean to goal 15.3 cm
```

- This is the run of the video. Nav2 said "arrived" in all 12 trials, but the robot actually stopped 6.9 to 16.4 cm away, and only 4 were within 10 cm.
- In earlier runs it was 0 of 12 (10.1 to 15.6 cm) and 2 of 6. Together that is 6 passes out of 30.

### Changing it to 0.25 (the official value): it does not start moving

```text
  2  Across from HQ → Start timeout   91.0 s  to goal 229.1 cm  estimate error  6.9 cm  →  fail
  3  Start → Intersection   timeout   91.0 s  to goal 119.1 cm  estimate error  8.3 cm  →  fail
```

- In all 6 trials the robot could not get away from the start point. `Failed to make progress` repeats in the Nav2 log.
- The localization was correct (estimate error 4 to 12 cm). It is not that it could not find a path; it **did not go**.

### Narrowing down the cause

| Goal tolerance | Minimum lookahead distance | Result |
|---|---|---|
| 0.14 | 0.15 | Starts and arrives (30 trials) |
| 0.16 | 0.15 | Does not start (6 trials) |
| 0.25 | 0.15 | Does not start (6 trials) |
| 0.25 | 0.30 | Starts and arrives (6 trials, stops at 17 to 24 cm) |

- Minimum lookahead distance `min_lookahead_dist` = the shortest distance to the point on the path that the robot looks at to follow. In Lesson 18 it was reduced from 0.3 to 0.15.
- When the goal tolerance was larger than this value, the robot did not start. The point to follow is in effect already inside the "arrival range".
- In the last row `lookahead_dist` was also raised together from 0.25 to 0.3.

### In one picture

- One dot is one trial. Every dot is a trial where Nav2 said "arrived".
- With a larger tolerance the robot stops that much farther away. Only at 0.08 are most within 10 cm.

### Reading it

- In the official settings the values are tied to each other (tolerance 0.25 < minimum lookahead distance 0.3). If only one side had been reduced in Lesson 18, the robot would not have started.
- Running the same test every time a setting is changed shows this kind of thing in numbers before it has to be found by hand.

## 8. Things to Try

### Change it yourself

- Run with a narrower pass criterion, `--tolerance 0.08`. See which route fails first.
- Add one more route to `ROUTES`. Example: `("Intersection → Start", (0.5, -1.05, 90.0), (0.0, 0.0))`
- Raise `desired_linear_vel` from 0.2 to 0.3 and run 12 trials. How do the time taken and the arrival distance change?
- Save the result file (`work/nav_test_result.json`) separately for each setting and compare them.

## 9. Summary

### What to remember

- Isaac Sim can be controlled with ROS 2 services (Simulation Interfaces): play · pause, reading a position, moving, resetting.
- When using this feature, add the line `source common/isaac_ros_env.sh` in the simulator terminal.
- Read and move the position of the robot with the body (`base_footprint`), not the top Prim.
- After moving the robot, Nav2 must be told the new position and the costmaps must be cleared.
- The judgment uses the true position from the simulator, not what the system under test (Nav2) says.

### Limits

- These results were measured with one lesson PC, three routes, and one robot. The number of trials is 6 to 33 per condition.
- "The robot does not start when the tolerance is larger than the minimum lookahead distance" was confirmed with the four conditions of the table above. It was not compared against the Nav2 source code.
- The clock continuing after `/reset_simulation` was confirmed twice. Tests mixed with resets were tried only 3 times (all passed).
- `/spawn_entity`, `/step_simulation`, and `/load_world` were not covered.
- The cause of the control services not coming up when started with the system ROS 2 `source`d was confirmed only as far as the different Python versions.
