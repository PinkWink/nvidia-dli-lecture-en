# 35. Two Pinky Pros in Pink City: Namespaces and Simultaneous Autonomous Driving — Command Sheet

- This sheet lists the terminal commands typed in the video and the expected output, in order. It follows [34. Making a Quadruped Robot Walk](../34_quadruped/README.md).

| File |
|---|
| [start_nav2.py](start_nav2.py) |
| [two_pinky_nav2.launch.py](two_pinky_nav2.launch.py) |
| [two_pinkys.py](two_pinkys.py) |

## 1. When There Are Two Robots

### What this lesson does

- Put **two** Pinky Pros in the Pink City of Lessons 16 to 18.
- The two robots go to their goals **at the same time**, each with its own Nav2.
- For that, the topics of the two robots must be separated so they do not mix. The way to do it is the **namespace**.

### What you need

- The Pinky Pro setup of Lesson 11 (`prepare_pinky.sh`) and the map of Lesson 17 (`work/pink_city/pink_city_map.yaml`)
- The `pinky_navigation` package built in Lesson 18
- In every terminal, first `source /opt/ros/jazzy/setup.bash`

### First, putting in two robots without separating anything

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 35_two_pinkys/two_pinkys.py --gui --no-namespace
```

- `--no-namespace`: both robots use exactly the same topic names as in Lesson 14. This makes them overlap on purpose.

### Result: two robots share one topic

```text
$ ros2 topic info /scan
Publisher count: 2
$ ros2 topic info /cmd_vel
Subscription count: 2
```

- There are two publishers of `/scan`. The subscriber cannot tell which robot's lidar it is. The rate also appears as about 20 Hz instead of 10 Hz.
- There are also two subscribers of `/cmd_vel`.

### One /cmd_vel moves both robots together

| | Before the command (x, y) | 5 seconds after 0.1 m/s on `/cmd_vel` |
|---|---|---|
| pinky1 | (-1.05, -0.50) | (-1.05, 0.00) |
| pinky2 | (1.05, 0.50) | (1.05, 0.00) |

- Each of the two robots went 0.5 m forward in 5 seconds. There is no way to move only one.
- The robot keeps the last command it received. After the publisher stops, it keeps driving until a zero command is sent or the simulator is stopped.
- `/odom` and `/tf` also have two publishers. It is impossible to tell which robot's position it is, so Nav2 cannot be used in this state.

## 2. Namespaces

### Putting the robot name in front of the topic name

- `/cmd_vel` → `/pinky1/cmd_vel`, `/pinky2/cmd_vel`. The names differ, so they do not mix.
- `/tf` is also kept separate per robot. So the two robots can use the same frame names such as `odom` and `base_footprint`.
- Only `/clock` is shared, because the simulation has one clock.

### The Isaac Sim side: the Node Namespace field

```python
def _namespaced(nodes, namespace):
    return [(f"{node}.inputs:nodeNamespace", namespace) for node in nodes] if namespace else []
```

- Every ROS 2 node of Isaac Sim (Subscribe Twist, Publish Odometry …) has a **Node Namespace** field.
- Putting `pinky1` here turns the topic `cmd_vel` of that node into `/pinky1/cmd_vel`.
- This one line was added to the graph functions of Lesson 14 so that they take the name as an argument (`14_pinky_ros2/pinky_ros2.py`).

### One robot = one pass of the loop

```python
ROBOTS = [("pinky1", -1.05, -0.5, 90.0),
          ("pinky2", 1.05, 0.5, -90.0)]

for k, (name, x, y, yaw) in enumerate(ROBOTS):
    robot = f"/World/{name}"                       # a different Prim path for each robot
    import_pinky(stage, urdf, height=0.0, path=robot)
    add_lidar(stage, robot=robot)
    add_cmd_vel_subscriber(robot=robot, namespace=name, graph=f"/Graphs/{name}_cmd_vel")
    add_state_publishers(robot=robot, namespace=name, graph=f"/Graphs/{name}_state", clock=(k == 0))
    add_sensor_publishers(robot=robot, namespace=name, graph=f"/Graphs/{name}_sensors")
```

- This is the core of `35_two_pinkys/two_pinkys.py` (only part is shown). It calls the functions of Lessons 11 · 12 · 14 as they are.
- Only three things differ per robot: the **Prim path**, the **namespace**, and the **graph path**.
- `clock=(k == 0)`: only the graph of the first robot publishes `/clock`.

### Start positions

| Robot | City coordinates (x, y) | Heading | Place |
|---|---|---|---|
| pinky1 | (-1.05, -0.5) | 90° (+Y) | Left road. Same place as Lessons 16 to 18 |
| pinky2 | (1.05, 0.5) | -90° (-Y) | Right road. Opposite side |

- Adding rows to the table gives three or four robots. Only two were checked in this lesson.

## 3. Putting In Two Robots

### Terminal 1: Pink City + two Pinky Pros

```bash
source /opt/ros/jazzy/setup.bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 35_two_pinkys/two_pinkys.py --gui
```

- Stop the one started with `--no-namespace` earlier with Ctrl+C and run again.

### Output

```text
pinky1: Prim /World/pinky1, namespace 'pinky1', start (-1.05, -0.5) heading 90.0°
pinky2: Prim /World/pinky2, namespace 'pinky2', start (1.05, 0.5) heading -90.0°
 time[s]  pinky1 x       y heading  pinky2 x       y heading
       5     -1.05   -0.50      90      1.05    0.50     -90
```

- Every 5 seconds the actual positions of the two robots (city coordinates) are printed.

### The Isaac Sim screen

- pinky1 stands on the left road and pinky2 on the right road.
- The Stage window shows `/World/pinky1` and `/World/pinky2` separately.

### Terminal 2: topic list

```text
$ ros2 topic list
/clock
/pinky1/camera/image_raw
/pinky1/cmd_vel
/pinky1/imu
/pinky1/joint_states
/pinky1/odom
/pinky1/scan
/pinky1/tf
/pinky2/camera/image_raw
/pinky2/cmd_vel
...
```

- Each robot got one set of the same topics. Only `/clock` is single.

### Moving only one robot

```bash
ros2 topic pub -r 10 /pinky2/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

| | Before the command (x, y) | After 5 seconds |
|---|---|---|
| pinky1 | (-1.05, -0.50) | (-1.05, -0.50) |
| pinky2 | (1.05, 0.50) | (1.05, -0.01) |

- Only pinky2 moved. After checking, stop with Ctrl+C, and restart the simulator to return to the initial positions.

## 4. One Set of Nav2 per Robot

### What is started twice

| Started for each robot | Role | Lesson |
|---|---|---|
| robot_state_publisher | `/pinky1/joint_states` → tf of the robot body | 15 |
| map_server · amcl | Publishing the map, localization | 18 |
| planner · controller · bt_navigator … | Path planning, driving | 18 |
| RViz2 | One window per robot | 18 |

- All of them are started in the same namespace (`pinky1`, `pinky2`). Both use the same map file.
- One launch file (`35_two_pinkys/two_pinky_nav2.launch.py`) repeats this table twice and finally runs `start_nav2.py`.

### The settings of Lesson 18 as they are, with only three changes

```python
text = open(PARAMS).read()                                    # 18_pinky_nav2/nav2_params.yaml
text = text.replace("topic: /scan", f"topic: /{name}/scan")
text = text.replace("initial_pose: [0, 0, 0]",
                    f"initial_pose: {{x: {mx:.3f}, y: {my:.3f}, z: 0.0, yaw: {myaw:.4f}}}")
text = f"{name}:\n" + "".join("  " + line for line in text.splitlines(keepends=True))
```

- **Lidar topic**: makes the costmap read `/pinky1/scan`.
- **Initial pose**: tells AMCL where on the map the robot starts.
- **One level with the robot name at the top**: `amcl:` is the settings of `/amcl`. `/pinky1/amcl` reads `amcl:` under `pinky1:`.

### Initial pose: city coordinates → map coordinates

| Robot | City coordinates (x, y, heading) | Map coordinates (x, y, heading) |
|---|---|---|
| pinky1 | (-1.05, -0.5, 90°) | (0, 0, 0°) |
| pinky2 | (1.05, 0.5, -90°) | (1.0, -2.1, 180°) |

- The map was made in Lesson 17 with the place of pinky1 as the origin. So pinky1 is at (0, 0).
- Conversion: map (x, y) = (city Y + 0.5, -city X - 1.05), and 90° is subtracted from the heading.

### Nav2 turns on only after it receives the "startup"

- The Nav2 nodes do not work just by being started. The manager (lifecycle_manager) has to send "configure → activate" to each node in turn.
- Normally the manager begins this by itself as soon as it starts (autostart).
- On the lesson PC with two robots, this way failed all four times. It stops with `Failed to change state for node: …`.

### Seen in the log: sent too early

```text
[map_server]: failed to send response to /pinky2/map_server/change_state (timeout): client will not receive response
```

- The manager sends the first request 0.1 to 1 second after it starts. At that time the nodes have not all found each other yet.
- The log above means that the map server "could not find the peer to receive the response and dropped it". The manager keeps waiting for that response.
- The underlying cause of why this happens was not confirmed.

### Solution: check that they are ready to receive, then send

```python
def connected(node, robot, group):
    if node.count_services(f"/{robot}/lifecycle_manager_{group}/manage_nodes") < 1:
        return False
    for name in GROUPS[group]:
        for service in ("change_state", "get_state"):
            path = f"/{robot}/{name}/{service}"
            if node.count_services(path) < 1 or node.count_clients(path) < 1:
                return False
    return True
```

- This is part of `35_two_pinkys/start_nav2.py`. Autostart is turned off, and this script sends the startup instead.
- For each service it counts whether **1 server (the node) and 1 client (the manager)** are visible. If both are visible, they are connected to each other.
- It does not wait for a fixed time, only until the connection is actually visible.

### Checking after sending as well

```python
call(node, manage, ManageLifecycleNodes.Request(command=STARTUP))
answer = call(node, is_active, Trigger.Request())
if answer is not None and answer.success:
    return True
call(node, manage, ManageLifecycleNodes.Request(command=RESET))    # if not, reset and retry (up to 3 times)
```

- The `is_active` service of the manager answers "are all the managed nodes active".
- If they are not active, it resets and starts again. The launch file starts RViz2 after this script ends.

### Results measured on the lesson PC

| How the startup is sent | Trials | Both robots ready | Time until ready |
|---|---|---|---|
| As soon as started (default autostart) | 4 | 0 | — |
| After a fixed time (8 s · 15 s) | 10 | 10 | 31 to 34 s |
| **After checking the connection** (this lesson) | 7 | 7 | 12 s |

- With the connection check, all 7 trials became active on the first attempt. The retry path was never used.
- The time spent waiting for the connection was 0.4 to 1.8 seconds. So there was no need to wait 8 seconds.

## 5. Running Nav2

### Terminal 2: two sets of Nav2 + two RViz2 windows

```bash
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/setup.bash
ros2 launch ~/nvidia-dli-lecture/35_two_pinkys/two_pinky_nav2.launch.py
```

- Run it while the simulator of terminal 1 is running.

### Checking readiness: Managed nodes are active four times

```text
[pinky1.lifecycle_manager_localization]: Managed nodes are active
[pinky1.lifecycle_manager_navigation]: Managed nodes are active
[pinky2.lifecycle_manager_localization]: Managed nodes are active
[pinky2.lifecycle_manager_navigation]: Managed nodes are active
```

- Two robots × (localization · navigation) = four times. On the lesson PC the fourth appeared about 12 seconds after launch.
- Then `Nav2 is ready` appears and two RViz2 windows open. If `Nav2 startup failed` appears, stop with Ctrl+C and run again.

### Two RViz2 windows

- Each window is the world of one robot. In this picture the left is pinky1 and the right is pinky2. The order in which the windows open can change, so tell them apart by the position of the robot on the map.
- Navigation · Localization must be `active` in both windows.
- Why the windows are separate: one RViz2 reads only one `/tf`. tf was separated per robot, so there is also one window per robot.

## 6. Sending Goals at the Same Time

### Terminal 3: sending each to the other's place

```bash
source /opt/ros/jazzy/setup.bash
ros2 action send_goal /pinky1/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: -2.1}, orientation: {w: 1.0}}}}" &
ros2 action send_goal /pinky2/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

- The namespace is also added to the action name: `/pinky1/navigate_to_pose`.
- The `&` at the end of the first command sends the two commands at the same time. pinky1 goes to the place of pinky2, and pinky2 goes to the place of pinky1.
- To do it in RViz2, click with `Nav2 Goal` in each window. Only the robot of that window moves.

### Result

```text
Goal finished with status: SUCCEEDED
Goal finished with status: SUCCEEDED
```

| | Time taken (four runs) | Distance between the arrival position and the goal |
|---|---|---|
| pinky1 | 21 · 22 · 23 · 24 s (16 s in the video) | 2 cm |
| pinky2 | 25 · 27 · 30 · 33 s (22 s in the video) | 4 cm |

- Both robots arrived in all four runs, and again in the run recorded for the video (December 2, 2026). The distance is from the positions printed in terminal 1 in that run, and the goal tolerance is 8 cm.

### In motion

### The moment they pass each other at the intersection

- Both robots chose the middle road, the shortest way. In the 5-second records, they were about 24 cm apart at the closest.
- They did not collide because each one was caught by the other's lidar. They did not coordinate their paths.

### Seeing each other as an obstacle

- In the middle picture (RViz2 of pinky1), the path at the top right goes around a round blob. It is pinky2, which was standing there at the start.
- It is an object that is not on the map, so the costmap of pinky1 draws the pinky2 seen by the lidar as "an obstacle that just appeared".
- What was checked in the picture is the window of pinky1. The pinky2 side was not zoomed in separately.

### Arrival

## 7. Where the Official Launch Files Could Not Be Used As They Are

### Three things that change when a namespace is given

| With one robot (Lesson 18) | What happened with two robots | How this lesson handles it |
|---|---|---|
| One line of `bringup_launch.xml` | With `namespace` given, it stops while trying to load the nodes into `/nav2_container` | Call `localization_launch.xml` · `navigation_launch.xml` directly and start the nodes separately |
| The settings file is given as it is | `/pinky1/amcl` cannot read the settings | One level with the robot name at the top of the settings |
| `initial_pose: [0, 0, 0]` | This format is ignored and it always becomes (0, 0). pinky2 knows its position wrongly | Use the `{x, y, z, yaw}` format |

- With one robot the initial pose was (0, 0) anyway, so this problem did not show.
- The launch files and the setting values themselves are those of the Pinky Pro [official repository](https://github.com/pinklab-art/pinky_pro).

### A caution when calling a launch file twice

```python
ld.add_action(GroupAction([IncludeLaunchDescription(
    AnyLaunchDescriptionSource(os.path.join(NAVIGATION, "localization_launch.xml")),
    launch_arguments={**common, "map": LaunchConfiguration("map"), "lifecycle_nodes": LOCAL_NODES}.items())]))
```

- Without wrapping in `GroupAction`, the arguments given earlier remain for the next one.
- At first the node list for navigation was passed to the manager of the localization side, which tried to activate the wrong nodes and failed.

## 8. Things to Try

### Change it yourself

- Click different goals for the two robots, one after the other, with `Nav2 Goal` in RViz2.
- Leave one robot standing in the middle of a narrow road and send the other robot beyond it. See whether it goes around or stops.
- Add `("pinky3", 0.0, -1.05, 0.0)` to the `ROBOTS` table (in both files) to make three robots.
- View `/pinky1/camera/image_raw` and `/pinky2/camera/image_raw` side by side with `rqt_image_view`.

## 9. Summary

### What to remember

- To use several copies of the same robot, the topic · tf · action names must be separated per robot. The way to do it is the namespace.
- On the Isaac Sim side it is the **Node Namespace** field of the ROS 2 nodes, and on the ROS 2 side it is the `namespace` given when starting the nodes.
- One set of Nav2 is started per robot. What differs per robot in the settings is the lidar topic and the initial pose.
- With many nodes, "check that they are ready to receive, then send" is faster and more reliable than "wait a while, then send".
- The two robots only see each other with the lidar and avoid each other; they do not coordinate their paths.

### Limits

- Only two robots and one route (swapping places) were checked. Meeting head-on in a narrow road was not tested.
- The cause of the Nav2 startup failure was narrowed down only as far as "sending the startup request as soon as started". The connection check is the result of 7 trials on a single lesson PC.
- Three or more robots were not tried.
