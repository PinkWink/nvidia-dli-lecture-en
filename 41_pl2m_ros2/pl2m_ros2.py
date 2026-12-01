"""Lesson 41: Connects PL-2M to ROS 2. Joint commands come from ROS 2; gravity compensation runs inside the simulator.

    source /opt/ros/jazzy/setup.bash                                  # before Isaac Sim
    ~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py                    # compensate both arms
    ~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py --compensate left  # compensate the left arm only (compare with the right)
    ~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py --compensate none  # no compensation
    ~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py --direct           # for comparison: apply received targets as is, without interpolation
    ~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py --wire-effort      # wrong wiring: connecting the effort field too erases the compensation
    ~/isaacsim/python.sh 41_pl2m_ros2/pl2m_ros2.py --booth --gui      # inside the Lesson 38 booth, with a window

Topics
    In    /joint_command (sensor_msgs/JointState, position only)   /cmd_vel (geometry_msgs/Twist)
    Out   /joint_states   /odom   /tf (odom → base_footprint)   /clock

Division of roles (same as the original MuJoCo simulator)
    ROS 2 side (MoveIt, trajectory server)   Where to go: sends joint target positions at a fixed interval (the sender picks the interval)
    Simulator side (the robot)               Interpolates between received targets at its own rate (physics step) (JointCommandInterpolator)
                                             How to hold: position drive + gravity compensation torque (GravityCompensation from Lesson 40)
"""
import argparse
import collections
import json
import os
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
JOINT_GRAPH, DRIVE_GRAPH, STATE_GRAPH = "/Graphs/ros2_joints", "/Graphs/ros2_cmd_vel", "/Graphs/ros2_state"

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--compensate", choices=["both", "left", "none"], default="both", help="arm(s) that get gravity compensation")
    parser.add_argument("--direct", action="store_true", help="feed received targets straight into the Articulation Controller without interpolation (for comparison)")
    parser.add_argument("--wire-effort", action="store_true", help="also wire the effort field of /joint_command to the controller (demo of the wrong wiring; runs as --direct)")
    parser.add_argument("--booth", action="store_true", help="inside the Lesson 38 booth")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--seconds", type=float, help="run only this long, then exit (otherwise until Ctrl+C or the window is closed)")
    parser.add_argument("--log", metavar="JSON", help="record the arm joints' target, angle and torque every physics step and save them to this file")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

import numpy as np
import omni.graph.core as og
import omni.physics.tensors
import omni.physx
from isaacsim.core.utils.extensions import enable_extension

sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "37_pl2m_import"))
sys.path.insert(0, os.path.join(REPO, "39_pl2m_drive"))
sys.path.insert(0, os.path.join(REPO, "40_pl2m_gravity"))
from common.sim import Sim, new_scene, set_pose, set_view
from import_pl2m import DEFAULT_URDF, find_urdf, import_pl2m
from pl2m_drive import ARM_JOINTS, MAX_ANGULAR, MAX_LINEAR, MIRROR, WHEEL_DISTANCE, WHEEL_JOINTS, WHEEL_RADIUS
from pl2m_gravity import LEFT_ARM, RIGHT_ARM, ROOT, GravityCompensation, prepare_pl2m


def add_joint_command(direct=False, wire_effort=False):
    """Graph that receives /joint_command (JointState).

    Default: receive only. JointCommandInterpolator interpolates the received targets every physics step and applies them to the joints.
    direct: wire straight into the Articulation Controller. The target jumps to the new value in the frame the message arrives (for comparison).
    """
    keys = og.Controller.Keys
    nodes = [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
             ("Context", "isaacsim.ros2.bridge.ROS2Context"),
             ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState")]
    values = [("SubscribeJointState.inputs:topicName", "joint_command")]
    connects = [("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
                ("Context.outputs:context", "SubscribeJointState.inputs:context")]
    if direct or wire_effort:
        nodes += [("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController")]
        values += [("ArticulationController.inputs:targetPrim", ROOT)]
        connects += [("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                     ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
                     ("SubscribeJointState.outputs:positionCommand", "ArticulationController.inputs:positionCommand")]
    else:
        values += [("SubscribeJointState.inputs:queueSize", 1)]     # even if several arrive in one frame, keep only the newest
    if wire_effort:      # wired like this, the message's effort goes in as joint force and overwrites the force added for gravity compensation
        connects += [("SubscribeJointState.outputs:effortCommand", "ArticulationController.inputs:effortCommand")]
    og.Controller.edit({"graph_path": JOINT_GRAPH, "evaluator_name": "execution"},
                       {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connects})


class JointCommandInterpolator:
    """Connects the received targets every physics step and applies them as joint position targets. Create it after Play.

    The sender sends at its own interval (e.g. 50 Hz) and the simulator runs at its own rate (60 Hz). Applying received values as is
    makes the target change unevenly, so the receiving side interpolates, as a real controller does.
      - Store (time, value) for each message
      - Advance a slightly later "playback time" by one step per step, and take the value at that time on the line between two points
    The lag (delay) is the larger of 0.1 s and 2 × the send interval + 2 steps.
    If messages are late and there is nothing left to play, it stops there and continues from that spot when they resume (no skipping).
    """

    DELAY = 0.1                                # default delay [s]: motion stays even when messages come this late

    def __init__(self, sim):
        self.sim = sim
        self.physics = omni.physics.tensors.create_simulation_view("numpy")
        self.robot = self.physics.create_articulation_view(ROOT)
        self.names = list(self.robot.shared_metatype.dof_names)
        self.points = {}                       # joint name → recently received (time, value) points
        self.period, self.delay = 0.02, self.DELAY     # estimate of the send interval [s], delay in use [s]
        self.play = None                       # playback time [s]
        self.last, self.newest, self.received, self.stalled = None, 0.0, 0, 0
        node = JOINT_GRAPH + "/SubscribeJointState"
        self._names = og.Controller.attribute("outputs:jointNames", node)
        self._positions = og.Controller.attribute("outputs:positionCommand", node)
        self._stamp = og.Controller.attribute("outputs:timeStamp", node)
        self._clock = og.Controller.attribute("outputs:simulationTime", STATE_GRAPH + "/SimTime")
        self._every = np.arange(self.robot.count)
        self._sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_step)

    def _receive(self, now, dt):
        """If a new message has arrived, store its (time, value)."""
        positions, stamp = self._positions.get(), float(self._stamp.get())
        if positions is None or len(positions) == 0:
            return
        key = (stamp, tuple(float(value) for value in positions))
        if key == self.last:
            return
        self.last, self.received = key, self.received + 1
        when = stamp if stamp > 0.0 else now                       # if the sender wrote no stamp, use the time of arrival
        gap = when - self.newest
        fresh = self.play is None or gap >= 0.3                    # first message, or resumed after a break
        if 0.0 < gap < 0.3:                                        # arriving continuously: estimate the send interval
            self.period += 0.1 * (gap - self.period)
            self.delay = max(self.DELAY, 2.0 * self.period + 2.0 * dt)
        if fresh:
            self.play = when - self.delay                          # go from the current target to the first target over delay
        targets = self.robot.get_dof_position_targets()[0]
        for name, value in zip(self._names.get(), key[1]):
            points = self.points.setdefault(str(name), collections.deque(maxlen=64))
            if fresh or not points:
                points.clear()
                points.append((self.play, float(targets[self.names.index(str(name))])))
            if when > points[-1][0]:
                points.append((when, value))
            else:
                points[-1] = (points[-1][0], value)                # another target with the same stamp: just replace the value
        self.newest = max(self.newest, when)

    def _on_step(self, dt):
        now = float(self._clock.get())
        self._receive(now, dt)
        if self.play is None:
            return
        behind = (now - self.delay) - self.play                    # if playback is behind, catch up 5 % faster
        step = min(self.play + dt * (1.05 if behind > dt else 1.0), now - self.delay, self.newest)
        if step <= self.play and self.play < self.newest:
            self.stalled += 1
        self.play = max(step, self.play)
        targets = self.robot.get_dof_position_targets().copy()
        for name, points in self.points.items():
            value = points[-1][1]                                  # everything received has been played: hold the last value
            for (t0, v0), (t1, v1) in zip(points, list(points)[1:]):
                if self.play < t1:
                    value = v0 if self.play <= t0 else v0 + (v1 - v0) * (self.play - t0) / (t1 - t0)
                    break
            targets[0, self.names.index(name)] = value
        self.robot.set_dof_position_targets(targets, self._every)

    def stop(self):
        self._sub = None


def add_cmd_vel():
    """/cmd_vel (Twist) → Differential Controller → wheel joint velocities. Same graph as in Lesson 14."""
    keys = og.Controller.Keys
    og.Controller.edit({"graph_path": DRIVE_GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("SubscribeTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
                            ("BreakLinear", "omni.graph.nodes.BreakVector3"),
                            ("BreakAngular", "omni.graph.nodes.BreakVector3"),
                            ("DifferentialController", "isaacsim.robot.wheeled_robots.DifferentialController"),
                            ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController")],
        keys.SET_VALUES: [("SubscribeTwist.inputs:topicName", "cmd_vel"),
                          ("DifferentialController.inputs:wheelRadius", WHEEL_RADIUS),
                          ("DifferentialController.inputs:wheelDistance", WHEEL_DISTANCE),
                          ("DifferentialController.inputs:maxLinearSpeed", MAX_LINEAR),
                          ("DifferentialController.inputs:maxAngularSpeed", MAX_ANGULAR),
                          ("ArticulationController.inputs:targetPrim", ROOT),
                          ("ArticulationController.inputs:jointNames", WHEEL_JOINTS)],
        keys.CONNECT: [("OnPlaybackTick.outputs:tick", "SubscribeTwist.inputs:execIn"),
                       ("OnPlaybackTick.outputs:tick", "DifferentialController.inputs:execIn"),
                       ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                       ("Context.outputs:context", "SubscribeTwist.inputs:context"),
                       ("SubscribeTwist.outputs:linearVelocity", "BreakLinear.inputs:tuple"),
                       ("SubscribeTwist.outputs:angularVelocity", "BreakAngular.inputs:tuple"),
                       ("BreakLinear.outputs:x", "DifferentialController.inputs:linearVelocity"),
                       ("BreakAngular.outputs:z", "DifferentialController.inputs:angularVelocity"),
                       ("DifferentialController.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand")]})


def add_state_publishers():
    """Publishes /clock, /joint_states, /odom and /tf (odom → base_footprint)."""
    keys = og.Controller.Keys
    stamped = ["PublishClock", "PublishJointState", "PublishOdometry", "PublishOdomTF"]
    og.Controller.edit({"graph_path": STATE_GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                            ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                            ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                            ("ComputeOdometry", "isaacsim.core.nodes.IsaacComputeOdometry"),
                            ("PublishOdometry", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                            ("PublishOdomTF", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree")],
        keys.SET_VALUES: [("PublishJointState.inputs:targetPrim", ROOT), ("PublishJointState.inputs:topicName", "joint_states"),
                          ("ComputeOdometry.inputs:chassisPrim", ROOT),
                          ("PublishOdometry.inputs:topicName", "odom"), ("PublishOdometry.inputs:odomFrameId", "odom"),
                          ("PublishOdometry.inputs:chassisFrameId", "base_footprint"),
                          ("PublishOdomTF.inputs:parentFrameId", "odom"), ("PublishOdomTF.inputs:childFrameId", "base_footprint")],
        keys.CONNECT: [("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                       ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
                       ("OnPlaybackTick.outputs:tick", "ComputeOdometry.inputs:execIn"),
                       ("ComputeOdometry.outputs:execOut", "PublishOdometry.inputs:execIn"),
                       ("ComputeOdometry.outputs:execOut", "PublishOdomTF.inputs:execIn"),
                       ("ComputeOdometry.outputs:position", "PublishOdometry.inputs:position"),
                       ("ComputeOdometry.outputs:orientation", "PublishOdometry.inputs:orientation"),
                       ("ComputeOdometry.outputs:linearVelocity", "PublishOdometry.inputs:linearVelocity"),
                       ("ComputeOdometry.outputs:angularVelocity", "PublishOdometry.inputs:angularVelocity"),
                       ("ComputeOdometry.outputs:position", "PublishOdomTF.inputs:translation"),
                       ("ComputeOdometry.outputs:orientation", "PublishOdomTF.inputs:rotation")]
        + [("Context.outputs:context", f"{node}.inputs:context") for node in stamped]
        + [("SimTime.outputs:simulationTime", f"{node}.inputs:timeStamp") for node in stamped]})


def add_ros2(direct=False, wire_effort=False):
    """Creates the three ROS 2 graphs. Call enable_ros2() first, before building the scene."""
    add_joint_command(direct, wire_effort)
    add_cmd_vel()
    add_state_publishers()


def enable_ros2(app):
    enable_extension("isaacsim.ros2.bridge")
    enable_extension("isaacsim.robot.wheeled_robots")
    app.update()                                         # create the graphs only after the extensions have fully loaded (otherwise it crashed at Play)


if __name__ == "__main__":
    enable_ros2(app)
    stage = new_scene()
    start = (0.0, 0.0, 0.002)                            # almost touching the ground (same as spawn in the original config). Dropping from higher offsets the z of /odom by that much
    if args.booth:
        sys.path.insert(0, os.path.join(REPO, "38_pl2m_booth"))
        import make_booth
        mjcf = make_booth.read_mjcf(make_booth.build_mjcf())
        make_booth.add_booth(stage, mjcf)
        make_booth.add_lights(stage, mjcf)
        make_booth.add_cups(stage)
        start = (make_booth.SPAWN[0], make_booth.SPAWN[1], 0.002)
    robot = import_pl2m(stage, find_urdf(DEFAULT_URDF))
    set_pose(robot, translate=start)
    prepare_pl2m(stage)                                  # turn on gravity for the arm links (Lesson 40)
    direct = args.direct or args.wire_effort
    add_ros2(direct, args.wire_effort)
    if args.gui and args.booth:                          # in the booth, view from the same spot as Lesson 39 (human figures block the front)
        set_view(eye=(start[0] - 2.4, start[1] - 2.6, 2.2), target=(start[0] + 0.4, start[1], 0.6))
    elif args.gui:
        set_view(eye=(start[0] + 2.3, start[1] - 1.7, 1.25), target=(start[0] + 0.15, start[1], 0.72))
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    joints = {"both": ARM_JOINTS, "left": LEFT_ARM, "none": []}[args.compensate]
    compensation = GravityCompensation(joints=joints)    # compensation runs inside the simulator. ROS 2 sends positions only
    interpolator = None if direct else JointCommandInterpolator(sim)   # interpolate between received targets every physics step
    log, mirror, clock = [], np.array(MIRROR, dtype=float), sim.time
    if args.log:
        def record(dt):                                  # right arm values get their sign matched to the left arm
            log.append((sim.time - clock, compensation.state(LEFT_ARM), [value * mirror for value in compensation.state(RIGHT_ARM)]))
        record_sub = omni.physx.get_physx_interface().subscribe_physics_step_events(record)
    print(f"Ready: gravity compensation = {args.compensate}, targets = {'applied as is' if direct else 'interpolated'}"
          + (", effort field wired" if args.wire_effort else "") + ". Press Ctrl+C to quit", flush=True)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))     # Ctrl+C: do not die right away; save the log, then exit
    while app.is_running() and not stop and (not args.seconds or sim.time - clock < args.seconds):
        app.update()
    if args.log:
        record_sub = None
        pack = lambda side: {key: [[round(float(v), 4) for v in row[side][i]] for row in log] for i, key in enumerate(("target", "angle", "total", "added"))}
        with open(args.log, "w") as file:
            json.dump({"time": [round(row[0], 4) for row in log], "left": pack(1), "right": pack(2)}, file)
        print("Saved:", args.log, flush=True)
    if interpolator:
        print(f"Messages received: {interpolator.received}, estimated send interval {interpolator.period * 1000:.1f} ms, delay {interpolator.delay * 1000:.0f} ms, "
              f"steps stalled with nothing left to play: {interpolator.stalled}", flush=True)
        interpolator.stop()
    compensation.stop()
    sim.stop()
    app.close()
