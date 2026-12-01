#!/usr/bin/env python3
"""Lesson 41: Trajectory server. Receives the trajectories (actions) MoveIt sends and publishes joint target positions to /joint_command at a fixed interval.

    source /opt/ros/jazzy/setup.bash
    python3 41_pl2m_ros2/trajectory_server.py              # send at 50 Hz
    python3 41_pl2m_ros2/trajectory_server.py --rate 20    # at another interval
    python3 41_pl2m_ros2/trajectory_server.py --sync       # for comparison: send one each time /joint_states arrives

Actions (same names as the original MuJoCo simulator provides. The MoveIt config moveit_controllers.yaml looks for these names)
    /left_joint_trajectory_controller/follow_joint_trajectory     control_msgs/action/FollowJointTrajectory
    /right_joint_trajectory_controller/follow_joint_trajectory
    /left_gripper_controller/gripper_cmd                          control_msgs/action/GripperCommand
    /right_gripper_controller/gripper_cmd

This node sends positions only. The send interval is set here and is not matched to the simulator's rate.
Connecting the received targets (interpolation) and the torque that holds the arm's weight (gravity compensation) are done by the simulator.
header.stamp of each message holds "which time of the trajectory this target belongs to". The receiver interpolates with it.
"""
import math
import sys
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

GOAL_TOLERANCE = 0.035      # success if within this of the goal when the trajectory ends [rad] (arm.goal_tolerance in the original config)
GOAL_TIME = 3.0             # failure if not within tolerance this long after the trajectory ends [s] (arm.goal_time_tolerance in the original config)
GRIP_TOLERANCE = 0.002      # the gripper has arrived if within this of the goal [m]
GRIP_OPEN = 0.044           # limit of how far one finger opens [m]
GRIP_SPEED = 0.03           # speed of one finger [m/s]. The target is moved at this speed, not changed all at once


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


class Trajectory:
    """Connects the trajectory points. Cubic curve if the points have velocities, straight line if not (same method as the original trajectory.py)."""

    def __init__(self, trajectory, current):
        self.times = np.array([seconds(point.time_from_start) for point in trajectory.points])
        self.positions = np.array([point.positions for point in trajectory.points])
        velocities = [point.velocities for point in trajectory.points]
        self.velocities = np.array(velocities) if all(len(v) == len(current) for v in velocities) else None
        if self.times[0] > 0:                                  # if the first point is not at 0 s, start from the current pose
            self.times = np.r_[0.0, self.times]
            self.positions = np.vstack([current, self.positions])
            if self.velocities is not None:
                self.velocities = np.vstack([np.zeros(len(current)), self.velocities])

    def sample(self, t):
        if t <= self.times[0]:
            return self.positions[0].copy()
        if t >= self.times[-1]:
            return self.positions[-1].copy()
        i = int(np.searchsorted(self.times, t, side="right")) - 1
        dt = self.times[i + 1] - self.times[i]
        u = (t - self.times[i]) / dt
        a, b = self.positions[i], self.positions[i + 1]
        if self.velocities is None:
            return a + (b - a) * u
        va, vb = self.velocities[i], self.velocities[i + 1]
        return ((2 * u**3 - 3 * u**2 + 1) * a + (u**3 - 2 * u**2 + u) * dt * va
                + (-2 * u**3 + 3 * u**2) * b + (u**3 - u**2) * dt * vb)


class TrajectoryServer(Node):
    def __init__(self, rate=50.0):
        super().__init__("pl2m_trajectory_server", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.lock = threading.Lock()
        self.measured, self.effort = {}, {}        # current position and effort read from /joint_states
        self.targets = {}                          # target positions to send (only joints commanded at least once)
        self.active = {}                           # running trajectories: controller name → state
        self.stamp = 0.0                           # stamp of the last /joint_states (simulation time)
        self.rate = rate                           # 0 means send each time /joint_states arrives
        group = ReentrantCallbackGroup()
        self.command = self.create_publisher(JointState, "/joint_command", 10)
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10, callback_group=group)
        if rate:                                   # send at a fixed interval. Not matched to the simulator's rate
            threading.Thread(target=self.wall_loop, args=(1.0 / rate,), daemon=True).start()
        self.servers = []
        for side in ("left", "right"):
            arm = [f"openarm_{side}_joint{i}" for i in range(1, 8)]
            finger = f"openarm_{side}_finger_joint1"
            self.servers.append(ActionServer(
                self, FollowJointTrajectory, f"/{side}_joint_trajectory_controller/follow_joint_trajectory",
                execute_callback=lambda handle, key=side + "_arm": self.run_trajectory(handle, key),
                goal_callback=lambda request, names=arm, key=side + "_arm": self.check_trajectory(request, names, key),
                cancel_callback=lambda handle: CancelResponse.ACCEPT, callback_group=group))
            self.servers.append(ActionServer(
                self, GripperCommand, f"/{side}_gripper_controller/gripper_cmd",
                execute_callback=lambda handle, name=finger, key=side + "_gripper": self.run_gripper(handle, name, key),
                goal_callback=lambda request, key=side + "_gripper": self.check_gripper(request, key),
                cancel_callback=lambda handle: CancelResponse.ACCEPT, callback_group=group))
        self.busy = set()
        self.get_logger().info("Trajectory server ready: 2 arms, 2 grippers" + (f" (sending at {rate:g} Hz)" if rate else " (sending in step with /joint_states)"))

    def on_joint_states(self, msg):
        with self.lock:
            self.measured.update(zip(msg.name, msg.position))
            self.effort.update(zip(msg.name, msg.effort))
            self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.rate:
            self.step()                            # --sync: send the target once each time the simulator advances one step

    def wall_loop(self, period):
        """Calls step every period. Fixes the next due time and sleeps until then, so it does not drift."""
        due = time.perf_counter()
        while rclpy.ok():
            self.step()
            due += period
            time.sleep(max(0.0, due - time.perf_counter()))

    def step(self):
        """For each running trajectory, computes the target at the current time and sends them all in one message. If the two arms sent separately, one could be lost."""
        with self.lock:
            now = self.stamp
            for state in self.active.values():
                self.advance(state, now)
            if not self.targets:
                return
            msg = JointState()
            msg.header.stamp.sec, msg.header.stamp.nanosec = int(now), int((now % 1.0) * 1e9)   # time of this target (simulation time)
            msg.name = list(self.targets)
            msg.position = [float(value) for value in self.targets.values()]
        self.command.publish(msg)                  # velocity and effort are left empty. Position only

    def advance(self, state, now):
        """Advances one trajectory to the current time (called with the lock held)."""
        if state["start"] is None:
            state["start"] = now
        trajectory, order, handle = state["trajectory"], state["order"], state["handle"]
        t = now - state["start"]
        desired = trajectory.sample(t)
        self.targets.update(zip(order, desired))
        actual = np.array([self.measured[name] for name in order])
        if t - state["feedback_at"] >= 0.05:
            feedback = FollowJointTrajectory.Feedback()
            feedback.header.stamp = self.get_clock().now().to_msg()
            feedback.joint_names = order
            feedback.desired = JointTrajectoryPoint(positions=desired.tolist())
            feedback.actual = JointTrajectoryPoint(positions=actual.tolist())
            feedback.error = JointTrajectoryPoint(positions=(desired - actual).tolist())
            handle.publish_feedback(feedback)
            state["feedback_at"] = t
        if t >= trajectory.times[-1] and not state["done"].is_set():
            error = np.abs(actual - trajectory.positions[-1])
            if all(error[i] <= state["tolerance"].get(name, GOAL_TOLERANCE) for i, name in enumerate(order)):
                state["outcome"] = ("succeed", "")
                state["done"].set()
            elif t > trajectory.times[-1] + state["timeout"]:
                state["outcome"] = ("abort", f"Did not reach the goal: largest error {math.degrees(error.max()):.2f}°")
                state["done"].set()

    # Arms: FollowJointTrajectory
    def check_trajectory(self, request, names, key):
        trajectory = request.trajectory
        problem = None
        if key in self.busy:
            problem = "the previous trajectory has not finished yet"
        elif sorted(trajectory.joint_names) != sorted(names):
            problem = "joint names differ from this controller's"
        elif not trajectory.points or any(len(point.positions) != len(names) for point in trajectory.points):
            problem = "no points, or wrong number of positions"
        elif any(name not in self.measured for name in names):
            problem = "/joint_states not received yet"
        else:
            times = [seconds(point.time_from_start) for point in trajectory.points]
            if any(b <= a for a, b in zip(times, times[1:])) or times[0] < 0:
                problem = "point times are not in increasing order"
        if problem:
            self.get_logger().warning(f"{key}: trajectory rejected — {problem}")
            return GoalResponse.REJECT
        self.busy.add(key)
        return GoalResponse.ACCEPT

    def run_trajectory(self, handle, key):
        request, result = handle.request, FollowJointTrajectory.Result()
        order = list(request.trajectory.joint_names)
        with self.lock:
            current = np.array([self.measured[name] for name in order])
            state = {"trajectory": Trajectory(request.trajectory, current), "order": order, "handle": handle, "start": None,
                     "feedback_at": -1.0, "done": threading.Event(), "outcome": None,
                     "tolerance": {t.name: t.position for t in request.goal_tolerance if t.position > 0},
                     "timeout": seconds(request.goal_time_tolerance) or GOAL_TIME}
            self.active[key] = state
        try:
            while rclpy.ok() and not state["done"].wait(0.02):
                if handle.is_cancel_requested:
                    handle.canceled()
                    return result
            outcome, text = state["outcome"] or ("abort", "server shut down")
            if outcome == "succeed":
                result.error_code = result.SUCCESSFUL
                handle.succeed()
            else:
                result.error_code = result.GOAL_TOLERANCE_VIOLATED
                result.error_string = text
                handle.abort()
            return result
        finally:
            with self.lock:
                self.active.pop(key, None)
            self.busy.discard(key)

    # Grippers: GripperCommand
    def check_gripper(self, request, key):
        position = request.command.position
        if key in self.busy or not math.isfinite(position) or not 0.0 <= position <= GRIP_OPEN:
            self.get_logger().warning(f"{key}: command rejected (must be between 0 and {GRIP_OPEN} m)")
            return GoalResponse.REJECT
        self.busy.add(key)
        return GoalResponse.ACCEPT

    def run_gripper(self, handle, name, key):
        goal, result = handle.request.command.position, GripperCommand.Result()
        with self.lock:
            target = float(self.targets.get(name, self.measured[name]))      # start from the current target
            start = moved_at = stepped_at = self.stamp
        last = None
        try:
            while rclpy.ok():
                with self.lock:
                    position, now = float(self.measured[name]), self.stamp
                    result.effort = float(self.effort.get(name, 0.0))
                    step = GRIP_SPEED * max(0.0, now - stepped_at)                # move the target at the set speed
                    target += max(-step, min(step, goal - target))
                    self.targets[name], stepped_at = target, now
                if last is None or abs(position - last) > 0.0001:
                    moved_at, last = now, position
                result.position = position
                result.reached_goal = abs(position - goal) < GRIP_TOLERANCE
                result.stalled = now - moved_at > 1.0 and not result.reached_goal      # holding an object and cannot close further
                if handle.is_cancel_requested:
                    handle.canceled()
                    return result
                if result.reached_goal or result.stalled:
                    handle.succeed()
                    return result
                if now - start > 8.0:
                    handle.abort()
                    return result
                time.sleep(0.02)
            handle.abort()
            return result
        finally:
            self.busy.discard(key)


def main():
    rclpy.init()
    rate = float(sys.argv[sys.argv.index("--rate") + 1]) if "--rate" in sys.argv else 50.0
    node = TrajectoryServer(rate=0.0 if "--sync" in sys.argv else rate)
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                              # ignore errors raised while shutting down on Ctrl+C
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()
