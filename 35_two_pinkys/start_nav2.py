"""Lesson 35: sends the startup only after checking that Nav2 is "ready to receive", then checks again that it really became active.

    python3 start_nav2.py pinky1 pinky2          # two_pinky_nav2.launch.py runs this for you

For each robot and each group (localization · navigation)
    1. Wait       until the services between the manager (lifecycle_manager) and each node are connected
                  = until the change_state service of the node shows 1 server (the node) and 1 client (the manager)
    2. Start      send STARTUP to manage_nodes of the manager
    3. Check      ask is_active of the manager. If not, RESET and repeat from 2 (up to 3 times)
"""
import sys
import time

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes
from std_srvs.srv import Trigger

GROUPS = {"localization": ["map_server", "amcl"],
          "navigation": ["controller_server", "planner_server", "behavior_server", "bt_navigator", "waypoint_follower",
                         "velocity_smoother"]}
STARTUP, RESET = 0, 3            # command values of ManageLifecycleNodes
WAIT_LIMIT = 60.0                # maximum time to wait for the connection [s]
CALL_LIMIT = 60.0                # maximum time to wait for a service response [s]


def connected(node, robot, group):
    """Are the manager and all nodes of this group connected to each other (counted in the ROS 2 graph)."""
    if node.count_services(f"/{robot}/lifecycle_manager_{group}/manage_nodes") < 1:
        return False
    for name in GROUPS[group]:
        for service in ("change_state", "get_state"):
            path = f"/{robot}/{name}/{service}"
            if node.count_services(path) < 1 or node.count_clients(path) < 1:
                return False
    return True


def wait_connected(node, robot, group):
    """Waits until the connection is seen 3 times in a row (0.6 s). Returns the time taken (None on failure)."""
    start, streak = time.time(), 0
    while time.time() - start < WAIT_LIMIT:
        rclpy.spin_once(node, timeout_sec=0.2)
        streak = streak + 1 if connected(node, robot, group) else 0
        if streak >= 3:
            return time.time() - start
        time.sleep(0.2)
    return None


def call(node, client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=CALL_LIMIT)
    return future.result() if future.done() else None


def start(node, robot, group):
    """Activates one group. Returns True on success."""
    waited = wait_connected(node, robot, group)
    if waited is None:
        print(f"[{robot} {group}] gave up waiting for the connection ({WAIT_LIMIT:.0f} s)", flush=True)
        return False
    manage = node.create_client(ManageLifecycleNodes, f"/{robot}/lifecycle_manager_{group}/manage_nodes")
    is_active = node.create_client(Trigger, f"/{robot}/lifecycle_manager_{group}/is_active")
    manage.wait_for_service(timeout_sec=WAIT_LIMIT)
    is_active.wait_for_service(timeout_sec=WAIT_LIMIT)
    for attempt in (1, 2, 3):
        call(node, manage, ManageLifecycleNodes.Request(command=STARTUP))
        answer = call(node, is_active, Trigger.Request())
        if answer is not None and answer.success:
            print(f"[{robot} {group}] ready (waited {waited:.1f} s for the connection, attempt {attempt})", flush=True)
            return True
        print(f"[{robot} {group}] attempt {attempt} failed → reset and retry", flush=True)
        call(node, manage, ManageLifecycleNodes.Request(command=RESET))
        time.sleep(1.0)
    return False


def main():
    robots = sys.argv[1:]
    rclpy.init()
    node = rclpy.create_node("start_nav2")
    ok = all([start(node, robot, group) for robot in robots for group in ("localization", "navigation")])
    print("Nav2 is ready" if ok else "Nav2 startup failed: stop the launch and try again", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
