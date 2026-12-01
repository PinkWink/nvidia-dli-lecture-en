"""Lesson 35: puts two Pinky Pros in Pink City and gives each robot a ROS 2 namespace.

    source /opt/ros/jazzy/setup.bash
    ~/isaacsim/python.sh 35_two_pinkys/two_pinkys.py --gui          # view in a window (finish with Ctrl+C or by closing the window)
    ~/isaacsim/python.sh 35_two_pinkys/two_pinkys.py                # without a window
    ~/isaacsim/python.sh 35_two_pinkys/two_pinkys.py --no-namespace # leave the names off on purpose (both robots use the same topics)
    ~/isaacsim/python.sh 35_two_pinkys/two_pinkys.py --no-camera    # lighter, without the camera topics

Topics created for each robot (example for pinky1. pinky2 is the same)
    Subscribe  /pinky1/cmd_vel
    Publish    /pinky1/odom · /pinky1/tf · /pinky1/joint_states · /pinky1/scan · /pinky1/imu · /pinky1/camera/image_raw
    Shared     /clock  (there is one clock)

How it is built: the functions of Lessons 11 · 12 · 14 are called twice, with only the "Prim path of the robot" and the "namespace" different.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
for folder in ("", "11_pinky_import", "12_pinky_sensors", "14_pinky_ros2", "16_pink_city"):
    sys.path.insert(0, os.path.join(REPO, folder))

# Name = namespace, start position in city coordinates (x, y) [m] and heading [deg]
ROBOTS = [("pinky1", -1.05, -0.5, 90.0),     # same place as Lessons 16 to 18: on the left road, facing up (+Y)
          ("pinky2", 1.05, 0.5, -90.0)]      # opposite side: on the right road, facing down (-Y)

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--seconds", type=float, help="finish after this time (runs until Ctrl+C if not given)")
    parser.add_argument("--no-namespace", action="store_true", help="do not add namespaces (to see what happens when topics overlap)")
    parser.add_argument("--no-camera", action="store_true", help="do not publish the camera topics")
    parser.add_argument("--show-lidar", action="store_true", help="draw the lidar beams in the window")
    args = parser.parse_args()
    if "ROS_DISTRO" not in os.environ:
        print("ROS 2 environment not found. Run this first in the same terminal:  source /opt/ros/jazzy/setup.bash")
        sys.exit(1)
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("isaacsim.ros2.bridge")
    enable_extension("isaacsim.robot.wheeled_robots")
    app.update()

    import pink_city
    from common.sim import Sim, new_scene, pose_of, set_pose, set_view
    from import_pinky import DEFAULT_URDF, find_urdf, import_pinky
    from pinky_ros2 import add_cmd_vel_subscriber, add_sensor_publishers, add_state_publishers
    from pinky_sensors import add_camera, add_imu, add_lidar

    stage = new_scene()
    pink_city.add_city(stage, pink_city.make_textures())
    urdf = find_urdf(DEFAULT_URDF)
    for k, (name, x, y, yaw) in enumerate(ROBOTS):
        robot = f"/World/{name}"                                  # a different Prim path for each robot
        namespace = "" if args.no_namespace else name            # a different namespace for each robot
        import_pinky(stage, urdf, height=0.0, path=robot)
        set_pose(stage.GetPrimAtPath(robot), translate=(x, y, 0.0), rotate_xyz=(0.0, 0.0, yaw))
        add_lidar(stage, draw=args.gui and args.show_lidar, robot=robot)
        add_camera(stage, robot=robot)
        add_imu(stage, robot=robot)
        add_cmd_vel_subscriber(robot=robot, namespace=namespace, graph=f"/Graphs/{name}_cmd_vel")
        add_state_publishers(robot=robot, namespace=namespace, graph=f"/Graphs/{name}_state", clock=(k == 0))
        add_sensor_publishers(robot=robot, namespace=namespace, graph=f"/Graphs/{name}_sensors", camera=not args.no_camera)
        print(f"{name}: Prim {robot}, namespace '{namespace}', start ({x}, {y}) heading {yaw}°", flush=True)
    print(f"ROS_DOMAIN_ID = {os.environ.get('ROS_DOMAIN_ID', '0')}. Press Ctrl+C to finish.", flush=True)
    if args.gui:
        set_view((-2.6, -3.4, 2.9), (0.0, 0.05, 0.0))

    bodies = [stage.GetPrimAtPath(f"/World/{name}/base_link") for name, *_ in ROBOTS]
    print(f"{'time[s]':>8} " + " ".join(f"{name + ' x':>9} {'y':>7} {'heading':>7}" for name, *_ in ROBOTS), flush=True)
    sim = Sim(app)
    sim.play()

    def report(t):
        row = []
        for body in bodies:
            x, y, _, yaw = pose_of(body)
            row.append(f"{round(x, 2) + 0.0:9.2f} {round(y, 2) + 0.0:7.2f} {round(yaw) + 0.0:7.0f}")
        print(f"{t:8.0f} " + " ".join(row), flush=True)

    try:
        next_report = 5.0
        while app.is_running() and (args.seconds is None or sim.time < args.seconds):
            app.update()
            if sim.time >= next_report:
                report(sim.time)
                next_report += 5.0
    except KeyboardInterrupt:
        pass
    sim.stop()
    app.close()
