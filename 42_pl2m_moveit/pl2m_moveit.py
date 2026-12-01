"""Lesson 42: start the PL-2M that MoveIt will move. Reuses the ROS 2 connection, interpolator and gravity compensation of Lesson 41 unchanged.

    source /opt/ros/jazzy/setup.bash                                     # before Isaac Sim
    ~/isaacsim/python.sh 42_pl2m_moveit/pl2m_moveit.py                   # robot only
    ~/isaacsim/python.sh 42_pl2m_moveit/pl2m_moveit.py --obstacle        # put a post and a cup on the path of the left arm
    ~/isaacsim/python.sh 42_pl2m_moveit/pl2m_moveit.py --compensate left # gravity compensation on the left arm only (compare with the right)
    ~/isaacsim/python.sh 42_pl2m_moveit/pl2m_moveit.py --obstacle --gui  # with a window
"""
import argparse
import math
import os
import signal
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--obstacle", action="store_true", help="put a post and a cup on the path of the left arm")
    parser.add_argument("--compensate", choices=["both", "left", "none"], default="both", help="arms that get gravity compensation")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--seconds", type=float, help="run for this many seconds and exit (without it, until Ctrl+C or the window is closed)")
    args = parser.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

from pxr import Gf, UsdGeom, UsdPhysics

sys.path.insert(0, HERE)
sys.path.insert(0, REPO)
for folder in ("37_pl2m_import", "39_pl2m_drive", "40_pl2m_gravity", "41_pl2m_ros2"):
    sys.path.insert(0, os.path.join(REPO, folder))
from common.sim import Sim, new_scene, set_pose, set_view
from import_pl2m import DEFAULT_URDF, find_urdf, import_pl2m
from obstacle import CUP_CENTER, CUP_HEIGHT, CUP_MASS, CUP_RADIUS, POST_SIZE, POST_XY
from pl2m_drive import ARM_JOINTS
from pl2m_gravity import LEFT_ARM, GravityCompensation, prepare_pl2m
from pl2m_ros2 import JointCommandInterpolator, add_ros2, enable_ros2

CUP = "/World/Cup"


def add_obstacle(stage):
    """A post standing on the ground (fixed) and a cup on top of it (movable object)."""
    post = UsdGeom.Cube.Define(stage, "/World/Post")
    post.CreateSizeAttr(1.0)
    post.CreateDisplayColorAttr([Gf.Vec3f(0.35, 0.35, 0.38)])
    set_pose(post.GetPrim(), translate=(POST_XY[0], POST_XY[1], POST_SIZE[2] / 2), scale=POST_SIZE)
    UsdPhysics.CollisionAPI.Apply(post.GetPrim())
    cup = UsdGeom.Cylinder.Define(stage, CUP)
    cup.CreateRadiusAttr(CUP_RADIUS)
    cup.CreateHeightAttr(CUP_HEIGHT)
    cup.CreateAxisAttr("Z")
    cup.CreateDisplayColorAttr([Gf.Vec3f(0.93, 0.25, 0.55)])
    set_pose(cup.GetPrim(), translate=CUP_CENTER)
    UsdPhysics.CollisionAPI.Apply(cup.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(cup.GetPrim())
    UsdPhysics.MassAPI.Apply(cup.GetPrim()).CreateMassAttr(CUP_MASS)


def cup_moved(stage):
    """Distance the cup has moved from its starting position [m]."""
    now = UsdGeom.Xformable(stage.GetPrimAtPath(CUP)).ComputeLocalToWorldTransform(0).ExtractTranslation()
    return math.dist(now, CUP_CENTER)


if __name__ == "__main__":
    enable_ros2(app)
    stage = new_scene()
    robot = import_pl2m(stage, find_urdf(DEFAULT_URDF))
    set_pose(robot, translate=(0.0, 0.0, 0.002))
    prepare_pl2m(stage)
    add_ros2()
    if args.obstacle:
        add_obstacle(stage)
    if args.gui:
        set_view(eye=(1.9, 1.7, 1.25), target=(0.2, 0.05, 0.6))
    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    compensation = GravityCompensation(joints={"both": ARM_JOINTS, "left": LEFT_ARM, "none": []}[args.compensate])
    interpolator = JointCommandInterpolator(sim)
    print(f"Ready: gravity compensation = {args.compensate}" + (", obstacle present" if args.obstacle else "") + ". Press Ctrl+C to quit", flush=True)
    stop, clock, told = [], sim.time, 0.0
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    while app.is_running() and not stop and (not args.seconds or sim.time - clock < args.seconds):
        app.update()
        if args.obstacle and cup_moved(stage) > max(0.005, told * 2):       # report when the cup has moved
            told = cup_moved(stage)
            print(f"Cup moved: {told * 100:.1f} cm", flush=True)
    if args.obstacle:
        print(f"Distance the cup moved from its starting position: {cup_moved(stage) * 1000:.1f} mm", flush=True)
    interpolator.stop()
    compensation.stop()
    sim.stop()
    app.close()
