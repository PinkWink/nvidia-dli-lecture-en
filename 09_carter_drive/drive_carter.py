"""Lesson 9: Move the Carter imported from URDF (set wheel velocities directly → differential controller → speed limit).

    ~/isaacsim/python.sh 09_carter_drive/drive_carter.py                             # straight at 0.5 m/s for 3 s
    ~/isaacsim/python.sh 09_carter_drive/drive_carter.py --wheels 20 20 --seconds 4  # give both wheels 20 °/s directly
    ~/isaacsim/python.sh 09_carter_drive/drive_carter.py --wheels 0 20 --seconds 4   # left 0, right 20 → turns left
    ~/isaacsim/python.sh 09_carter_drive/drive_carter.py --linear 0 --angular 0.5    # turn left in place
    ~/isaacsim/python.sh 09_carter_drive/drive_carter.py --linear 5 --no-limit       # 5 m/s with no limit: too fast
    ~/isaacsim/python.sh 09_carter_drive/drive_carter.py --linear 5                  # same command, limited to 0.5 m/s
    ~/isaacsim/python.sh 09_carter_drive/drive_carter.py --keyboard                  # open a window and drive with W A S D

GUI actions and code
    Drive > Target Velocity of a joint                                  → targetVelocity of UsdPhysics.DriveAPI
    Tools > Robotics > OmniGraph Controllers > Differential Controller  → the same graph with og.Controller.edit(...)
    maxLinearSpeed · maxAngularSpeed of the DifferentialController node → inputs with the same names
"""
import argparse
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--wheels", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                        help="set the Target Velocity of the left · right wheels directly, without the controller [°/s]")
    parser.add_argument("--linear", type=float, default=0.5, help="linear velocity v [m/s] (+ forward)")
    parser.add_argument("--angular", type=float, default=0.0, help="angular velocity ω [rad/s] (+ turn left)")
    parser.add_argument("--max-linear", type=float, default=0.5, help="maximum linear velocity [m/s]")
    parser.add_argument("--max-angular", type=float, default=0.5, help="maximum angular velocity [rad/s]")
    parser.add_argument("--no-limit", action="store_true", help="do not apply a speed limit")
    parser.add_argument("--seconds", type=float, default=3.0, help="time to simulate [s]")
    parser.add_argument("--keyboard", action="store_true", help="open a window and drive with W A S D")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open after the run until you close it)")
    parser.add_argument("--save", metavar="USD", help="save the scene before Play to this path")
    args = parser.parse_args()
    app = SimulationApp({"headless": not (args.gui or args.keyboard)})

import omni.graph.core as og
from isaacsim.core.utils.extensions import enable_extension
from pxr import UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "08_urdf_import"))
from common.sim import Sim, new_scene, pose_of, save_stage, set_view
from import_carter import BODY, DEFAULT_URDF, JOINTS, ROBOT, find_urdf, import_carter

GRAPH = "/Graphs/differential_controller"
WHEEL_RADIUS = 0.24          # wheel collision shape in carter.urdf: <cylinder radius="0.240">
WHEEL_DISTANCE = 0.62        # left and right wheels at y = ±0.314 → 0.628. Uses 0.62, the value from the official course
# The Differential Controller outputs wheel velocities in [left, right] order. List the joint names in the same order.
JOINT_NAMES = ["left_wheel", "right_wheel"]
KEY_LINEAR = 5.0             # defaults of the keyboard graph the menu creates: W · S = 5 m/s
KEY_ANGULAR = 3.0            # A · D = 3 rad/s


def set_wheel_velocity(stage, left, right):
    """Drive > Angular > Target Velocity of the joints [°/s]. Same as typing the number in the Property window."""
    for name, value in zip(JOINT_NAMES, (left, right)):
        UsdPhysics.DriveAPI(stage.GetPrimAtPath(f"{JOINTS}/{name}"), "angular").GetTargetVelocityAttr().Set(value)


def add_differential_controller(linear=0.0, angular=0.0, max_linear=None, max_angular=None):
    """(v, ω) → left · right wheel velocities → joints. If max_* is None there is no limit (node default 0 = no limit)."""
    enable_extension("isaacsim.robot.wheeled_robots")       # extension that contains the Differential Controller node
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),                         # execution signal every frame
                ("DifferentialController", "isaacsim.robot.wheeled_robots.DifferentialController"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),  # sends the velocities to the joints
            ],
            keys.SET_VALUES: [
                ("DifferentialController.inputs:wheelRadius", WHEEL_RADIUS),
                ("DifferentialController.inputs:wheelDistance", WHEEL_DISTANCE),
                ("DifferentialController.inputs:linearVelocity", linear),
                ("DifferentialController.inputs:angularVelocity", angular),
                ("DifferentialController.inputs:maxLinearSpeed", max_linear or 0.0),
                ("DifferentialController.inputs:maxAngularSpeed", max_angular or 0.0),
                ("ArticulationController.inputs:targetPrim", ROBOT),
                ("ArticulationController.inputs:jointNames", JOINT_NAMES),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "DifferentialController.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
                ("DifferentialController.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
            ],
        },
    )


def add_keyboard_control(key_linear=KEY_LINEAR, key_angular=KEY_ANGULAR):
    """W - S → linear velocity, A - D → angular velocity. A value goes out only while the key is held down."""
    keys = og.Controller.Keys
    nodes, values, connects = [], [], []
    for key in "WASD":
        nodes += [(key, "omni.graph.nodes.ReadKeyboardState"), (f"ToDouble{key}", "omni.graph.nodes.ToDouble")]
        values += [(f"{key}.inputs:key", key)]
        connects += [(f"{key}.outputs:isPressed", f"ToDouble{key}.inputs:value")]
    for name, plus, minus, scale, target in (("Linear", "W", "S", key_linear, "linearVelocity"),
                                             ("Angular", "A", "D", key_angular, "angularVelocity")):
        nodes += [(f"Sub{name}", "omni.graph.nodes.Subtract"), (f"Scale{name}", "omni.graph.nodes.ConstantDouble"),
                  (f"Speed{name}", "omni.graph.nodes.Multiply")]
        values += [(f"Scale{name}.inputs:value", scale)]
        connects += [(f"ToDouble{plus}.outputs:converted", f"Sub{name}.inputs:a"),
                     (f"ToDouble{minus}.outputs:converted", f"Sub{name}.inputs:b"),
                     (f"Sub{name}.outputs:difference", f"Speed{name}.inputs:a"),
                     (f"Scale{name}.inputs:value", f"Speed{name}.inputs:b"),
                     (f"Speed{name}.outputs:product", f"{GRAPH}/DifferentialController.inputs:{target}")]
    og.Controller.edit(GRAPH, {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connects})


def set_velocity(linear, angular):
    """Change the Desired Linear · Angular Velocity of the graph."""
    og.Controller.attribute(GRAPH + "/DifferentialController.inputs:linearVelocity").set(linear)
    og.Controller.attribute(GRAPH + "/DifferentialController.inputs:angularVelocity").set(angular)


def wheel_command():
    """Velocities the controller sends to the wheels [rad/s] (left, right)."""
    command = og.Controller.attribute(GRAPH + "/DifferentialController.outputs:velocityCommand").get()
    return float(command[0]), float(command[1])


def print_header():
    print(f"{'time[s]':>8} {'x[m]':>8} {'y[m]':>8} {'z[m]':>8} {'yaw[°]':>8}", flush=True)


def print_pose(time, prim):
    x, y, z, yaw = (round(v, 2) + 0.0 for v in pose_of(prim))      # + 0.0: turns -0.00 into 0.00
    print(f"{time:8.1f} {x:8.2f} {y:8.2f} {z:8.2f} {yaw:8.1f}", flush=True)


if __name__ == "__main__":
    stage = new_scene()
    import_carter(stage, find_urdf(DEFAULT_URDF))
    max_linear = None if args.no_limit else args.max_linear
    max_angular = None if args.no_limit else args.max_angular
    use_controller = args.wheels is None
    if args.keyboard:
        add_differential_controller(max_linear=max_linear, max_angular=max_angular)
        add_keyboard_control()
    elif use_controller:
        add_differential_controller(args.linear, args.angular, max_linear, max_angular)
    else:
        set_wheel_velocity(stage, *args.wheels)
    if args.save:
        save_stage(stage, args.save)
    if args.gui or args.keyboard:
        set_view(eye=(-2.5, -4.0, 3.0), target=(1.0, 0.0, 0.2))

    body = stage.GetPrimAtPath(BODY)
    sim = Sim(app)
    sim.play()
    if args.keyboard:
        print("Click the viewport once, then drive with W (forward) S (backward) A (left) D (right). Close the window to finish.", flush=True)
        sim.wait_until_closed()
    else:
        print_header()
        print_pose(sim.time, body)
        sim.run(args.seconds, every=0.5, report=lambda t: print_pose(t, body))
        x, y, z, yaw = pose_of(body)
        if use_controller:
            left, right = wheel_command()
            limit = "no limit" if args.no_limit else f"max {args.max_linear:g} m/s · {args.max_angular:g} rad/s"
            print(f"Wheel command: left {left:.2f} rad/s, right {right:.2f} rad/s ({limit})", flush=True)
            print(f"Result: v = {args.linear:g} m/s, ω = {args.angular:g} rad/s for {args.seconds:g} s → "
                  f"position ({x:.2f}, {y:.2f}) m, yaw {yaw:+.1f}°.", flush=True)
        else:
            print(f"Result: left {args.wheels[0]:g} °/s, right {args.wheels[1]:g} °/s for {args.seconds:g} s → "
                  f"position ({x:.2f}, {y:.2f}) m, yaw {yaw:+.1f}°.", flush=True)
        if args.gui:
            if use_controller:
                set_velocity(0.0, 0.0)                  # stop so it does not leave the screen
            else:
                set_wheel_velocity(stage, 0.0, 0.0)
            sim.wait_until_closed()
    sim.stop()
    app.close()
