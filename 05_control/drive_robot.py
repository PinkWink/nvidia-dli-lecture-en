"""Lesson 5: Drive SimpleRobot with velocity commands (Articulation Root + Differential Controller graph).

    ~/isaacsim/python.sh 05_control/drive_robot.py                              # straight at 1 m/s for 3 s
    ~/isaacsim/python.sh 05_control/drive_robot.py --linear 0 --angular 1       # turn left at 1 rad/s
    ~/isaacsim/python.sh 05_control/drive_robot.py --linear 1 --angular 0.5     # circle to the left
    ~/isaacsim/python.sh 05_control/drive_robot.py --keyboard                   # open a window and drive with W A S D
    ~/isaacsim/python.sh 05_control/drive_robot.py --keyboard --save work/simple_robot.usd

Instead of a person typing the rear wheel Target Velocity as in Lesson 4, the graph converts (linear velocity v, angular velocity ω) into wheel velocities.
    SimpleRobot > Add > Physics > Articulation Root                   → UsdPhysics.ArticulationRootAPI
    Tools > Robotics > OmniGraph Controllers > Differential Controller → the same graph with og.Controller.edit(...)
"""
import argparse
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--linear", type=float, default=1.0, help="linear velocity v [m/s] (+ forward)")
    parser.add_argument("--angular", type=float, default=0.0, help="angular velocity ω [rad/s] (+ turn left)")
    parser.add_argument("--seconds", type=float, default=3.0, help="time to simulate [s]")
    parser.add_argument("--keyboard", action="store_true", help="open a window and drive with W A S D")
    parser.add_argument("--key-linear", type=float, default=1.5, help="velocity given by the W · S keys [m/s]")
    parser.add_argument("--key-angular", type=float, default=6.0, help="velocity given by the A · D keys [rad/s]")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open after the run until you close it)")
    parser.add_argument("--save", metavar="USD", help="save the scene before Play to this path")
    args = parser.parse_args()
    app = SimulationApp({"headless": not (args.gui or args.keyboard)})

import omni.graph.core as og
from isaacsim.core.utils.extensions import enable_extension
from pxr import UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "04_build_robot"))
from build_robot import BODY, ROBOT, WHEEL_DISTANCE, WHEEL_RADIUS, build_robot, print_header, print_pose
from common.sim import Sim, new_scene, pose_of, save_stage, set_view

GRAPH = "/Graphs/differential_controller"
# The Differential Controller outputs wheel velocities in [left, right] order. List the joint names in the same order.
JOINT_NAMES = ["Rear_Left_Joint", "Rear_Right_Joint"]


def add_articulation_root(stage):
    """Group the rigid bodies connected by joints into one robot. The controller can then find joints by name."""
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(ROBOT))


def add_differential_controller(linear=0.0, angular=0.0):
    """(v, ω) → left · right wheel velocities → joints. Same layout as the graph the menu creates."""
    enable_extension("isaacsim.robot.wheeled_robots")       # extension that contains the Differential Controller node
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),                         # execution signal every frame
                ("DifferentialController", "isaacsim.robot.wheeled_robots.DifferentialController"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),  # sends velocities to the joints
            ],
            keys.SET_VALUES: [
                ("DifferentialController.inputs:wheelRadius", WHEEL_RADIUS),
                ("DifferentialController.inputs:wheelDistance", WHEEL_DISTANCE),
                ("DifferentialController.inputs:linearVelocity", linear),
                ("DifferentialController.inputs:angularVelocity", angular),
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


def add_keyboard_control(key_linear=1.5, key_angular=6.0):
    """W - S → linear velocity, A - D → angular velocity. A value is output only while the key is held down."""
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


if __name__ == "__main__":
    stage = new_scene()
    build_robot(stage)
    add_articulation_root(stage)
    if args.keyboard:
        add_differential_controller()
        add_keyboard_control(args.key_linear, args.key_angular)
    else:
        add_differential_controller(args.linear, args.angular)
    if args.save:
        save_stage(stage, args.save)

    if args.gui or args.keyboard:
        set_view(eye=(4.0, -8.0, 6.0), target=(2.0, 0.0, 0.3))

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
        print(f"Result: v = {args.linear:g} m/s, ω = {args.angular:g} rad/s for {args.seconds:g} s → "
              f"position ({x:.2f}, {y:.2f}) m, yaw {yaw:+.1f}°.", flush=True)
        if args.gui:
            set_velocity(0.0, 0.0)                      # stop so it does not leave the screen
            sim.wait_until_closed()
    sim.stop()
    app.close()
