"""Lesson 55: Records Pinky Pro driving around Pink City on its own. It does in code what clicking Build → Start Recording in the MobilityGen window does.

    ~/isaacsim/python.sh 55_pinky_mobilitygen/record.py                      # find a path to a random goal and follow it, 60 seconds
    ~/isaacsim/python.sh 55_pinky_mobilitygen/record.py --seconds 120
    ~/isaacsim/python.sh 55_pinky_mobilitygen/record.py --scenario RandomAccelerationScenario     # drive around changing the speed randomly
    ~/isaacsim/python.sh 55_pinky_mobilitygen/record.py --gui                # view in a window

While recording, only physics runs and only the robot's state is saved (position · joints · velocity command). The camera images are rendered later by replay.py.
When the robot reaches the goal or hits an obstacle, it is placed again at a new position, and each time a new recording starts.

Output: work/mobilitygen/recordings/<date_time>/  (state/common/*.npy · occupancy_map/ · stage.usd · config.json)
"""
import argparse
import datetime
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.path.join(HERE, "..", "work", "mobilitygen"))

parser = argparse.ArgumentParser()
parser.add_argument("--seconds", type=float, default=60.0, help="time to record (simulator time) [s]")
parser.add_argument("--scenario", default="RandomPathFollowingScenario", choices=["RandomPathFollowingScenario", "RandomAccelerationScenario"])
parser.add_argument("--out", default=os.path.join(WORK, "recordings"), help="folder for the recordings")
parser.add_argument("--margin", type=float, help="width by which obstacles are inflated when finding a path [m] (default 0.14)")
parser.add_argument("--seed", type=int, default=0, help="random seed (the same seed gives the same positions · same goals)")
parser.add_argument("--gui", action="store_true", help="open a window")
parser.add_argument("--relative-textures", action="store_true", help="for comparison: make the copy of the scene with Isaac Sim's save_stage (the floor image disappears on replay, section 5 of Lesson 55)")
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({"headless": not args.gui})

from isaacsim.core.utils.extensions import enable_extension
enable_extension("isaacsim.replicator.mobility_gen.examples")     # MobilityGen is an extension included in Isaac Sim. In a script it has to be enabled before it can be imported
app.update()

import random

import numpy as np
import omni.usd
from isaacsim.core.api import objects
from isaacsim.core.utils.stage import open_stage, save_stage
from isaacsim.replicator.mobility_gen.examples.robots import ROBOTS
from isaacsim.replicator.mobility_gen.examples.scenarios import SCENARIOS
from isaacsim.replicator.mobility_gen.impl.config import Config
from isaacsim.replicator.mobility_gen.impl.occupancy_map import OccupancyMap
from isaacsim.replicator.mobility_gen.impl.utils.global_utils import new_world
from isaacsim.replicator.mobility_gen.impl.writer import MobilityGenWriter

sys.path.insert(0, HERE)
import pinky_robot  # noqa: F401  (importing it registers PinkyRobot in the robot list)

random.seed(args.seed)
np.random.seed(args.seed)
if args.margin is not None:
    pinky_robot.PinkyRobot.occupancy_map_radius = args.margin
city, robot_type, scenario_type = os.path.join(WORK, "pink_city.usd"), ROBOTS.get("PinkyRobot"), SCENARIOS.get(args.scenario)
config = Config(scenario_type=args.scenario, robot_type="PinkyRobot", scene_usd=city)
occupancy_map = OccupancyMap.from_ros_yaml(os.path.join(WORK, "map", "map.yaml"))

# What the Build button of the window does: open the scene → prepare physics → place the robot → create the scenario
open_stage(city)
cached_stage = os.path.join(WORK, "stage_cache.usd")
if args.relative_textures:                                        # for comparison: the save function the Build button of the window uses. The image file paths become relative paths
    save_stage(cached_stage, save_and_reload_in_place=False)
else:                                                             # a copy of the scene goes into every recording (used on replay). The paths are kept as written
    omni.usd.get_context().get_stage().GetRootLayer().Export(cached_stage)
world = new_world(physics_dt=robot_type.physics_dt)
world.initialize_physics()
objects.GroundPlane("/World/ground_plane", visible=False)
robot = robot_type.build("/World/robot")
scenario = scenario_type.from_robot_occupancy_map(robot, occupancy_map)
world.reset()

recordings = []


def new_recording():
    """What Start Recording in the window does: creates a new folder and writes the settings · map · scene."""
    path = os.path.join(args.out, datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S-%f"))
    writer = MobilityGenWriter(path)
    writer.write_config(config)
    writer.write_occupancy_map(scenario.occupancy_map)
    writer.copy_stage(cached_stage)
    recordings.append([path, 0, 0.0])
    return writer


scenario.reset()
writer, step, started = new_recording(), 0, time.time()
steps = int(args.seconds / robot_type.physics_dt)
for count in range(steps):
    world.step(render=args.gui and count % 8 == 0)
    alive = scenario.step(robot_type.physics_dt)                   # decides the velocity command and applies it to the wheels. False when finished (arrived · collision)
    if not alive:
        scenario.reset()                                          # places the robot again at a new position → new recording
        writer, step = new_recording(), 0
    writer.write_state_dict_common(scenario.state_dict_common(), step=step)
    step += 1
    recordings[-1][1], recordings[-1][2] = step, step * robot_type.physics_dt

print(f"{len(recordings)} recordings, {args.seconds:g} s of simulator time run in {time.time() - started:.0f} s  → {args.out}", flush=True)
for path, count, seconds in recordings:
    print(f"  {os.path.basename(path)}   {count:>6} steps · {seconds:5.1f} s", flush=True)
app.close()
