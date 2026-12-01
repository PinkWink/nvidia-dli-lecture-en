"""Lesson 55: Replays the recordings and renders the camera images of Pinky Pro. Physics does not run; the robot is placed at the recorded position and only photographed.

    ~/isaacsim/python.sh 55_pinky_mobilitygen/replay.py                      # all recordings, one image every 24 steps (10 per second)
    ~/isaacsim/python.sh 55_pinky_mobilitygen/replay.py --every 8            # denser (30 per second)
    ~/isaacsim/python.sh 55_pinky_mobilitygen/replay.py --size 1280 720 --out work/mobilitygen/replays_hd      # the same drive at a different size
    ~/isaacsim/python.sh 55_pinky_mobilitygen/replay.py --no-depth           # color images only

Output: work/mobilitygen/replays/<recording name>/state/  common/*.npy · rgb/<camera>/*.jpg · depth/<camera>/*.png
"""
import argparse
import glob
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.path.join(HERE, "..", "work", "mobilitygen"))

parser = argparse.ArgumentParser()
parser.add_argument("--input", default=os.path.join(WORK, "recordings"), help="folder with the recordings")
parser.add_argument("--out", default=os.path.join(WORK, "replays"), help="folder for the recordings with images added")
parser.add_argument("--every", type=int, default=24, help="render one image every this many steps (physics runs at 240 steps per second)")
parser.add_argument("--size", type=int, nargs=2, metavar=("W", "H"), help="image size (default 640 360)")
parser.add_argument("--no-depth", action="store_true", help="do not render depth images")
parser.add_argument("--warmup", type=int, default=20, help="number of images rendered and discarded at the start of each recording")
parser.add_argument("--limit", type=int, help="only this many recordings from the front")
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension
enable_extension("isaacsim.replicator.mobility_gen.examples")
app.update()

import omni.replicator.core as rep
from isaacsim.replicator.mobility_gen.impl.build import load_scenario
from isaacsim.replicator.mobility_gen.impl.reader import MobilityGenReader
from isaacsim.replicator.mobility_gen.impl.utils.global_utils import get_world
from isaacsim.replicator.mobility_gen.impl.writer import MobilityGenWriter

sys.path.insert(0, HERE)
import pinky_robot                                                # must be registered to find the "PinkyRobot" written in the recording's config.json

if args.size:
    pinky_robot.PinkyCamera.resolution = tuple(args.size)         # the recording stays the same and only the sensor is changed

paths = sorted(glob.glob(os.path.join(args.input, "*")))[:args.limit]
total, started = 0, time.time()
for number, path in enumerate(paths, 1):
    out = os.path.join(args.out, os.path.basename(path))
    scenario = load_scenario(path)                                # opens the scene in the recording and creates the same robot · same scenario
    get_world().reset()
    scenario.enable_rgb_rendering()
    if not args.no_depth:
        scenario.enable_depth_rendering()
    reader = MobilityGenReader(path)
    scenario.load_state_dict(reader.read_state_dict(index=0))
    scenario.write_replay_data()
    for _ in range(args.warmup):                                  # renders and discards a few images at the first position: at first the images (textures) are still loading, and an afterimage of the previous scene remains
        app.update()
        rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
    shutil.rmtree(out, ignore_errors=True)
    writer = MobilityGenWriter(out)
    writer.copy_init(path)                                        # settings · map · scene are copied as they are
    count = 0
    for step in range(0, len(reader), args.every):
        scenario.load_state_dict(reader.read_state_dict(index=step))      # read the recorded state
        scenario.write_replay_data()                                      # place the robot at that position · those joint angles
        app.update()
        rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)      # render one image
        scenario.update_state()                                           # read back the rendered image
        writer.write_state_dict_common(scenario.state_dict_common(), step)
        writer.write_state_dict_rgb(scenario.state_dict_rgb(), step)
        if not args.no_depth:
            writer.write_state_dict_depth(scenario.state_dict_depth(), step)
        count += 1
    total += count
    print(f"[{number}/{len(paths)}] {os.path.basename(path)}  {len(reader)} steps → {count} images", flush=True)

seconds = time.time() - started
size = sum(os.path.getsize(os.path.join(folder, name)) for folder, _, names in os.walk(args.out) for name in names)
print(f"{total} images rendered in {seconds:.0f} s ({total / max(seconds, 1e-6):.1f} per second), {size / 1e6:.0f} MB  → {args.out}", flush=True)
app.close()
