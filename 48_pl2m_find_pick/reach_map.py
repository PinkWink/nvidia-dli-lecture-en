"""Lesson 48: Measures the reach of the arms from the docked position. The arms do not move; it only asks MoveIt for plans.

    source /opt/ros/jazzy/setup.bash
    source ~/pinklab_robotworld2026/install/setup.bash
    python3 48_pl2m_find_pick/reach_map.py                      # from the docked position at the drink station (simulator with --start drinks --docked)
    python3 48_pl2m_find_pick/reach_map.py --step 0.01 0.02     # finely, in steps of 1 cm fore-aft · 2 cm sideways
    python3 48_pl2m_find_pick/reach_map.py --json reach.json    # save the result

Assumes the cup is at (ahead, left) in the robot frame and asks the same thing as the "pre-pick check" of Lesson 46:
do carry pose → up and back → above the cup → cup → pre-grasp position connect in straight lines all the way? Prints O if they do, . if not.
"""
import argparse
import json
import os
import sys

import rclpy

HERE = os.path.dirname(os.path.abspath(__file__))
for folder in ("42_pl2m_moveit", "43_pl2m_pick", "44_pl2m_nav", "45_pl2m_dock", "46_pl2m_mission"):
    sys.path.insert(0, os.path.join(HERE, "..", folder))
from booth import STATIONS
from layout import CARRY_TIP, CUP_DIAMETER, CUP_HEIGHT, GRASP
from mission import Mission, shape


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--station", default="drinks", choices=["drinks", "consult_1", "consult_2"])
    parser.add_argument("--ahead", type=float, nargs=2, default=(0.46, 0.59), metavar=("FROM", "TO"), help="range to measure ahead of the robot [m]")
    parser.add_argument("--left", type=float, nargs=2, default=(-0.30, 0.30), metavar=("FROM", "TO"), help="range to measure to the left [m]")
    parser.add_argument("--step", type=float, nargs=2, default=(0.03, 0.03), metavar=("AHEAD", "LEFT"), help="step [m]")
    parser.add_argument("--json", metavar="FILE", help="save the result to this file")
    args = parser.parse_args()

    rclpy.init()
    mission = Mission()
    for side in ("left", "right"):
        mission.arm.grip(side, GRASP["open"])
    z = STATIONS[args.station]["top"] + CUP_HEIGHT / 2.0
    tip_z, lift = z + GRASP["z_offset"], z + GRASP["z_offset"] + GRASP["lift_z"]
    count = lambda low, high, step: int(round((high - low) / step)) + 1
    aheads = [round(args.ahead[0] + args.step[0] * i, 3) for i in range(count(*args.ahead, args.step[0]))]
    lefts = [round(args.left[1] - args.step[1] * i, 3) for i in range(count(*args.left, args.step[1]))]        # printed from the left
    furniture = mission.add_furniture(args.station, (0.0, 0.0))
    rows = []
    print(f"Across: left {lefts[0]:+.2f} m → {lefts[-1]:+.2f} m ({args.step[1] * 100:.0f} cm steps)", flush=True)
    for x in aheads:
        marks = {"left": "", "right": ""}
        for y in lefts:
            mission.arm.apply(world=[shape("cup_probe", "cylinder", (x, y, z), (CUP_DIAMETER / 2, CUP_HEIGHT))])
            back = max(x + GRASP["retreat_x"], CARRY_TIP[0] + 0.03)
            way_back = [(back, y, lift), (x, y, lift), (x, y, tip_z), (x + GRASP["pre_offset_x"], y, tip_z)]
            row = {"x": x, "y": y}
            for side in ("left", "right"):
                row[side], _, _ = mission.plan_line(side, way_back, start=mission.joints(side, "carry"))
                marks[side] += "O" if row[side] >= 0.999 else "."
            rows.append(row)
        print(f"ahead {x:.2f} m   left arm {marks['left']}   right arm {marks['right']}", flush=True)
    mission.remove(furniture + ["cup_probe"])
    if args.json:
        with open(args.json, "w") as file:
            json.dump(rows, file)
        print("Saved:", args.json)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
