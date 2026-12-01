"""Lesson 55: Reads the data made by MobilityGen in Python. Runs without Isaac Sim (numpy · Pillow · matplotlib).

    python3 55_pinky_mobilitygen/read_data.py                                   # one line per recording
    python3 55_pinky_mobilitygen/read_data.py --map map.png                     # the driven paths on the map
    python3 55_pinky_mobilitygen/read_data.py --commands commands.png           # how the velocity commands are distributed
    python3 55_pinky_mobilitygen/read_data.py --frames frames.png --recording 0  # images · depth · the command at that moment for one recording
    python3 55_pinky_mobilitygen/read_data.py --input work/mobilitygen/recordings      # recordings without images yet can be read too

One folder is one drive:
    config.json                     which robot · which scenario · which scene
    occupancy_map/map.png · .yaml   the map used then
    state/common/00000123.npy       one per step: the robot's position · orientation · joints · velocity · velocity command (action) · the path being followed
    state/rgb/<camera>/…jpg         color images rendered on replay
    state/depth/<camera>/…png       depth images. 16-bit integer = 65535 / (1 + distance[m])
"""
import argparse
import glob
import json
import math
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.path.join(HERE, "..", "work", "mobilitygen"))
PHYSICS_DT = 1.0 / 240.0
COLOR, DEPTH = "state/rgb/robot.front_camera.camera.rgb_image", "state/depth/robot.front_camera.camera.depth_image"


class Recording:
    """One recording folder."""

    def __init__(self, path):
        self.path, self.name = path, os.path.basename(path)
        self.config = json.load(open(os.path.join(path, "config.json")))
        self.steps = sorted(int(os.path.basename(file)[:-4]) for file in glob.glob(os.path.join(path, "state", "common", "*.npy")))

    def state(self, step):
        """The state of one step: a dictionary of name → value."""
        return np.load(os.path.join(self.path, "state", "common", f"{step:08d}.npy"), allow_pickle=True).item()

    def color(self, step):
        return np.array(Image.open(os.path.join(self.path, COLOR, f"{step:08d}.jpg")))

    def depth(self, step):
        """Depth image in meters. Stored value = 65535 / (1 + distance)."""
        stored = np.array(Image.open(os.path.join(self.path, DEPTH, f"{step:08d}.png"))).astype(np.float32)
        return 65535.0 / np.maximum(stored, 1.0) - 1.0

    def has_images(self):
        return os.path.isdir(os.path.join(self.path, COLOR))

    def table(self, every=1):
        """The steps as a table: time, x, y, heading, commanded (v, ω), actual (v, ω)."""
        rows = []
        for step in self.steps[::every]:
            s = self.state(step)
            (x, y, _), (w, qx, qy, qz) = s["robot.position"], s["robot.orientation"]
            rows.append((step * PHYSICS_DT, x, y, math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)), *s["robot.action"],
                         float(np.hypot(*s["robot.linear_velocity"][:2])), s["robot.angular_velocity"][2]))
        return np.array(rows)

    def plan(self):
        """The path it tried to follow (N, 2). None if the scenario is not a path-following one."""
        return self.state(self.steps[0]).get("target_path")

    def map(self):
        """The map image and the range it covers (x min, x max, y min, y max) [m]."""
        folder = os.path.join(self.path, "occupancy_map")
        text = dict(line.split(":", 1) for line in open(os.path.join(folder, "map.yaml")) if ":" in line)
        image = np.array(Image.open(os.path.join(folder, text["image"].strip())).convert("L"))
        resolution, origin = float(text["resolution"]), json.loads(text["origin"])
        return image, (origin[0], origin[0] + image.shape[1] * resolution, origin[1], origin[1] + image.shape[0] * resolution)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", default=os.path.join(WORK, "replays"), help="folder with the recordings")
    parser.add_argument("--recording", type=int, default=0, help="number of the recording shown with --frames (from 0)")
    parser.add_argument("--map", metavar="PNG", help="draw the driven paths on the map and save")
    parser.add_argument("--commands", metavar="PNG", help="draw the distribution of the velocity commands and save")
    parser.add_argument("--frames", metavar="PNG", help="pick four images of one recording and save them with depth · commands")
    args = parser.parse_args()
    recordings = [Recording(path) for path in sorted(glob.glob(os.path.join(args.input, "*"))) if os.path.exists(os.path.join(path, "config.json"))]
    if not recordings:
        raise SystemExit(f"No recordings in {args.input}")
    first = recordings[0]
    print(f"{args.input}: {len(recordings)} recordings.  Robot {first.config['robot_type']}, scenario {first.config['scenario_type']}")
    print("What one state holds:", ", ".join(f"{key} {np.shape(value)}" for key, value in first.state(first.steps[0]).items() if value is not None))
    tables, total_time, total_distance, frames = [], 0.0, 0.0, 0
    for number, recording in enumerate(recordings):
        gap = recording.steps[1] - recording.steps[0] if len(recording.steps) > 1 else 1
        table = recording.table(every=max(1, 24 // gap))                      # read at 0.1 s intervals
        seconds = (recording.steps[-1] + 1) * PHYSICS_DT
        distance = float(np.hypot(np.diff(table[:, 1]), np.diff(table[:, 2])).sum())
        plan = recording.plan()
        left = f", distance left to the goal {np.hypot(*(table[-1, 1:3] - plan[-1])):.2f} m" if plan is not None else ""
        images = len(glob.glob(os.path.join(recording.path, COLOR, "*.jpg")))
        print(f"  [{number}] {recording.name[11:19]}  {seconds:5.1f} s · {distance:.2f} m · {images} images{left}")
        tables.append(table)
        total_time, total_distance, frames = total_time + seconds, total_distance + distance, frames + images
    everything = np.concatenate(tables)
    print(f"Total {total_time:.0f} s · {total_distance:.1f} m · {frames} images")
    print(f"Velocity commands: linear mean {everything[:, 4].mean():.3f} m/s,  angular |ω| mean {np.abs(everything[:, 5]).mean():.2f} rad/s,  "
          f"turning left {(everything[:, 5] > 0.2).mean() * 100:.0f} % · straight {(np.abs(everything[:, 5]) <= 0.2).mean() * 100:.0f} % · right {(everything[:, 5] < -0.2).mean() * 100:.0f} %")
    if not (args.map or args.commands or args.frames):
        return
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    if args.map:
        image, extent = first.map()
        figure, ax = plt.subplots(figsize=(6.4, 6.4), dpi=120)
        ax.imshow(image, cmap="gray", extent=extent, vmin=-200, vmax=255)
        for number, (recording, table) in enumerate(zip(recordings, tables)):
            line, = ax.plot(table[:, 1], table[:, 2], lw=2, label=f"[{number}] {table[-1, 0]:.0f} s")
            plan = recording.plan()
            if plan is not None:
                ax.plot(plan[:, 0], plan[:, 1], ls=":", lw=1, color=line.get_color())
                ax.plot(*plan[-1], marker="x", ms=7, color=line.get_color())
            ax.plot(table[0, 1], table[0, 2], marker="o", ms=5, color=line.get_color())
        ax.set_xlabel("x [m]"), ax.set_ylabel("y [m]")
        ax.set_title("driven (solid) · planned (dotted) · start (o) · goal (x)", fontsize=10)
        if len(recordings) <= 10:
            ax.legend(fontsize=7, ncol=2, loc="upper right")
        figure.tight_layout(), figure.savefig(args.map)
        print("Saved:", args.map)
    if args.commands:
        figure, axes = plt.subplots(1, 2, figsize=(9, 3.6), dpi=120)
        axes[0].hist(everything[:, 4], bins=30, color="#4C78A8")
        axes[0].set_xlabel("commanded linear velocity [m/s]"), axes[0].set_ylabel("samples (every 0.1 s)")
        axes[1].hist(everything[:, 5], bins=40, color="#4C78A8")
        axes[1].set_xlabel("commanded angular velocity [rad/s]  (+ = left)")
        figure.tight_layout(), figure.savefig(args.commands)
        print("Saved:", args.commands)
    if args.frames:
        recording = recordings[args.recording]
        if not recording.has_images():
            raise SystemExit("This recording has no images: render them with replay.py first")
        picks = [recording.steps[int(i)] for i in np.linspace(0, len(recording.steps) - 1, 4)]
        figure, axes = plt.subplots(2, 4, figsize=(15, 4.6), dpi=110)
        for column, step in enumerate(picks):
            state, depth = recording.state(step), recording.depth(step)
            axes[0, column].imshow(recording.color(step))
            axes[0, column].set_title(f"t = {step * PHYSICS_DT:.1f} s   v = {state['robot.action'][0]:.2f} m/s   w = {state['robot.action'][1]:+.2f} rad/s", fontsize=9)
            shown = axes[1, column].imshow(np.clip(depth, 0, 3.0), cmap="viridis_r", vmin=0, vmax=3.0)
            axes[1, column].set_title(f"depth: center {depth[depth.shape[0] // 2, depth.shape[1] // 2]:.2f} m", fontsize=9)
            axes[0, column].axis("off"), axes[1, column].axis("off")
        figure.colorbar(shown, ax=axes[1, :], fraction=0.015, label="m")
        figure.savefig(args.frames, bbox_inches="tight")
        print("Saved:", args.frames)


if __name__ == "__main__":
    main()
