#!/usr/bin/env python3
"""Lesson 41: From logs saved with pl2m_ros2.py --log, shows how evenly the target and the drive torque changed while moving along the first trajectory.

    python3 41_pl2m_ros2/check_ripple.py work/pl2m/ros2_wall60.json work/pl2m/ros2_sync.json

Looks at left arm joint 1. The log must be from a run with --compensate left; only then does the "torque from the drive" show just the ripple around 0.
"""
import json
import sys

import numpy as np

print(f"{'Log':<28} {'Target unchanged':>16} {'Max step[°]':>12} {'Drive torque[N·m]':>19} {'Mean step diff':>14} {'Max err[°]':>10}")
for path in sys.argv[1:]:
    data = json.load(open(path))
    time = np.array(data["time"])
    target, angle = np.array(data["left"]["target"]), np.array(data["left"]["angle"])
    drive = np.array(data["left"]["total"])[:, 0] - np.array(data["left"]["added"])[:, 0]      # total torque - torque added as compensation
    change = np.abs(np.diff(target[:, 0]))
    fast = np.nonzero(change > 0.05)[0]                              # changed by more than 0.05° in one step = moving
    if len(fast) == 0:
        print(f"{path:<28} no moving section found")
        continue
    last = fast[fast < fast[0] + 240][-1]                            # look at the first trajectory only (within 4 s)
    window = slice(fast[0], last + 2)
    steps = change[fast[0]:last + 1]
    print(f"{path.split('/')[-1]:<28} {int((steps < 1e-6).sum()):>10} / {len(steps)} {steps.max():>12.2f} "
          f"{drive[window].min():>10.1f} ~ {drive[window].max():<6.1f} {np.abs(np.diff(drive[window])).mean():>14.2f} "
          f"{np.abs(angle[window, 0] - target[window, 0]).max():>10.2f}")
