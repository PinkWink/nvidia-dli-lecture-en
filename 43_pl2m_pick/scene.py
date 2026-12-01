"""Lesson 43: where the table and cups are, and the values for the pick. The simulator (pl2m_pick.py) and the ROS 2 side (pick_cup.py) both read this.

The robot stands at the origin facing +x. Coordinates are relative to where the robot started (odom = base_footprint), in m.
The table and cup positions are the values when the robot stands at the drink stand in the original (0.43 to the table edge, 0.055 from there to the cup).
"""
TABLE_TOP = {"center": (0.58, 0.0, 0.735), "size": (0.30, 0.60, 0.03)}      # top board: front edge x = 0.43, top surface z = 0.75
TABLE_LEG = {"center": (0.62, 0.0, 0.36), "size": (0.06, 0.06, 0.72)}
CUP_DIAMETER, CUP_HEIGHT = 0.05, 0.09                                        # the cup in the original worlds/booth.yaml
CUP_MASS = 0.2                                                               # assumed 200 g, as a cup with a drink in it (the original is 0.1)
CUP_FRICTION = 1.2                                                           # object friction in the original MuJoCo model
CUPS = {  # arm → (name, center, color)
    "left": ("cup_pink", (0.485, 0.15, 0.795), (0.87, 0.42, 0.65)),
    "right": ("cup_blue", (0.485, -0.15, 0.795), (0.28, 0.39, 0.68)),
}
GRASP = {  # grasp in the original warehouse_skills/config/skills.yaml
    "pre_offset_x": -0.10,     # where the approach starts: 10 cm behind the center of the cup
    "z_offset": 0.02,          # hand tip height = cup center + 2 cm (the fingers reach 3 cm below the hand tip, so this leaves 2 cm above the top board)
    "lift_z": 0.04,            # how high to lift after gripping
    "retreat_x": -0.14,        # how far to pull back after lifting
    "open": 0.044,             # how far one finger opens: fully open
    "close": 0.012,            # the close command. A 5 cm cup blocks the finger at 0.025
    "close_min": 0.016,        # stopping between these two counts as gripped
    "close_max": 0.028,
}
# hand orientation for reaching forward and gripping from the side (x, y, z, w): hand z (approach direction) → forward, y (closing direction) → left, x → down
GRASP_FORWARD = (0.0, 0.7071068, 0.0, 0.7071068)
