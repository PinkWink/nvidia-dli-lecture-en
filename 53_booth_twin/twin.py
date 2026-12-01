"""Lesson 53: Calculations used in the digital twin of the booth. The robot's paths · distance to objects · the stack of boxes.

Imported inside Isaac Sim (where pxr exists): review.py calls the functions of this file in turn.
"""
import json
import os
import random

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
PATHS = os.path.join(HERE, "paths", "pl2m_paths.json")            # the paths the robot actually took (logs of Lessons 44 · 46)
ROBOT_HALF_WIDTH = 0.32                                           # half the width the robot occupies [m] (Nav2 settings of Lesson 44: the y of footprint)
ROBOT_HEIGHT = 1.30                                               # anything above this height does not touch the robot [m]
BOX = (0.40, 0.30, 0.25)                                          # size of one box to stack (x, y, z) [m]
BOX_MASS = 3.0                                                    # weight of one box [kg]
STACK = "/World/Proposal/stack"                                   # where the stack of boxes under review is placed


def load_paths(file=PATHS):
    """The recorded paths: {name: (N, 2) array}. Booth coordinates x y [m]."""
    with open(file) as source:
        return {name: np.array(points) for name, points in json.load(source)["paths"].items()}


def draw_paths(stage, paths, color=(0.1, 0.45, 0.95), where="/World/Paths"):
    """Draws the paths as lines on the ground. They are for viewing only and have nothing to do with physics."""
    stage.RemovePrim(where)
    UsdGeom.Scope.Define(stage, where)
    for name, points in paths.items():
        curve = UsdGeom.BasisCurves.Define(stage, f"{where}/{name}")
        curve.CreateTypeAttr("linear")
        curve.CreatePointsAttr([Gf.Vec3f(float(x), float(y), 0.03) for x, y in points])
        curve.CreateCurveVertexCountsAttr([len(points)])
        curve.CreateWidthsAttr([0.05])
        curve.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def footprints(stage, root, top=ROBOT_HEIGHT):
    """The rectangle each collider under root casts on the ground: [(name, (x min, y min), (x max, y max))]. Anything floating above the robot's height is left out.

    Names are grouped by the item right under root (one piece of furniture is made of several colliders).
    """
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
    found = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        low, high = box.GetMin(), box.GetMax()
        if box.IsEmpty() or low[2] > top or high[2] < 0.02:               # floating overhead, lying flat on the ground
            continue
        name = str(prim.GetPath())[len(root) + 1:]
        found.append((name, (low[0], low[1]), (high[0], high[1])))
    return found


def clearance(paths, shapes):
    """For each object, the closest distance to a path [m]: {name: (distance, name of that path)}. The distance is from the path center line to the object's rectangle."""
    nearest = {}
    for name, low, high in shapes:
        for path, points in paths.items():
            dx = np.maximum(np.maximum(low[0] - points[:, 0], 0.0), points[:, 0] - high[0])
            dy = np.maximum(np.maximum(low[1] - points[:, 1], 0.0), points[:, 1] - high[1])
            distance = float(np.min(np.hypot(dx, dy)))                    # distance from the points to the rectangle
            if name not in nearest or distance < nearest[name][0]:
                nearest[name] = (distance, path)
    return nearest


def nearest_shape(shapes, others):
    """The closest pair between the rectangles of shapes and those of others: (distance [m], name on the others side). 0 if they overlap."""
    best = (float("inf"), None)
    for _, low, high in shapes:
        for name, other_low, other_high in others:
            dx = max(other_low[0] - high[0], low[0] - other_high[0], 0.0)
            dy = max(other_low[1] - high[1], low[1] - other_high[1], 0.0)
            best = min(best, (float(np.hypot(dx, dy)), name))
    return best


def add_stack(stage, x, y, layers, jitter=0.0, seed=0, where=STACK):
    """Stacks boxes layers high at (x, y). With jitter [m], each layer is shifted sideways by up to that much and turned by up to ±15° (a carelessly made stack).

    It is written to the layer being edited. To put the proposal in a separate layer, change the edit target before calling (review.py).
    """
    stage.RemovePrim(where)
    UsdGeom.Xform.Define(stage, where)
    rng = random.Random(seed)
    for layer in range(layers):
        box = UsdGeom.Cube.Define(stage, f"{where}/box_{layer + 1}")
        box.CreateSizeAttr(1.0)
        box.CreateDisplayColorAttr([Gf.Vec3f(0.80, 0.62, 0.42)])
        shift = (rng.uniform(-jitter, jitter), rng.uniform(-jitter, jitter)) if layer else (0.0, 0.0)
        box.AddTranslateOp().Set(Gf.Vec3d(x + shift[0], y + shift[1], BOX[2] * (layer + 0.5) + 0.002 * (layer + 1)))
        box.AddRotateZOp().Set(rng.uniform(-15.0, 15.0) if jitter and layer else 0.0)
        box.AddScaleOp().Set(Gf.Vec3f(*BOX))
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(box.GetPrim())
        UsdPhysics.MassAPI.Apply(box.GetPrim()).CreateMassAttr(BOX_MASS)
    return where


def box_states(stage, where=STACK):
    """For each box: (name, x, y, height of its center)."""
    states = []
    for box in stage.GetPrimAtPath(where).GetChildren():
        x, y, z = UsdGeom.Xformable(box).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        states.append((box.GetName(), x, y, z))
    return states


def fallen(before, after, drop=0.05, slide=0.10):
    """Boxes that left the place they were stacked: dropped more than 5 cm or moved sideways more than 10 cm. [(name, height before, height after, sideways distance)]"""
    moved = []
    for (name, x0, y0, z0), (_, x1, y1, z1) in zip(before, after):
        side = float(np.hypot(x1 - x0, y1 - y0))
        if z0 - z1 > drop or side > slide:
            moved.append((name, z0, z1, side))
    return moved
