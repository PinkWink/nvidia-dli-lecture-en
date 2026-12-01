"""Small tools shared by the lesson scripts: create a new scene, simulate for a set time, read a pose.

Import this after SimulationApp is created (it uses the omni and pxr modules).
"""
import math
import os
import time

import omni.physx
import omni.timeline
import omni.usd
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics


def new_scene():
    """The scene of Lesson 3: units in meters, Z up, lights, physics scene, ground. Returns the created stage."""
    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    light = UsdLux.DistantLight.Define(stage, "/World/Light")
    light.CreateIntensityAttr(1000.0)
    light.AddRotateXYZOp().Set(Gf.Vec3f(35.0, 20.0, 0.0))     # lit at an angle so each face has a different brightness
    UsdLux.DomeLight.Define(stage, "/World/SkyLight").CreateIntensityAttr(500.0)   # ambient light so shaded faces are visible too

    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr(9.81)

    ground = UsdGeom.Plane.Define(stage, "/World/GroundPlane")   # collision surface: an infinitely wide plane
    ground.CreateAxisAttr(UsdGeom.Tokens.z)
    ground.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    slab = UsdGeom.Cube.Define(stage, "/World/GroundVisual")     # the visible slab (not related to collision)
    slab.CreateSizeAttr(1.0)
    slab.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.005))
    slab.AddScaleOp().Set(Gf.Vec3f(50.0, 50.0, 0.01))
    slab.CreateDisplayColorAttr([Gf.Vec3f(0.45, 0.47, 0.5)])
    return stage


def set_pose(prim, translate=(0.0, 0.0, 0.0), rotate_xyz=(0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0)):
    """The same three values as Transform in the Property window: Translate, Orient (angles), Scale."""
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    for name in prim.GetPropertyNames():          # remove any values a menu command already added, then add new ones
        if name.startswith("xformOp:"):
            prim.RemoveProperty(name)
    xform.AddTranslateOp().Set(Gf.Vec3d(*translate))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*rotate_xyz))
    xform.AddScaleOp().Set(Gf.Vec3f(*scale))


def pose_of(prim):
    """(x, y, z, yaw[deg]) in world coordinates. yaw is + counterclockwise (turning left) when seen from above."""
    m = omni.usd.get_world_transform_matrix(prim)
    p = m.ExtractTranslation()
    yaw = math.degrees(math.atan2(m[0][1], m[0][0]))
    return p[0], p[1], p[2], yaw


def set_view(eye, target):
    """Viewport view when a window is open: look at target from eye."""
    from isaacsim.core.utils.viewports import set_camera_view
    if os.environ.get("SIM_VIEW"):                # change the view when recording: SIM_VIEW="ex,ey,ez,tx,ty,tz"
        v = [float(x) for x in os.environ["SIM_VIEW"].split(",")]
        eye, target = v[:3], v[3:]
    set_camera_view(eye=list(eye), target=list(target))


def save_stage(stage, path):
    path = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    stage.GetRootLayer().Export(path)
    print("Scene saved:", path, flush=True)


class Sim:
    """Presses Play and advances by a set amount of physics time."""

    def __init__(self, app):
        self.app = app
        self.time = 0.0
        self.timeline = omni.timeline.get_timeline_interface()
        self._sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_step)

    def _on_step(self, dt):
        self.time += dt

    def play(self):
        for _ in range(10):
            self.app.update()
        wait = float(os.environ.get("SIM_WARMUP", "0"))      # wait until the window is fully drawn, then Play (when recording)
        start = time.time()
        while time.time() - start < wait:
            self.app.update()
        self.timeline.play()

    def run(self, seconds, every=None, report=None):
        """Advance by seconds. Calls report(time) every `every` seconds."""
        end = self.time + seconds
        next_report = self.time + every if every else None
        while self.time < end - 1e-6:
            self.app.update()
            if next_report is not None and self.time >= next_report - 1e-6:
                report(self.time)
                next_report += every

    def stop(self):
        self.timeline.stop()
        self._sub = None

    def wait_until_closed(self):
        """When a window is open: keep running until the window is closed."""
        while self.app.is_running():
            self.app.update()
