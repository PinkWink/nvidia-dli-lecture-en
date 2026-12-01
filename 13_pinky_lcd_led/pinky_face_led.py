"""Lesson 13: Show a face on the Pinky Pro screen (LCD) and light up the LED bar.

    ~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py                           # default face + green LED, saves a photo
    ~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py --face happy --led 1 0 0  # face happy, red LED
    ~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py --led 0 0 0               # LED off
    ~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py --show                    # cycles through the 8 faces and LED colors (window)
    ~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py --keyboard                # opens a window, drive with W A S D

In the URDF, the screen (screen_mount) and the LED bar (robot_lamp) are shapes only. Light and images are made with materials.
    Screen: under screen_mount, Create > Mesh > Plane → Create > Materials > OmniPBR (Albedo Map · Emissive Color Map = face PNG)
    LED   : Create > Materials > OmniPBR (Enable Emission · Emissive Color) → bound to robot_lamp/visuals with Stronger than Descendants
"""
import argparse
import os
import sys

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--face", default="basic", help="face name (work/pinky_faces/NAME.png)")
    parser.add_argument("--led", type=float, nargs=3, default=(0.0, 1.0, 0.2), metavar=("R", "G", "B"),
                        help="LED color 0 ~ 1 (0 0 0 turns it off)")
    parser.add_argument("--image", default="work/pinky_face.png", help="path to save the robot photo to")
    parser.add_argument("--show", action="store_true", help="open a window and cycle through the faces · LED colors")
    parser.add_argument("--keyboard", action="store_true", help="open a window and drive with W A S D")
    parser.add_argument("--gui", action="store_true", help="open a window (stays open after the run until you close it)")
    parser.add_argument("--save", metavar="USD", help="save the scene before Play to this path")
    args = parser.parse_args()
    app = SimulationApp({"headless": not (args.gui or args.keyboard or args.show)})

import numpy as np
import omni.kit.commands
import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdShade

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "11_pinky_import"))
from common.sim import Sim, new_scene, save_stage, set_pose, set_view
from import_pinky import DEFAULT_URDF, ROBOT, add_differential_controller, add_keyboard_control, find_urdf, import_pinky

FACES = os.path.abspath(os.path.join(HERE, "..", "work", "pinky_faces"))
SCREEN = ROBOT + "/screen_mount"
LCD = SCREEN + "/LCD"
LAMP_VISUAL = ROBOT + "/robot_lamp/visuals"
LCD_MATERIAL = "/World/Looks/LCD_Material"
LED_MATERIAL = "/World/Looks/LED_Material"
# The front glass of the screen part is at x = 0.017 in screen_mount coordinates, 57 mm wide × 41 mm high. A 4 : 3 plane goes right in front of it.
LCD_POSITION = (0.0173, 0.0, -0.0035)
LCD_SIZE = (0.052, 0.039)             # width × height [m]
LCD_BRIGHTNESS = 40.0
LED_BRIGHTNESS = 2000.0


def face_path(name):
    path = os.path.join(FACES, name + ".png")
    if not os.path.exists(path):
        names = sorted(f[:-4] for f in os.listdir(FACES)) if os.path.isdir(FACES) else []
        print(f"Face image not found: {path}")
        print("Available faces:", ", ".join(names) if names else "none → run bash 11_pinky_import/prepare_pinky.sh first")
        sys.exit(1)
    return path


def new_material(stage, path):
    """Create the same material as Create > Materials > OmniPBR and return (material, shader)."""
    omni.kit.commands.execute("CreateMdlMaterialPrim", mtl_url="OmniPBR.mdl", mtl_name="OmniPBR", mtl_path=path)
    return UsdShade.Material(stage.GetPrimAtPath(path)), UsdShade.Shader(stage.GetPrimAtPath(path + "/Shader"))


def add_screen(stage, image):
    """Screen: put a plane that can carry an image in front of the glass, and set the face image on a self-lit (Emission) material."""
    omni.kit.commands.execute("CreateMeshPrimWithDefaultXform", prim_type="Plane", prim_path=LCD,
                              select_new_prim=False, prepend_default_prim=False)
    # The plane starts lying flat like the ground (normal +Z). Rotate it upright so it faces forward (+X).
    # Written here as 90° about X → 90° about Z (USD rotateXYZ); the Orient field in the GUI shows the same rotation as (90, 90, 0).
    set_pose(stage.GetPrimAtPath(LCD), translate=LCD_POSITION, rotate_xyz=(90.0, 0.0, 90.0), scale=(*LCD_SIZE, 1.0))
    material, shader = new_material(stage, LCD_MATERIAL)
    shader.CreateInput("enable_emission", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("emissive_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.0))
    shader.CreateInput("emissive_intensity", Sdf.ValueTypeNames.Float).Set(LCD_BRIGHTNESS)
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(LCD)).Bind(material)
    set_face(stage, image)


def set_face(stage, image):
    """Change the face: set the Albedo Map and Emissive Color Map of the material to another image."""
    shader = UsdShade.Shader(stage.GetPrimAtPath(LCD_MATERIAL + "/Shader"))
    shader.CreateInput("diffuse_texture", Sdf.ValueTypeNames.Asset).Set(image)
    shader.CreateInput("emissive_color_texture", Sdf.ValueTypeNames.Asset).Set(image)


def add_led(stage, color):
    """LED bar: create an emissive material and apply it over the whole visual shape of robot_lamp."""
    material, _ = new_material(stage, LED_MATERIAL)
    # visuals is an instance, so its inner materials cannot be edited directly. Bind from outside with "Stronger than Descendants".
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(LAMP_VISUAL)).Bind(material, UsdShade.Tokens.strongerThanDescendants)
    set_led(stage, color)


def set_led(stage, color):
    """Change the LED color. (0, 0, 0) turns it off."""
    shader = UsdShade.Shader(stage.GetPrimAtPath(LED_MATERIAL + "/Shader"))
    on = max(color) > 0.0
    shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color) if on else Gf.Vec3f(0.9))
    shader.CreateInput("enable_emission", Sdf.ValueTypeNames.Bool).Set(on)
    shader.CreateInput("emissive_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("emissive_intensity", Sdf.ValueTypeNames.Float).Set(LED_BRIGHTNESS)


def save_photo(app, stage, path, eye=(0.30, 0.16, 0.17), target=(0.0, 0.0, 0.07), size=(960, 720)):
    """Save a photo of the robot, seen from the front upper left, as a PNG."""
    import omni.replicator.core as rep
    from isaacsim.core.utils.viewports import set_camera_view
    from PIL import Image
    camera = UsdGeom.Camera.Define(stage, "/World/PhotoCamera")
    camera.CreateFocalLengthAttr(35.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.005, 100.0))
    render_product = rep.create.render_product(str(camera.GetPath()), size)
    set_camera_view(eye=list(eye), target=list(target), camera_prim_path=str(camera.GetPath()))
    annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    annotator.attach([render_product])
    for _ in range(80):
        app.update()
    path = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    Image.fromarray(np.asarray(annotator.get_data())[:, :, :3]).save(path)
    annotator.detach()
    return path


if __name__ == "__main__":
    image = face_path(args.face)
    stage = new_scene()
    import_pinky(stage, find_urdf(DEFAULT_URDF))
    add_differential_controller()
    if args.keyboard:
        add_keyboard_control()
    add_screen(stage, image)
    add_led(stage, args.led)
    if args.save:
        save_stage(stage, args.save)
    if args.gui or args.keyboard or args.show:
        set_view(eye=(0.30, 0.16, 0.17), target=(0.0, 0.0, 0.07))

    led = "off" if max(args.led) <= 0 else "({:g}, {:g}, {:g})".format(*args.led)
    print(f"Screen: {LCD} — {LCD_SIZE[0] * 1000:.0f} mm wide × {LCD_SIZE[1] * 1000:.0f} mm high, face {args.face}", flush=True)
    print(f"LED   : {LAMP_VISUAL} ← {LED_MATERIAL}, color {led}", flush=True)

    sim = Sim(app)
    sim.play()
    sim.run(1.0)
    if args.keyboard:
        print("Click the viewport once, then drive with W (forward) S (backward) A (left) D (right). Close the window to finish.", flush=True)
        sim.wait_until_closed()
    elif args.show:
        faces = sorted(f[:-4] for f in os.listdir(FACES) if f.endswith(".png"))
        colors = [(1, 0, 0), (1, 0.5, 0), (1, 1, 0), (0, 1, 0), (0, 1, 1), (0, 0, 1), (1, 0, 1), (1, 1, 1)]
        print("The face and the LED color change every 2 seconds. Close the window to finish.", flush=True)
        i = 0
        while app.is_running():
            set_face(stage, os.path.join(FACES, faces[i % len(faces)] + ".png"))
            set_led(stage, colors[i % len(colors)])
            print(f"  face {faces[i % len(faces)]:<9} LED {colors[i % len(colors)]}", flush=True)
            end = sim.time + 2.0
            while app.is_running() and sim.time < end:
                app.update()
            i += 1
    else:
        print("Photo saved:", save_photo(app, stage, args.image), flush=True)
        print("Result: The screen shows the face and the LED bar is on." if max(args.led) > 0 else "Result: The screen shows the face and the LED bar is off.",
              flush=True)
        if args.gui:
            sim.wait_until_closed()
    sim.stop()
    app.close()
