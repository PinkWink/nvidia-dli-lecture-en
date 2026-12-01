"""Lesson 16: builds "City of Pink (Pink City)", a small city for Pinky Pro to drive around.

    ~/isaacsim/python.sh 16_pink_city/pink_city.py                 # build the city, save photos, then exit
    ~/isaacsim/python.sh 16_pink_city/pink_city.py --gui           # view it in a window
    ~/isaacsim/python.sh 16_pink_city/pink_city.py --robot --gui   # add Pinky Pro and drive it with the keyboard (W A S D)
    ~/isaacsim/python.sh 16_pink_city/pink_city.py --save work/pink_city/pink_city.usd

City dimensions (in m, origin at the center)
    Overall         3 × 3, with a 0.35 high wall around it
    Roads           0.4 wide (0.2 per lane). A ring road around the outside + a cross road in the middle
    Intersections   1 four-way in the middle, 4 three-way where the cross road meets the ring road
    Blocks          four of 0.65 × 0.65: PinkLAB headquarters · Pink Academy and a shop · park · apartments
    Logo            4 wall signs + rooftop signs on the headquarters and Pink Academy (image: pinklab_logo.png from the official repository https://github.com/pinklab-art/pinky_pro)

The roads, crosswalks and sidewalks are a single image on the ground; the walls, buildings and trees have colliders, so the lidar sees them.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(REPO, "work", "pink_city")
LOGO_SOURCES = [os.path.expanduser("~/pinky_pro/src/pinky_pro/pinky_navigation/scripts/pinklab_logo.png"),
                os.path.join(REPO, "work", "pinky_pro", "pinky_navigation", "scripts", "pinklab_logo.png")]
FONTS = ["/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"]

# ---------------------------------------------------------------- City dimensions (m)
SIZE = 3.0                    # length of one side
HALF = SIZE / 2
ROAD = 0.40                   # road width
RING = 1.05                   # distance to the center line of the ring road
RING_CORNER = 0.30            # roundness of the ring road corners (center line radius)
BLOCK_MIN, BLOCK_MAX = ROAD / 2, RING - ROAD / 2        # extent of one block side: 0.20 ~ 0.85
WALL_HEIGHT = 0.35
WALL_THICKNESS = 0.04
PX_PER_M = 800                # resolution of the floor image (1 m = 800 px)

PINK = (236, 112, 170)
DEEP_PINK = (214, 72, 140)
LIGHT_PINK = (250, 214, 228)
BLUE = (86, 110, 184)
COLOR_ASPHALT = (58, 60, 68)
COLOR_SIDEWALK = (226, 196, 210)
COLOR_WHITE = (245, 245, 245)
COLOR_YELLOW = (250, 204, 60)
COLOR_GREEN = (126, 190, 132)

# Class numbers used in the label map (Lesson 19)
LABEL_OTHER, LABEL_SIDEWALK, LABEL_ROAD, LABEL_LANE, LABEL_CROSSWALK = 0, 1, 2, 3, 4
LABEL_NAMES = ["other (buildings · walls · sky)", "sidewalk · park", "road", "center line", "crosswalk · stop line"]


# ---------------------------------------------------------------- Making the images (PIL)
def _font(size):
    from PIL import ImageFont
    for path in FONTS:
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def _logo():
    from PIL import Image
    for path in LOGO_SOURCES:
        if os.path.exists(path):
            image = Image.open(path).convert("RGBA")
            return image.crop(image.getbbox())
    return None


def make_floor(path, labels=False):
    """Floor image: sidewalk · roads · lanes · crosswalks · park grass · plaza text. The top of the image is +Y, the right is +X.

    With labels=True, draws the same shapes with "class numbers" instead of colors to make a label map (training data for Lesson 19).
    """
    from PIL import Image, ImageDraw
    n = int(SIZE * PX_PER_M)
    if labels:        # keep the color names and change only the values to class numbers
        SIDEWALK = TILE = GREEN = POND = LABEL_SIDEWALK
        ASPHALT, YELLOW, WHITE = LABEL_ROAD, LABEL_LANE, LABEL_CROSSWALK
    else:
        SIDEWALK, ASPHALT, YELLOW, WHITE, GREEN = COLOR_SIDEWALK, COLOR_ASPHALT, COLOR_YELLOW, COLOR_WHITE, COLOR_GREEN
        TILE, POND = (204, 170, 186), (150, 196, 230)
    image = Image.new("L" if labels else "RGB", (n, n), SIDEWALK)
    draw = ImageDraw.Draw(image)

    def px(x, y):
        return (x + HALF) * PX_PER_M, (HALF - y) * PX_PER_M

    def rect(x0, y0, x1, y1, color, radius=0.0):
        (a, b), (c, d) = px(min(x0, x1), max(y0, y1)), px(max(x0, x1), min(y0, y1))
        draw.rounded_rectangle([a, b, c, d], radius=radius * PX_PER_M, fill=color)

    # Sidewalk tile pattern (faint lines every 0.1 m)
    for i in range(1, int(SIZE / 0.1)):
        t = i * 0.1 * PX_PER_M
        draw.line([(t, 0), (t, n)], fill=TILE, width=3)
        draw.line([(0, t), (n, t)], fill=TILE, width=3)

    # Ring road: a rounded-rectangle ring = the outer shape minus the inner shape
    outer, inner = RING + ROAD / 2, RING - ROAD / 2
    rect(-outer, -outer, outer, outer, ASPHALT, radius=RING_CORNER + ROAD / 2)
    rect(-inner, -inner, inner, inner, SIDEWALK, radius=max(RING_CORNER - ROAD / 2, 0.02))
    for i in range(1, int(2 * inner / 0.1)):          # redraw the tile pattern on the inner sidewalk
        t = -inner + i * 0.1
        draw.line([px(t, -inner + 0.02), px(t, inner - 0.02)], fill=TILE, width=3)
        draw.line([px(-inner + 0.02, t), px(inner - 0.02, t)], fill=TILE, width=3)
    # Cross road
    rect(-ROAD / 2, -inner - 0.01, ROAD / 2, inner + 0.01, ASPHALT)
    rect(-inner - 0.01, -ROAD / 2, inner + 0.01, ROAD / 2, ASPHALT)

    # Park grass (bottom-left block) and plaza (in front of the top-right block)
    rect(-BLOCK_MAX + 0.05, -BLOCK_MAX + 0.05, -BLOCK_MIN - 0.05, -BLOCK_MIN - 0.05, GREEN, radius=0.06)
    rect(-0.62, -0.62, -0.43, -0.43, POND, radius=0.09)          # pond

    # Lanes: dashed yellow line in the middle, solid white lines at the edges
    def dashes(x0, y0, x1, y1, color=YELLOW, dash=0.08, gap=0.06, width=0.012):
        length = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        s = 0.0
        while s < length:
            e = min(s + dash, length)
            draw.line([px(x0 + ux * s, y0 + uy * s), px(x0 + ux * e, y0 + uy * e)], fill=color, width=int(width * PX_PER_M))
            s += dash + gap

    straight = RING - RING_CORNER
    for sign in (-1, 1):
        dashes(-straight, sign * RING, straight, sign * RING)       # top · bottom sides of the ring road
        dashes(sign * RING, -straight, sign * RING, straight)       # left · right sides
        dashes(0, sign * 0.36, 0, sign * (inner - 0.02))            # vertical road (left empty at the intersection · crosswalks)
        dashes(sign * 0.36, 0, sign * (inner - 0.02), 0)            # horizontal road
    r = RING_CORNER * PX_PER_M                                       # yellow curves at the corners
    for sx, sy, start in ((1, 1, 270), (-1, 1, 180), (-1, -1, 90), (1, -1, 0)):
        cx, cy = px(sx * straight, sy * straight)
        draw.arc([cx - r, cy - r, cx + r, cy + r], start, start + 90, fill=YELLOW, width=int(0.012 * PX_PER_M))

    # Crosswalks: the four directions of the central intersection
    def zebra(cx, cy, along_x):
        for k in range(5):
            o = -ROAD / 2 + 0.03 + k * 0.075
            if along_x:      # stripes that cross the horizontal road (long vertically)
                rect(cx - 0.05, cy + o, cx + 0.05, cy + o + 0.04, WHITE)
            else:
                rect(cx + o, cy - 0.05, cx + o + 0.04, cy + 0.05, WHITE)
    for sign in (-1, 1):
        zebra(sign * 0.28, 0, True)
        zebra(0, sign * 0.28, False)
        # Stop lines
        rect(sign * 0.345, -ROAD / 2 + 0.01, sign * 0.36, ROAD / 2 - 0.01, WHITE)
        rect(-ROAD / 2 + 0.01, sign * 0.345, ROAD / 2 - 0.01, sign * 0.36, WHITE)

    # Floor text: the city name on the bottom sidewalk (shows the orientation when seen from above)
    if labels:
        image.save(path)
        return
    font = _font(int(0.11 * PX_PER_M))
    text = "CITY OF PINK"
    box = draw.textbbox((0, 0), text, font=font)
    x, y = px(0, -HALF + 0.115)
    draw.text((x - (box[2] - box[0]) / 2 - box[0], y - (box[3] - box[1]) / 2 - box[1]), text, font=font, fill=DEEP_PINK)
    image.save(path)


def make_sign(path, text="CITY OF PINK", size=(1600, 400), background=COLOR_WHITE, with_logo=True, color=(40, 40, 48)):
    """Sign: PinkLAB logo + text."""
    from PIL import Image, ImageDraw
    image = Image.new("RGB", size, background)
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 0, size[0] - 1, size[1] - 1], outline=PINK, width=14)
    logo = _logo() if with_logo else None
    x = 70
    if logo is not None:
        h = int(size[1] * 0.68)
        logo = logo.resize((int(logo.width * h / logo.height), h))
        image.paste(logo, (x, (size[1] - h) // 2), logo)
        x += logo.width + 60
    font = _font(int(size[1] * 0.36))
    box = draw.textbbox((0, 0), text, font=font)
    while box[2] - box[0] > size[0] - x - 60:
        font = _font(font.size - 6)
        box = draw.textbbox((0, 0), text, font=font)
    draw.text((x + (size[0] - x - 60 - (box[2] - box[0])) / 2 - box[0], (size[1] - (box[3] - box[1])) / 2 - box[1]), text, font=font, fill=color)
    image.save(path)


def make_logo_board(path, size=(800, 800)):
    """Rooftop sign: logo only."""
    from PIL import Image
    image = Image.new("RGB", size, COLOR_WHITE)
    logo = _logo()
    if logo is not None:
        logo.thumbnail((int(size[0] * 0.8), int(size[1] * 0.8)))
        image.paste(logo, ((size[0] - logo.width) // 2, (size[1] - logo.height) // 2), logo)
    image.save(path)


def make_windows(path, wall, glass=(70, 96, 150), columns=4, rows=4, size=512):
    """Building wall image: one face with rows of windows."""
    from PIL import Image, ImageDraw
    image = Image.new("RGB", (size, size), wall)
    draw = ImageDraw.Draw(image)
    cw, ch = size / columns, size / rows
    for r in range(rows):
        for c in range(columns):
            lit = (r * 3 + c * 5) % 7 == 0
            draw.rectangle([c * cw + cw * 0.22, r * ch + ch * 0.2, (c + 1) * cw - cw * 0.22, (r + 1) * ch - ch * 0.25],
                           fill=(255, 232, 160) if lit else glass)
    image.save(path)


def make_textures(out=OUT):
    os.makedirs(out, exist_ok=True)
    files = {"floor": os.path.join(out, "floor.png"), "labels": os.path.join(out, "floor_labels.png"), "sign": os.path.join(out, "sign_city.png"),
             "sign_lab": os.path.join(out, "sign_pinklab.png"),
             "sign_hq": os.path.join(out, "sign_headquarters.png"), "sign_academy": os.path.join(out, "sign_academy.png"), "board": os.path.join(out, "logo_board.png"),
             "win_pink": os.path.join(out, "windows_pink.png"), "win_white": os.path.join(out, "windows_white.png"),
             "win_blue": os.path.join(out, "windows_blue.png")}
    make_floor(files["floor"])
    make_floor(files["labels"], labels=True)
    make_sign(files["sign"], "CITY OF PINK")
    make_sign(files["sign_lab"], "PINKLAB")
    make_sign(files["sign_hq"], "PINKLAB", size=(1200, 400))
    make_sign(files["sign_academy"], "PINK ACADEMY", size=(1600, 360), background=(255, 236, 244), with_logo=False, color=DEEP_PINK)
    make_logo_board(files["board"])
    make_windows(files["win_pink"], PINK)
    make_windows(files["win_white"], (244, 240, 242), glass=(120, 150, 200))
    make_windows(files["win_blue"], BLUE, glass=(210, 226, 250), columns=3, rows=3)
    if _logo() is None:
        print("PinkLAB logo image not found, so only the text was used. Run first:  bash 11_pinky_import/prepare_pinky.sh", flush=True)
    return files


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--robot", action="store_true", help="add Pinky Pro (drive with W A S D in the window)")
    parser.add_argument("--ros2", action="store_true", help="connect Pinky Pro to ROS 2 (subscribe to /cmd_vel, publish /scan · /odom · /tf and more)")
    parser.add_argument("--seconds", type=float, help="with --ros2, exit after this many seconds (without it, runs until Ctrl+C)")
    parser.add_argument("--start", type=float, nargs=3, metavar=("X", "Y", "YAW"), help="start position [m] and heading [deg] of the robot (default: -1.05 -0.5 90)")
    parser.add_argument("--sim-control", action="store_true", help="allow controlling the simulator through ROS 2 services (Lesson 36, together with --ros2)")
    parser.add_argument("--hide-lidar", action="store_true", help="do not draw the lidar beams in the window (keeps them out of the robot camera image — Lesson 21)")
    parser.add_argument("--save", metavar="USD", help="save the city to this path")
    parser.add_argument("--photo", metavar="DIR", default=OUT, help="folder to save the photos in")
    args = parser.parse_args()
    TEXTURES = make_textures()
    from isaacsim import SimulationApp
    if args.ros2 and "ROS_DISTRO" not in os.environ:
        print("ROS 2 environment not found. Run this first in the same terminal:  source /opt/ros/jazzy/setup.bash")
        sys.exit(1)
    # Without a window the simulation runs faster than real time. Limit it to 60 frames per second to match real time.
    if args.sim_control and "/opt/ros" in os.environ.get("LD_LIBRARY_PATH", ""):
        print("--sim-control uses the ROS 2 inside Isaac Sim. Run this first in the same terminal:  source common/isaac_ros_env.sh")
        sys.exit(1)
    app = SimulationApp({"headless": not args.gui, "extra_args": [
        "--/app/runLoops/main/rateLimitEnabled=true", "--/app/runLoops/main/rateLimitFrequency=60"]})

import numpy as np
import omni.kit.commands
import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

sys.path.insert(0, REPO)
from common.sim import Sim, new_scene, save_stage, set_pose, set_view

CITY = "/World/PinkCity"
LOOKS = CITY + "/Looks"
ROBOT_START = (-RING, -0.5, 90.0)          # left side of the ring road; starts on the center line (not the right lane), facing +Y


def rgb(color):
    return Gf.Vec3f(*[(c / 255.0) ** 2.2 for c in color])        # screen color (sRGB) → value the renderer uses


def material(stage, name, color=None, texture=None, glow=0.0, roughness=0.6):
    """OmniPBR material. With texture it applies an image; with glow it emits light (signs)."""
    path = f"{LOOKS}/{name}"
    if stage.GetPrimAtPath(path):
        return UsdShade.Material(stage.GetPrimAtPath(path))
    omni.kit.commands.execute("CreateMdlMaterialPrim", mtl_url="OmniPBR.mdl", mtl_name="OmniPBR", mtl_path=path)
    shader = UsdShade.Shader(stage.GetPrimAtPath(path + "/Shader"))
    if color is not None:
        shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(rgb(color))
    if texture is not None:
        shader.CreateInput("diffuse_texture", Sdf.ValueTypeNames.Asset).Set(texture)
    shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(roughness)
    if glow > 0.0:
        shader.CreateInput("enable_emission", Sdf.ValueTypeNames.Bool).Set(True)
        shader.CreateInput("emissive_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.0))
        if texture is not None:
            shader.CreateInput("emissive_color_texture", Sdf.ValueTypeNames.Asset).Set(texture)
        shader.CreateInput("emissive_intensity", Sdf.ValueTypeNames.Float).Set(glow)
    return UsdShade.Material(stage.GetPrimAtPath(path))


def _mesh(stage, kind, path):
    """Creates the same shape as the Create > Mesh menu and also returns its original size (x, y, z)."""
    parent = path.rsplit("/", 1)[0]
    if not stage.GetPrimAtPath(parent):
        UsdGeom.Xform.Define(stage, parent)
    omni.kit.commands.execute("CreateMeshPrimWithDefaultXform", prim_type=kind, prim_path=path,
                              select_new_prim=False, prepend_default_prim=False)
    prim = stage.GetPrimAtPath(path)
    points = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get())
    return prim, points.max(axis=0) - points.min(axis=0)


def add_shape(stage, kind, path, center, size, look, yaw=0.0, solid=True):
    """Box (Cube) · Cylinder · Cone · Sphere. size is the real size (m); with solid a collider is added."""
    prim, base = _mesh(stage, kind, path)
    set_pose(prim, translate=center, rotate_xyz=(0.0, 0.0, yaw), scale=[s / b for s, b in zip(size, base)])
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(look)
    if solid:
        UsdPhysics.CollisionAPI.Apply(prim)
        if kind != "Cube":
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")
    return prim


def add_board(stage, path, center, width, height, look, facing):
    """An upright image board. facing = angle of the side the image faces (0 = seen from +X, 90 = seen from +Y)."""
    prim, base = _mesh(stage, "Plane", path)
    # The plane starts lying flat (normal +Z). Stand it up 90° about X, then turn it about Z to face the wanted side (same method as the screen in Lesson 13).
    set_pose(prim, translate=center, rotate_xyz=(90.0, 0.0, 90.0 + facing), scale=(width / base[0], height / base[1], 1.0))
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(look)
    return prim


def add_floor(stage, texture):
    """One floor image with the roads drawn on it (3 × 3 m). Collision is handled by the ground plane of new_scene."""
    prim, base = _mesh(stage, "Plane", CITY + "/Floor")
    set_pose(prim, translate=(0.0, 0.0, 0.001), scale=(SIZE / base[0], SIZE / base[1], 1.0))
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material(stage, "Floor", texture=texture, roughness=0.8))
    return prim


def add_walls(stage, textures):
    """The 4 outer walls and one sign on each wall."""
    wall = material(stage, "Wall", color=(246, 240, 243))
    cap = material(stage, "WallCap", color=PINK)
    sign_city = material(stage, "SignCity", texture=textures["sign"], glow=220.0)
    sign_lab = material(stage, "SignPinklab", texture=textures["sign_lab"], glow=220.0)
    e = HALF + WALL_THICKNESS / 2
    long = SIZE + 2 * WALL_THICKNESS
    #        name      center      size (x, y)                  sign facing · sign material
    sides = [("North", (0, e), (long, WALL_THICKNESS), -90.0, sign_city),
             ("South", (0, -e), (long, WALL_THICKNESS), 90.0, sign_lab),
             ("East", (e, 0), (WALL_THICKNESS, long), 180.0, sign_lab),
             ("West", (-e, 0), (WALL_THICKNESS, long), 0.0, sign_city)]
    for name, (x, y), (sx, sy), facing, sign in sides:
        add_shape(stage, "Cube", f"{CITY}/Walls/{name}", (x, y, WALL_HEIGHT / 2), (sx, sy, WALL_HEIGHT), wall)
        add_shape(stage, "Cube", f"{CITY}/Walls/{name}Cap", (x, y, WALL_HEIGHT + 0.01), (sx + 0.01, sy + 0.01, 0.02), cap, solid=False)
        inward = np.array([np.cos(np.radians(facing)), np.sin(np.radians(facing))]) * (WALL_THICKNESS / 2 + 0.002)
        add_board(stage, f"{CITY}/Signs/{name}", (x + inward[0], y + inward[1], 0.19), 1.0, 0.25, sign, facing)


def add_building(stage, name, center, size, look, roof):
    """Building = a box with a window image + a thin roof plate."""
    x, y = center
    sx, sy, h = size
    add_shape(stage, "Cube", f"{CITY}/Buildings/{name}", (x, y, h / 2), (sx, sy, h), look)
    add_shape(stage, "Cube", f"{CITY}/Buildings/{name}Roof", (x, y, h + 0.008), (sx + 0.02, sy + 0.02, 0.016), roof, solid=False)


def add_roof_sign(stage, name, center, roof, width, height, look, along_x):
    """Rooftop sign: a thin upright plate with the same image on front and back. With along_x the plate is long in X (seen from south · north)."""
    x, y = center
    z = roof + 0.02 + height / 2
    frame = material(stage, "BoardFrame", color=(70, 72, 84))
    size = (width + 0.02, 0.012, height + 0.02) if along_x else (0.012, width + 0.02, height + 0.02)
    add_shape(stage, "Cube", f"{CITY}/Buildings/{name}SignFrame", (x, y, z), size, frame, solid=False)
    for k, post in enumerate((-0.4, 0.4)):
        px, py = (x + post * width, y) if along_x else (x, y + post * width)
        add_shape(stage, "Cube", f"{CITY}/Buildings/{name}SignPost{k}", (px, py, roof + 0.01), (0.012, 0.012, 0.02), frame, solid=False)
    for k, facing in enumerate((-90.0, 90.0) if along_x else (180.0, 0.0)):
        d = np.array([np.cos(np.radians(facing)), np.sin(np.radians(facing))]) * 0.008
        add_board(stage, f"{CITY}/Signs/{name}Roof{k}", (x + d[0], y + d[1], z), width, height, look, facing)


def add_tree(stage, name, x, y, height=0.22):
    trunk = material(stage, "Trunk", color=(128, 92, 70))
    leaf = material(stage, "Leaf", color=(74, 150, 96))
    add_shape(stage, "Cylinder", f"{CITY}/Park/{name}Trunk", (x, y, height * 0.25), (0.03, 0.03, height * 0.5), trunk)
    add_shape(stage, "Cone", f"{CITY}/Park/{name}Leaf", (x, y, height * 0.7), (0.13, 0.13, height * 0.7), leaf)


def add_city(stage, textures):
    """All of Pink City: floor image · walls and signs · buildings of the four blocks · park."""
    UsdGeom.Xform.Define(stage, CITY)
    add_floor(stage, textures["floor"])
    add_walls(stage, textures)
    pink = material(stage, "WindowsPink", texture=textures["win_pink"])
    white = material(stage, "WindowsWhite", texture=textures["win_white"])
    blue = material(stage, "WindowsBlue", texture=textures["win_blue"])
    roof_dark = material(stage, "RoofDark", color=(84, 86, 98))
    roof_pink = material(stage, "RoofPink", color=DEEP_PINK)
    mid = (BLOCK_MIN + BLOCK_MAX) / 2                       # center of a block: 0.525

    # Top-right block: PinkLAB headquarters (the tallest building) + rooftop sign
    add_building(stage, "Headquarters", (mid, mid), (0.42, 0.42, 0.55), pink, roof_dark)
    add_roof_sign(stage, "Headquarters", (mid, mid), 0.55 + 0.016, 0.39, 0.13, material(stage, "SignHeadquarters", texture=textures["sign_hq"], glow=300.0), along_x=True)
    logo = _mesh(stage, "Plane", f"{CITY}/Signs/HeadquartersRoofLogo")       # a logo on the roof floor too (visible when looking down from above)
    set_pose(logo[0], translate=(mid, mid + 0.09, 0.55 + 0.018), scale=(0.2 / logo[1][0], 0.2 / logo[1][1], 1.0))
    UsdShade.MaterialBindingAPI.Apply(logo[0]).Bind(material(stage, "LogoBoard", texture=textures["board"]))

    # Top-left block: two shop buildings (a low white one and a blue one)
    add_building(stage, "PinkAcademy", (-mid - 0.13, mid), (0.22, 0.46, 0.26), white, roof_pink)
    academy = material(stage, "SignAcademy", texture=textures["sign_academy"], glow=300.0)
    add_roof_sign(stage, "PinkAcademy", (-mid - 0.13, mid), 0.26 + 0.016, 0.42, 0.095, academy, along_x=False)
    add_board(stage, f"{CITY}/Signs/PinkAcademyDoor", (-mid - 0.13, mid - 0.23 - 0.002, 0.045), 0.20, 0.045, academy, -90.0)   # above the entrance on the road side
    add_building(stage, "Shop", (-mid + 0.15, mid + 0.08), (0.24, 0.30, 0.38), blue, roof_dark)

    # Bottom-right block: L-shaped apartments
    add_building(stage, "ApartmentA", (mid, -mid - 0.14), (0.48, 0.20, 0.44), white, roof_pink)
    add_building(stage, "ApartmentB", (mid + 0.14, -mid + 0.10), (0.20, 0.26, 0.32), pink, roof_dark)

    # Bottom-left block: park (five trees and a kiosk)
    for k, (x, y) in enumerate(((-0.74, -0.30), (-0.52, -0.30), (-0.30, -0.33), (-0.74, -0.74), (-0.30, -0.62))):
        add_tree(stage, f"Tree{k}", x, y, height=0.20 + 0.03 * (k % 3))
    add_building(stage, "Kiosk", (-0.33, -0.76), (0.14, 0.12, 0.13), material(stage, "Kiosk", color=LIGHT_PINK), roof_pink)

    # Adjust the light a little so the building shadows show in daylight
    light = UsdLux.DistantLight(stage.GetPrimAtPath("/World/Light"))
    light.GetIntensityAttr().Set(1500.0)
    light.CreateAngleAttr(1.5)


def save_photos(app, stage, folder):
    """Photographs the city from several directions and saves PNG files. Returns the list of saved files."""
    import omni.replicator.core as rep
    from isaacsim.core.utils.viewports import set_camera_view
    from PIL import Image
    os.makedirs(folder, exist_ok=True)
    camera = UsdGeom.Camera.Define(stage, "/World/PhotoCamera")
    camera.CreateFocalLengthAttr(24.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    render_product = rep.create.render_product(str(camera.GetPath()), (1600, 1000))
    annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    annotator.attach([render_product])
    views = {"overview": ((-2.6, -3.4, 2.9), (0.0, 0.05, 0.0)),
             "top": ((0.0, -0.01, 5.3), (0.0, 0.0, 0.0)),
             "street": ((-RING, -1.28, 0.14), (-RING, 0.6, 0.12)),
             "crossroad": ((-0.55, -0.9, 0.55), (0.25, 0.3, 0.12)),
             "north_wall": ((0.3, -0.2, 0.5), (0.0, 1.5, 0.15)),
             "headquarters": ((0.15, -0.55, 0.75), (0.5, 0.5, 0.45)),
             "academy": ((-1.45, -0.25, 0.5), (-0.6, 0.5, 0.2))}
    saved = []
    for name, (eye, target) in views.items():
        set_camera_view(eye=list(eye), target=list(target), camera_prim_path=str(camera.GetPath()))
        for _ in range(60):
            app.update()
        data = np.asarray(annotator.get_data())
        for _ in range(300):                       # at first the image is late because the textures are still loading
            if data.ndim == 3:
                break
            app.update()
            data = np.asarray(annotator.get_data())
        path = os.path.join(folder, f"pink_city_{name}.png")
        Image.fromarray(data[:, :, :3]).save(path)
        saved.append(path)
    annotator.detach()
    stage.RemovePrim("/World/PhotoCamera")
    return saved


if __name__ == "__main__":
    stage = new_scene()
    add_city(stage, TEXTURES)
    if args.robot or args.ros2:
        for folder in ("11_pinky_import", "12_pinky_sensors", "14_pinky_ros2"):
            sys.path.insert(0, os.path.join(REPO, folder))
        from import_pinky import DEFAULT_URDF, ROBOT, add_differential_controller, add_keyboard_control, find_urdf, import_pinky
        import_pinky(stage, find_urdf(DEFAULT_URDF), height=0.0)
        x, y, yaw = args.start or ROBOT_START
        set_pose(stage.GetPrimAtPath(ROBOT), translate=(x, y, 0.0), rotate_xyz=(0.0, 0.0, yaw))
        if args.ros2:                              # reuse the graphs of Lessons 14 · 15 as they are
            from isaacsim.core.utils.extensions import enable_extension
            enable_extension("isaacsim.ros2.bridge")
            enable_extension("isaacsim.robot.wheeled_robots")
            app.update()
            if args.sim_control:                   # Lesson 36: play · stop, read · move object poses through ROS 2 services
                enable_extension("isaacsim.ros2.sim_control")
                app.update()
            from pinky_ros2 import add_cmd_vel_subscriber, add_sensor_publishers, add_state_publishers
            from pinky_sensors import add_camera, add_imu, add_lidar
            add_lidar(stage, draw=args.gui and not args.hide_lidar)
            add_camera(stage)
            add_imu(stage)
            add_cmd_vel_subscriber()
            add_state_publishers()
            add_sensor_publishers()
            print(f"ROS 2 connected: ROS_DOMAIN_ID = {os.environ.get('ROS_DOMAIN_ID', '0')}, start position ({x}, {y}) heading {yaw}°", flush=True)
        else:
            add_differential_controller()
            add_keyboard_control()
    print(f"Pink City: {SIZE} × {SIZE} m, road width {ROAD} m, block {BLOCK_MAX - BLOCK_MIN:.2f} m", flush=True)
    if args.save:
        save_stage(stage, args.save)
    if args.gui:
        set_view((-2.6, -3.4, 2.9), (0.0, 0.05, 0.0))
    sim = Sim(app)
    sim.play()                                   # photos are taken while playing
    sim.run(1.0)
    if args.ros2 and not args.gui:
        try:
            if args.seconds:
                sim.run(args.seconds)
            else:
                while app.is_running():
                    app.update()
        except KeyboardInterrupt:
            pass
    elif args.gui:
        if args.robot:
            print("Click the viewport once, then drive with W (forward) S (back) A (left) D (right). Close the window to exit.", flush=True)
        sim.wait_until_closed()
    else:
        for path in save_photos(app, stage, args.photo):
            print("Photo saved:", path, flush=True)
    sim.stop()
    app.close()
