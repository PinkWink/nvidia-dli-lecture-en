"""Lesson 38: Move the PinkLAB booth (RobotWorld 2026) built with MuJoCo into an Isaac Sim scene, and put PL-2M in it.

    ~/isaacsim/python.sh 38_pl2m_booth/make_booth.py --read-only        # only build and read the booth's MuJoCo scene file (MJCF)
    ~/isaacsim/python.sh 38_pl2m_booth/make_booth.py                    # convert and save as work/booth/booth.usd + 7 photos
    ~/isaacsim/python.sh 38_pl2m_booth/make_booth.py --gui              # view in a window
    ~/isaacsim/python.sh 38_pl2m_booth/make_booth.py --robot --gui      # view with PL-2M and 3 cups added

Booth source: src/robotworld in https://github.com/PinkWink/pinklab_robotworld2026
    booth/booth_data.json (design data) → robotworld/world.py builds the MuJoCo scene file booth.xml and the wall images (PNG).
This script reads that booth.xml and moves each shape into an Isaac Sim Prim.

    MuJoCo (MJCF)                      Isaac Sim (USD)
    geom box · cylinder · sphere       Cube · Cylinder · Sphere
    geom capsule (fromto)              Capsule (set along the line joining the two points)
    geom plane + texture               one quad Mesh + image material
    geom mesh                          Mesh
    body                               Xform
    material rgba / texture            OmniPBR material (color / image)
    camera                             Camera
    group 0 (seen by lidar · cameras)  Collider
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
SOURCE = os.path.expanduser("~/pinklab_robotworld2026")          # repository downloaded in Lesson 37
OUT = os.path.join(REPO, "work", "booth")
BOOTH = "/World/Booth"
LOOKS = "/World/Looks"
DECK = 0.02                       # thickness [m] of the original booth deck (9 × 6 m box). The deck is not moved; only its color goes on the ground (add_geom)
FLOOR_MARKS = ("pink_floor", "floor_text")      # pink strip and text that were on the deck: moved down by the removed deck (2 cm)
SPAWN = (5.3, -3.2, 0.0)          # robot start spot: between the two consultation tables (spawn in the original worlds/booth.yaml)
CUPS = [("cup_pink", (7.50, -1.72, 0.795), (0.87, 0.42, 0.65)),       # cups on the drink stand (objects in the original worlds/booth.yaml)
        ("cup_blue", (7.65, -1.72, 0.795), (0.28, 0.39, 0.68)),
        ("cup_yellow", (7.80, -1.72, 0.795), (0.95, 0.77, 0.23))]
CUP_SIZE, CUP_MASS = (0.05, 0.09), 0.2                                # diameter · height [m], mass [kg] (assumed 200 g for a filled cup. The original is 0.1)
GLOSSY = {"col_e9e8ea": 0.25}                                         # booth floor: smooth so the lights reflect (material name: roughness)
PINK, WARM, COOL = (0.87, 0.42, 0.65), (1.0, 0.93, 0.82), (0.72, 0.80, 1.0)      # PinkLAB pink · warm white · cool white
LAMP, KEY, WASH, LED, DOWN = 45000.0, 170000.0, 12000.0, 2500.0, 15000.0                # light intensity: lamps · big overhead light · pink wash · LED strips · interior lights
ROBOT_VIEWS = [("robot", (2.9, -4.5, 2.7), (5.4, -3.15, 0.45)),         # name, camera position, look-at point
               ("cups", (7.2, -2.75, 1.35), (7.65, -1.7, 0.78))]


def build_mjcf(out=OUT):
    """Build booth.xml and the wall images with the generator of the original repository. Returns the path of the built file."""
    package = os.path.join(SOURCE, "src", "robotworld")
    if not os.path.isdir(package):
        print(f"Booth source not found: {package}")
        print("Do the preparation of Lesson 37 first:  bash ~/nvidia-dli-lecture/37_pl2m_import/prepare_pl2m.sh")
        sys.exit(1)
    sys.path.insert(0, package)
    from robotworld.world import build
    os.makedirs(out, exist_ok=True)
    return str(build(out))


def numbers(text):
    return [float(v) for v in text.split()]


def read_mjcf(path):
    """Count what the scene file contains and print it."""
    root = ET.parse(path).getroot()
    geoms = list(root.iter("geom"))
    kinds = Counter(geom.get("type") for geom in geoms)
    solid = sum(1 for geom in geoms if geom.get("group") == "0")
    print(f"MuJoCo scene file: {path}", flush=True)
    print(f"{len(geoms)} shapes: " + ", ".join(f"{kind} {count}" for kind, count in kinds.most_common()), flush=True)
    print(f"Of these, {solid} are seen by lidar and cameras (group 0), {len(geoms) - solid} are decoration (group 2)", flush=True)
    print(f"{len(list(root.iter('body')))} groups (body), {len(root.findall('asset/material'))} materials "
          f"({sum(1 for m in root.findall('asset/material') if m.get('texture'))} image materials), "
          f"{len(list(root.iter('camera')))} cameras, {len(list(root.iter('light')))} lights", flush=True)
    return root


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--read-only", action="store_true", help="only build and read the MuJoCo scene file (does not start Isaac Sim)")
    parser.add_argument("--robot", action="store_true", help="add PL-2M and 3 cups and watch for 5 seconds")
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument("--save", metavar="USD", default=os.path.join(OUT, "booth.usd"), help="path to save the built scene to")
    parser.add_argument("--plain", action="store_true", help="use only the default lights (Lesson 3), without the exhibition hall lighting")
    parser.add_argument("--no-photo", action="store_true", help="do not take photos")
    parser.add_argument("--seconds", type=float, default=5.0, help="time to watch with --robot [s]")
    args = parser.parse_args()
    args.save = os.path.abspath(os.path.expanduser(args.save))
    mjcf_path = build_mjcf()
    mjcf = read_mjcf(mjcf_path)
    if args.read_only:
        sys.exit(0)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui})

import numpy as np
import omni.kit.commands
import omni.usd
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

sys.path.insert(0, REPO)
from common.sim import Sim, new_scene, pose_of, save_stage, set_pose, set_view


def rotation_from_euler(euler):
    """MJCF euler (angles applied in x → y → z order, radians) to a rotation matrix."""
    rx, ry, rz = euler
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return x @ y @ z


def rotation_from_axes(xyaxes):
    """MJCF xyaxes (x axis · y axis directions) to a rotation matrix. The z axis is perpendicular to both."""
    x = np.array(xyaxes[:3]) / np.linalg.norm(xyaxes[:3])
    y = np.array(xyaxes[3:]) - np.dot(xyaxes[3:], x) * x
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


def rotation_to(direction):
    """Rotation matrix that points the z axis along direction (to set a cylinder · capsule between two points)."""
    z = np.array(direction) / np.linalg.norm(direction)
    helper = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(helper, z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def place(prim, position, rotation=None, scale=None):
    """Give a Prim a position · rotation (matrix) · scale."""
    xform = UsdGeom.Xformable(prim)
    xform.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in position]))
    if rotation is not None:
        matrix = Gf.Matrix3d(*[float(v) for v in np.asarray(rotation).T.flatten()])     # pxr uses row vectors, so pass the transpose
        xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(matrix.ExtractRotation().GetQuat())
    if scale is not None:
        xform.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in scale]))


def color_value(rgb):
    return Gf.Vec3f(*[float(c) ** 2.2 for c in rgb])              # on-screen color (sRGB) → value the renderer uses


def make_material(stage, name, color=None, texture=None, glow=0.0, roughness=0.7):
    """OmniPBR material (same method as Lessons 13 · 16). With texture an image is applied; with glow it emits light (monitors · LEDs)."""
    path = f"{LOOKS}/{name}"
    omni.kit.commands.execute("CreateMdlMaterialPrim", mtl_url="OmniPBR.mdl", mtl_name="OmniPBR", mtl_path=path)
    shader = UsdShade.Shader(stage.GetPrimAtPath(path + "/Shader"))
    if color is not None:
        shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(color_value(color))
    if texture is not None:
        shader.CreateInput("diffuse_texture", Sdf.ValueTypeNames.Asset).Set(texture)
    shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(roughness)
    if glow > 0.0:
        shader.CreateInput("enable_emission", Sdf.ValueTypeNames.Bool).Set(True)
        shader.CreateInput("emissive_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.0) if texture else color_value(color))
        if texture is not None:
            shader.CreateInput("emissive_color_texture", Sdf.ValueTypeNames.Asset).Set(texture)
        shader.CreateInput("emissive_intensity", Sdf.ValueTypeNames.Float).Set(float(glow) * 1000.0)
    return UsdShade.Material(stage.GetPrimAtPath(path))


def add_materials(stage, mjcf):
    """Create all MJCF materials. {name: material}"""
    files = {t.get("name"): t.get("file") for t in mjcf.findall("asset/texture")}
    looks = {}
    for item in mjcf.findall("asset/material"):
        name = item.get("name")
        texture = files.get(item.get("texture"))
        if texture:
            looks[name] = make_material(stage, name, texture=texture, glow=float(item.get("emission", 0)))
        else:
            rgba = numbers(item.get("rgba", "0.5 0.5 0.5 1"))
            looks[name] = make_material(stage, name, color=rgba[:3], glow=float(item.get("emission", 0)) * 5,
                                        roughness=GLOSSY.get(name, 0.7))
    return looks


def add_quad(stage, path, half_x, half_y):
    """One quad to put an image on (center at the origin, normal +Z). The bottom left of the image is (-x, -y)."""
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([(-half_x, -half_y, 0), (half_x, -half_y, 0), (half_x, half_y, 0), (-half_x, half_y, 0)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateNormalsAttr([(0, 0, 1)] * 4)
    mesh.CreateDoubleSidedAttr(True)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set([(0, 0), (1, 0), (1, 1), (0, 1)])
    return mesh.GetPrim()


def add_geom(stage, parent, geom, looks, meshes):
    """Move one MJCF geom into one Prim. Returns None for what is not moved."""
    kind, name = geom.get("type"), geom.get("name")
    if name.startswith("hall_floor"):                 # exhibition hall floor: the ground of new_scene replaces it
        return None
    path = f"{parent}/{name}"
    size = numbers(geom.get("size", "0"))
    position = numbers(geom.get("pos", "0 0 0"))
    if name.startswith(FLOOR_MARKS):
        position[2] -= DECK
    rotation = None
    if geom.get("euler"):
        rotation = rotation_from_euler(numbers(geom.get("euler")))
    elif geom.get("xyaxes"):
        rotation = rotation_from_axes(numbers(geom.get("xyaxes")))
    if geom.get("fromto"):                            # cylinder · capsule joining two points
        ends = np.array(numbers(geom.get("fromto")))
        start, end = ends[:3], ends[3:]
        position, rotation, length = (start + end) / 2, rotation_to(end - start), float(np.linalg.norm(end - start))
    if name.startswith("booth_floor"):                # booth deck: one colored quad instead of a box. The robot drives on the hall floor
        prim = add_quad(stage, path, size[0], size[1])
        place(prim, (position[0], position[1], 0.002))
        kind = "plane"
    elif kind == "box":
        prim = UsdGeom.Cube.Define(stage, path).GetPrim()
        UsdGeom.Cube(prim).CreateSizeAttr(1.0)
        place(prim, position, rotation, scale=[2 * v for v in size])          # MJCF size is the half size
    elif kind == "sphere":
        prim = UsdGeom.Sphere.Define(stage, path).GetPrim()
        UsdGeom.Sphere(prim).CreateRadiusAttr(size[0])
        place(prim, position)
    elif kind in ("cylinder", "capsule"):
        shape = (UsdGeom.Cylinder if kind == "cylinder" else UsdGeom.Capsule).Define(stage, path)
        shape.CreateAxisAttr("Z")
        shape.CreateRadiusAttr(size[0])
        shape.CreateHeightAttr(length if geom.get("fromto") else 2 * size[1])
        prim = shape.GetPrim()
        place(prim, position, rotation)
    elif kind == "plane":
        prim = add_quad(stage, path, size[0], size[1])
        place(prim, position, rotation)
    elif kind == "mesh":
        points, faces, uvs = meshes[geom.get("mesh")]
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr([tuple(p) for p in points])
        mesh.CreateFaceVertexCountsAttr([3] * (len(faces) // 3))
        mesh.CreateFaceVertexIndicesAttr(faces)
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateSubdivisionSchemeAttr("none")
        if uvs:
            st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
            st.Set([(u, 1.0 - v) for u, v in uvs])                  # in MuJoCo the top of the image is v = 0
        prim = mesh.GetPrim()
        place(prim, position, rotation)
    else:
        return None
    if geom.get("material") in looks:
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(looks[geom.get("material")])
    if geom.get("group") == "0" and kind not in ("plane", "mesh"):      # seen by lidar · cameras → collider
        UsdPhysics.CollisionAPI.Apply(prim)
    return prim


def add_cameras(stage, mjcf):
    """Move the viewpoints set by the designer into Cameras. MuJoCo and USD cameras both look toward -z."""
    paths = []
    for item in mjcf.iter("camera"):
        camera = UsdGeom.Camera.Define(stage, f"{BOOTH}/Cameras/{item.get('name')}")
        camera.CreateHorizontalApertureAttr(36.0)
        camera.CreateVerticalApertureAttr(20.25)
        camera.CreateFocalLengthAttr(10.125 / math.tan(math.radians(float(item.get("fovy", 45))) / 2))     # vertical field of view
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))
        place(camera.GetPrim(), numbers(item.get("pos")), rotation_from_axes(numbers(item.get("xyaxes"))))
        paths.append(str(camera.GetPath()))
    return paths


def add_booth(stage, mjcf):
    """Create the contents of booth.xml under /World/Booth. Returns the camera paths.

    The original booth deck (2 cm thick) is not moved. The booth floor is level with the aisle, and the robot drives on the hall floor (the ground of new_scene).
    """
    looks = add_materials(stage, mjcf)
    meshes = {}
    for item in mjcf.findall("asset/mesh"):
        points = np.array(numbers(item.get("vertex"))).reshape(-1, 3)
        uvs = np.array(numbers(item.get("texcoord"))).reshape(-1, 2).tolist() if item.get("texcoord") else None
        meshes[item.get("name")] = (points, [int(v) for v in item.get("face").split()], uvs)
    UsdGeom.Xform.Define(stage, BOOTH)
    UsdGeom.Gprim(stage.GetPrimAtPath("/World/GroundVisual")).GetDisplayColorAttr().Set([color_value((0.34, 0.34, 0.36))])   # hall floor color
    world = mjcf.find("worldbody")
    count = Counter()
    UsdGeom.Scope.Define(stage, f"{BOOTH}/Parts")
    for geom in world.findall("geom"):                         # shapes placed on their own, such as walls · furniture
        prim = add_geom(stage, f"{BOOTH}/Parts", geom, looks, meshes)
        count[geom.get("type") if prim else "not moved"] += 1
    UsdGeom.Scope.Define(stage, f"{BOOTH}/People")
    for body in world.findall("body"):                         # people · robot models: groups of several shapes
        group = UsdGeom.Xform.Define(stage, f"{BOOTH}/People/{body.get('name')}")
        place(group.GetPrim(), numbers(body.get("pos")), rotation_from_euler(numbers(body.get("euler", "0 0 0"))))
        for geom in body.findall("geom"):
            prim = add_geom(stage, str(group.GetPath()), geom, looks, meshes)
            count[geom.get("type") if prim else "not moved"] += 1
    cameras = add_cameras(stage, mjcf)
    for name, eye, target in ROBOT_VIEWS:                       # two viewpoints used when the robot is added
        camera = UsdGeom.Camera.Define(stage, f"{BOOTH}/Cameras/{name}")
        camera.CreateFocalLengthAttr(24.0)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))
    colliders = sum(1 for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.CollisionAPI) and str(prim.GetPath()).startswith(BOOTH))
    print(f"Shapes moved: " + ", ".join(f"{kind} {n}" for kind, n in count.most_common()), flush=True)
    print(f"{len(looks)} materials, {len(cameras)} cameras, {colliders} colliders", flush=True)
    return cameras


def add_spot(stage, path, position, aim, intensity, color=WARM, cone=50.0, radius=0.04):
    """Light that shines in one direction only (spotlight): Sphere Light + the Cone of Shaping. aim = direction of the light."""
    light = UsdLux.SphereLight.Define(stage, path)
    light.CreateRadiusAttr(radius)
    light.CreateNormalizeAttr(True)                 # so the brightness does not depend on the size of the light
    light.CreateIntensityAttr(intensity)
    light.CreateColorAttr(Gf.Vec3f(*color))
    shaping = UsdLux.ShapingAPI.Apply(light.GetPrim())
    shaping.CreateShapingConeAngleAttr(cone)
    shaping.CreateShapingConeSoftnessAttr(0.4)
    place(light.GetPrim(), position, rotation_to(-np.array(aim, dtype=float)))       # a light shines toward its own -Z
    return light


def add_tube(stage, name, start, end, intensity, color=PINK, radius=0.012):
    """LED strip: a thin glowing cylinder between two points (what you see) + a Cylinder Light (what lights the surroundings)."""
    start, end = np.array(start, dtype=float), np.array(end, dtype=float)
    length, center = float(np.linalg.norm(end - start)), (start + end) / 2
    along_x = rotation_to(end - start) @ np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]])     # so its own X axis joins the two points
    light = UsdLux.CylinderLight.Define(stage, f"{BOOTH}/Lights/{name}")
    light.CreateLengthAttr(length)
    light.CreateRadiusAttr(radius)
    light.CreateNormalizeAttr(True)
    light.CreateIntensityAttr(intensity)
    light.CreateColorAttr(Gf.Vec3f(*color))
    place(light.GetPrim(), center, along_x)
    tube = UsdGeom.Cylinder.Define(stage, f"{BOOTH}/Leds/{name}")
    tube.CreateAxisAttr("Z")
    tube.CreateRadiusAttr(radius)
    tube.CreateHeightAttr(length)
    place(tube.GetPrim(), center, rotation_to(end - start))
    UsdShade.MaterialBindingAPI.Apply(tube.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(f"{LOOKS}/led_{'pink' if color == PINK else 'white'}")))


def add_ribbon(stage, name, points, drop=0.035):
    """Glowing ribbon that follows the bottom edge of the wavy sign (quads joining the points)."""
    mesh = UsdGeom.Mesh.Define(stage, f"{BOOTH}/Leds/{name}")
    vertices, counts, indices = [], [], []
    for x, y, z in points:
        vertices += [(float(x), float(y), float(z)), (float(x), float(y), float(z) - drop)]
    for i in range(len(points) - 1):
        counts.append(4)
        indices += [2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1]
    mesh.CreatePointsAttr(vertices)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateSubdivisionSchemeAttr("none")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(f"{LOOKS}/led_white")))


def add_lights(stage, mjcf):
    """Exhibition hall lighting: dark hall + 12 booth lamps + a big overhead light + LED strips. Returns the number of lights created."""
    UsdLux.DistantLight(stage.GetPrimAtPath("/World/Light")).GetIntensityAttr().Set(180.0)        # keep the whole hall dark
    sky = UsdLux.DomeLight(stage.GetPrimAtPath("/World/SkyLight"))
    sky.GetIntensityAttr().Set(220.0)
    sky.CreateColorAttr(Gf.Vec3f(*COOL))
    hall = make_material(stage, "hall_floor", color=(0.20, 0.20, 0.22), roughness=0.22)             # smooth hall floor
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/World/GroundVisual")).Bind(hall)
    make_material(stage, "led_pink", color=PINK, glow=12.0)
    make_material(stage, "led_white", color=(1.0, 0.92, 0.96), glow=10.0)
    UsdGeom.Scope.Define(stage, f"{BOOTH}/Lights")
    UsdGeom.Scope.Define(stage, f"{BOOTH}/Leds")
    count = 0
    for geom in mjcf.iter("geom"):                              # lamps of the design (3 on the wall · 4 back wall · 5 wave sign): a light at each glowing disc
        if geom.get("name").startswith("lamp_glow"):
            position, yaw = numbers(geom.get("pos")), numbers(geom.get("euler"))[2]
            out = (math.cos(yaw), math.sin(yaw))                # direction the lamp arm extends from the wall
            add_spot(stage, f"{BOOTH}/Lights/{geom.get('name')}", position, (-0.38 * out[0], -0.38 * out[1], -1.0), LAMP)
            count += 1
    add_spot(stage, f"{BOOTH}/Lights/booth_key", (4.5, -3.0, 9.0), (0.0, 0.0, -1.0), KEY, color=(1.0, 0.97, 0.94), cone=38.0, radius=0.3)
    for k, (x, y) in enumerate([(1.3, -4.5), (3.2, -4.6), (3.2, -1.6), (5.6, -1.2), (6.3, -3.2), (6.4, -4.9), (8.2, -4.2)]):
        add_spot(stage, f"{BOOTH}/Lights/down_{k}", (x, y, 4.4), (0.0, 0.0, -1.0), DOWN, cone=58.0)       # lights shining down into the booth
        count += 1
    wave = next(item for item in mjcf.findall("asset/mesh") if len(item.get("vertex").split()) > 1500)   # side face of the wave sign
    points = np.array(numbers(wave.get("vertex"))).reshape(-1, 3)
    edge = [p for p in points[:226] if abs(p[2] - points[:, 2].min()) < 1e-6]         # bottom edge of one face
    add_ribbon(stage, "wave_led", edge)
    for k, i in enumerate(range(12, len(edge), 22)):            # pink wash falling below the sign
        add_spot(stage, f"{BOOTH}/Lights/wave_wash_{k}", (edge[i][0], edge[i][1], edge[i][2] - 0.05), (0.0, 0.0, -1.0), WASH, color=PINK, cone=60.0)
        count += 1
    tubes = [("fascia_led", (2.2, 0.02, 3.69), (7.3, 0.02, 3.69), PINK),            # under the front fascia
             ("pillar_led_a", (7.55, 0.01, 0.05), (7.55, 0.01, 4.45), (1.0, 0.92, 0.96)),   # two strips on the pillar edges
             ("pillar_led_b", (7.55, -0.91, 0.05), (7.55, -0.91, 4.45), (1.0, 0.92, 0.96)),
             ("desk_led_a", (7.52, -6.02, 0.06), (8.98, -6.02, 0.06), PINK),        # under the info desk
             ("desk_led_b", (9.02, -4.52, 0.06), (9.02, -5.98, 0.06), PINK)]
    for name, start, end, color in tubes:
        add_tube(stage, name, start, end, LED, color)
    return count + 1 + len(tubes)


def add_cups(stage):
    """Three cups on the drink stand (cylinders: 5 cm diameter, 9 cm high, 200 g). The objects to pick in later lessons."""
    UsdGeom.Scope.Define(stage, "/World/Cups")
    for name, center, color in CUPS:
        cup = UsdGeom.Cylinder.Define(stage, f"/World/Cups/{name}")
        cup.CreateAxisAttr("Z")
        cup.CreateRadiusAttr(CUP_SIZE[0] / 2)
        cup.CreateHeightAttr(CUP_SIZE[1])
        cup.CreateDisplayColorAttr([color_value(color)])
        place(cup.GetPrim(), center)
        UsdPhysics.CollisionAPI.Apply(cup.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(cup.GetPrim())
        UsdPhysics.MassAPI.Apply(cup.GetPrim()).CreateMassAttr(CUP_MASS)


def save_photos(app, stage, cameras, folder):
    """Take one photo per design viewpoint and save it as PNG."""
    import omni.replicator.core as rep
    from PIL import Image
    os.makedirs(folder, exist_ok=True)
    saved = []
    for camera in cameras:
        render_product = rep.create.render_product(camera, (1600, 900))
        annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        annotator.attach([render_product])
        data = np.zeros(0)
        for _ in range(400):                       # at first the frame arrives late while the images (textures) load
            app.update()
            data = np.asarray(annotator.get_data())
            if data.ndim == 3 and _ > 90:
                break
        path = os.path.join(folder, f"booth_{camera.rsplit('/', 1)[1]}.png")
        Image.fromarray(data[:, :, :3]).save(path)
        saved.append(path)
        annotator.detach()
        render_product.destroy()
    return saved


if __name__ == "__main__":
    stage = new_scene()
    cameras = add_booth(stage, mjcf)
    if not args.plain:
        print(f"{add_lights(stage, mjcf)} lights (lamps 12 · big overhead light 1 · interior lights 7 · pink wash 5 · LED strips 5)", flush=True)
        import carb
        settings = carb.settings.get_settings()
        settings.set("/rtx/post/lensFlares/enabled", True)           # make bright areas glow (Bloom)
        settings.set("/rtx/post/lensFlares/flareScale", 0.12)
        settings.set("/rtx/reflections/enabled", True)               # so the lights reflect on the floor
        settings.set("/rtx/indirectDiffuse/enabled", True)           # light bounced off the walls
    if args.robot:
        sys.path.insert(0, os.path.join(REPO, "37_pl2m_import"))
        from import_pl2m import BODY, find_urdf, import_pl2m
        robot = import_pl2m(stage, find_urdf(os.path.join(REPO, "work", "pl2m", "pl2m.urdf")))
        set_pose(robot, translate=(SPAWN[0], SPAWN[1], 0.05))
        add_cups(stage)
    save_stage(stage, args.save)
    if args.gui:
        set_view(eye=(10.6, -11.4, 9.2), target=(4.3, -3.0, 0.8))
    sim = Sim(app)
    if not args.no_photo:
        from isaacsim.core.utils.viewports import set_camera_view
        for name, eye, target in ROBOT_VIEWS:
            set_camera_view(eye=list(eye), target=list(target), camera_prim_path=f"{BOOTH}/Cameras/{name}")
        wanted = [f"{BOOTH}/Cameras/{name}" for name, _, _ in ROBOT_VIEWS] if args.robot else cameras
        if os.environ.get("BOOTH_VIEWS"):          # when tuning the lights: take only a few (e.g. BOOTH_VIEWS="bird1 studio")
            wanted = [f"{BOOTH}/Cameras/{name}" for name in os.environ["BOOTH_VIEWS"].split()]
        sim.play()                                 # photos are taken during Play
        sim.run(1.0)
        for path in save_photos(app, stage, wanted, os.path.join(os.path.dirname(args.save), "photos")):
            print("Photo saved:", path, flush=True)
    if args.robot:
        body = stage.GetPrimAtPath(BODY)
        cups = [stage.GetPrimAtPath(f"/World/Cups/{name}") for name, _, _ in CUPS]
        sim.play()
        sim.run(1.0)                               # until it settles on the ground
        start, (x0, y0, z0, yaw0) = sim.time, pose_of(body)
        print(f"{'time[s]':>8} {'robot x':>8} {'y':>8} {'z':>8} {'yaw[°]':>8}   cup height[m]", flush=True)

        def report(time):
            x, y, z, yaw = pose_of(body)
            heights = " ".join(f"{pose_of(cup)[2]:.3f}" for cup in cups)
            print(f"{time - start:8.1f} {x:8.3f} {y:8.3f} {z:8.3f} {round(yaw, 1) + 0.0:8.1f}   {heights}", flush=True)

        report(start)
        sim.run(args.seconds, every=1.0, report=report)
        x, y, z, yaw = pose_of(body)
        print(f"Result: in {args.seconds:g} s the robot moved {math.hypot(x - x0, y - y0) * 1000:.1f} mm and turned {yaw - yaw0:+.2f}°.", flush=True)
    if args.gui:
        sim.play()
        sim.wait_until_closed()
    sim.stop()
    app.close()
