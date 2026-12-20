"""The supplied GKD field, in its original metre-based, Z-up world frame."""

import math
import struct

import mujoco as mj
import numpy as np

from build_scene import HERE, add

FIELD = HERE / "assets" / "field.stl"
HALF_SIZE = (6.30, 4.30)  # Outside of the enclosure, for the overhead camera.
INNER_HALF_SIZE = (6.0, 4.0)
WALL_HEIGHT = 0.42
FIELD_ONLY = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
SPAWN = (4.75, -3.0)  # Centre of the southeast floor emblem, facing +Y.
FACET = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])


def read_field():
    with FIELD.open("rb") as f:
        header = f.read(84)
        facets = np.fromfile(f, dtype=FACET)
    if (
        len(header) != 84
        or len(facets) != struct.unpack_from("<I", header, 80)[0]
        or not len(facets)
    ):
        raise ValueError(f"场地 STL 数据不完整：{FIELD}")
    vertices = facets["vertices"]
    bounds = np.array([vertices.min((0, 1)), vertices.max((0, 1))])
    if not np.allclose(
        bounds, [[-HALF_SIZE[0], -HALF_SIZE[1], -0.1], [*HALF_SIZE, WALL_HEIGHT]], atol=1e-5
    ):
        raise ValueError(f"场地尺寸与碰撞布局不符，请检查 field.stl 的单位和坐标轴：{bounds}")
    # The perimeter's thin cap was exported inside-out. Correct winding only
    # for display, without changing the original STL or any vertex position.
    cap = vertices[:, :, 2].max(1) == np.float32(WALL_HEIGHT)
    vertices[cap] = vertices[cap, ::-1]
    facets["normal"][cap] *= -1
    return facets


def visual_mesh(part, tiled):
    # Per-facet normals keep the sharp corners. One two-colour repeat spans a metre.
    points = part["vertices"].reshape(-1, 3)
    normals = np.repeat(part["normal"], 3, axis=0)
    uv = points[:, :2] if tiled else np.empty((0, 2), dtype="<f4")
    faces = np.arange(len(points), dtype="<i4")
    header = struct.pack("<4i", len(points), len(normals), len(uv), len(part))
    return header + points.tobytes() + normals.tobytes() + uv.tobytes() + faces.tobytes()


def display_meshes(world, asset, facets, top, x):
    # STL has no materials. Separate the actual inlaid markings and top faces by
    # their CAD elevations, retaining every triangle in exactly one visual mesh.
    add(
        asset,
        "texture",
        name="field_tiles",
        type="2d",
        builtin="checker",
        width=256,
        height=256,
        rgb1=[0.52, 0.58, 0.63],
        rgb2=[0.49, 0.55, 0.60],
        mark="edge",
        markrgb=[0.68, 0.76, 0.82],
    )
    add(asset, "material", name="field_floor", texture="field_tiles", specular=0.04)
    for name, rgb in {
        "field_centre": [0.24, 0.32, 0.395],
        "field_deck": [0.365, 0.435, 0.50],
        "field_rail": [0.18, 0.24, 0.305],
        "field_bridge": [0.89, 0.59, 0.21],
        "field_teal": [0.04, 0.51, 0.53],
        "field_orange": [0.87, 0.32, 0.14],
    }.items():
        add(asset, "material", name=name, rgba=[*rgb, 1], specular=0.1)
    material = np.full(len(facets), "midnight", dtype="U16")
    material[np.isin(top, [0, 0.0005])] = "field_floor"
    material[top == 0.010] = "field_centre"
    material[top == 0.200] = "field_deck"
    material[np.isin(top, [0.400, 0.420])] = "field_rail"
    material[top == 0.270] = "field_bridge"
    material[np.isin(top, [0.002, 0.011, 0.2016])] = "white"
    pads = np.isin(top, [0.003, 0.2012, 0.403])
    material[pads & (x < 0)] = "field_teal"
    material[pads & (x > 0)] = "field_orange"

    meshes = {}
    for mat in np.unique(material):
        part = facets[material == mat]
        name = "field_visual_" + mat.removeprefix("field_")
        filename = name + ".msh"
        meshes[filename] = visual_mesh(part, mat == "field_floor")
        add(asset, "mesh", name=name, file=filename, inertia="shell")
        add(
            world,
            "geom",
            name=name,
            type="mesh",
            mesh=name,
            material=mat,
            group=0,
            contype=0,
            conaffinity=0,
        )
    return meshes


def add_field(world, asset):
    facets = read_field()
    vertices = facets["vertices"]
    z = vertices[:, :, 2].astype(float)
    top = np.where(np.ptp(z, axis=1) < 1e-6, z[:, 0].round(4), -1)
    x, y, _ = vertices.mean(1).T
    meshes = display_meshes(world, asset, facets, top, x)
    add(world, "geom", type="plane", size=[0, 0, 0.05], pos=[0, 0, -0.105], material="midnight")

    # A single convex hull around field.stl would block the entire playing area.
    # The planar chassis already constrains Z. Only raised structures need contacts.
    def prism(name, mask, bottom):
        roof = np.unique(vertices[mask].reshape(-1, 3), axis=0)
        if len(roof) < 3:
            raise ValueError(f"field.stl 中缺少碰撞区域 {name}")
        floor = roof.copy()
        floor[:, 2] = bottom
        add(asset, "mesh", name=name, vertex=np.vstack((roof, floor)).ravel())
        add(world, "geom", name=name, type="mesh", mesh=name, class_="physics", conaffinity=3)

    inside = (abs(x) < INNER_HALF_SIZE[0]) & (abs(y) < INNER_HALF_SIZE[1])
    for sign in (-1, 1):
        for axis in (0, 1):
            pos = [0, 0, WALL_HEIGHT / 2]
            size = [HALF_SIZE[0], HALF_SIZE[1], WALL_HEIGHT / 2]
            pos[axis] = sign * (HALF_SIZE[axis] + INNER_HALF_SIZE[axis]) / 2
            size[axis] = (HALF_SIZE[axis] - INNER_HALF_SIZE[axis]) / 2
            add(
                world,
                "geom",
                name=f"wall_{axis}_{sign}",
                type="box",
                pos=pos,
                size=size,
                class_="physics",
                conaffinity=3,
            )

        # Split each platform on either side of the 0.8 m opening. Hulls of the
        # individual top faces preserve the chamfers at the entrances and corners.
        side = sign * x > 0
        deck = side & (top == 0.20)
        prism(f"deck_{sign}", deck & (sign * y > -3.46), 0)
        prism(f"end_{sign}", deck & (sign * y < -3.46), 0)
        prism(f"bridge_{sign}", side & (top == 0.27), 0.25)
        prism(f"corner_{sign}", side & (top == 0.403), 0.003)
        prism(f"rail_{sign}", side & inside & (top == 0.40), 0.20)
    return meshes


def follow_elevation(model, data, camera):
    """Raise the chase view smoothly when a wall lies between the camera and the base."""
    angle = math.radians(camera.azimuth)
    back = np.array([-math.cos(angle), -math.sin(angle), 0.0])
    across = np.array([-back[1], back[0], 0.0])
    nearest = 0.95
    for offset in (-0.2, 0.0, 0.2):
        origin = camera.lookat + offset * across
        distance = mj.mj_ray(model, data, origin, back, FIELD_ONLY, True, -1, None)
        if 0 <= distance < nearest:
            nearest = distance
    blend = min(1.0, (0.95 - nearest) / 0.65)
    return camera.elevation + min(0, -64 - camera.elevation) * blend**2 * (3 - 2 * blend)
