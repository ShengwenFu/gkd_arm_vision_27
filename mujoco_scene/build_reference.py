"""Pack the saved SolidWorks display triangles as a static MuJoCo reference scene."""

import argparse
import hashlib
import json
import struct
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

import mujoco as mj
import numpy as np

from build_scene import HERE, META, add
from cad_extract import ROT, Display, component_models, leaves, vehicle_group
from drive_field import read_field, display_meshes

SOURCES = HERE / "private_reference/2026-12-18"
PACKAGE = HERE / "assets/vehicle_27_dec18.zip"
REVISIONS = {
    "full": (
        "27总装(4).SLDASM",
        "e5ba9a625ba7b874aa8a9c03124265f88fa68519c1fdf459f920390bc86eacb7",
        455,
    ),
    "empty": (
        "27总装-没头(2).SLDASM",
        "21724e4992772c7590e3fe6f2bc87b6490ec405a94b780383e142c96554347c7",
        426,
    ),
    "module": (
        "移动端.SLDASM",
        "b2de9e3a0fa10fe754e9a0d75f4d1d9eda0594b914dc79fea5b66a14d5e74580",
        25,
    ),
}
# Keep the standalone file's own level frame, with the long edge across the image.
MODULE_AXES = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


# Use a hidden-by-default group for the replacement arms so opening model.xml in
# a stock MuJoCo viewer shows the saved SolidWorks assembly without overlays.
def new_arms(world, assets, bench):
    """Freeze only the replacement arm visuals in the game's saved ready pose."""
    model = mj.MjModel.from_xml_path(str(HERE / "scene.xml"))
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("ready").id)
    mj.mj_kinematics(model, data)
    meshes = set()
    for side in ("L", "R"):
        arm = bench.find(f".//body[@name='{side}_base']")
        for body in arm.iter("body"):
            pose = data.body(body.get("name"))
            for geom in body.findall("geom[@type='mesh']"):
                name = geom.get("mesh")
                if name not in meshes:
                    add(assets, "mesh", name=name, file=name + ".msh", inertia="shell")
                    meshes.add(name)
                if set(geom.attrib) - {"name", "type", "material", "mesh"}:
                    raise ValueError("请复核新版双臂的局部显示变换")
                add(
                    world,
                    "geom",
                    type="mesh",
                    mesh=name,
                    group=4,
                    material=geom.get("material"),
                    pos=pose.xpos,
                    quat=pose.xquat,
                )
    return meshes


def appearance(route, n, section):
    if section == "module":
        # SolidWorks table IDs differ in the two files. Use the same display palette.
        return {
            8: "steel",
            14: "rubber",
            17: "steel",
            20: "graphite",
            23: "slate",
            26: "slate",
            41: "graphite",
            50: "graphite",
            56: "midnight",
            59: "midnight",
        }.get(n, "porcelain")
    if route.startswith("27底盘总装"):
        return vehicle_group(route, n)[1]
    if route.startswith("机械臂-"):
        return ("porcelain", "steel", "slate", "graphite")[n % 4]
    return ("steel", "graphite", "slate", "midnight")[
        sum(map(ord, route.split("/")[-1].split("-")[0])) % 4
    ]


def pack_table(display, route, archive, assets, meshes):
    xyz, faces = display.section(route)
    start = display.sections[display.routes[route]][0].vertex_start
    normals = display.normals[start : start + len(xyz)]
    if normals.shape != xyz.shape or not np.isfinite(xyz).all() or not np.isfinite(normals).all():
        raise ValueError("无效的 CAD 显示数据")
    header = struct.pack("<4i", len(xyz), len(normals), 0, len(faces))
    data = (
        header
        + (xyz * 0.001).astype("<f4").tobytes()
        + normals.tobytes()
        + faces.astype("<i4").tobytes()
    )
    # IDs and identical names do not imply identical triangles across files.
    digest = hashlib.sha256(data).digest()
    if digest not in meshes:
        name = f"cad_{len(meshes):03d}"
        archive.writestr(name + ".msh", data)
        add(assets, "mesh", name=name, file=name + ".msh", inertia="shell")
        meshes[digest] = name
    return meshes[digest], len(faces)


def vehicle_shift(instances):
    # Verify the optional preview arms still share the mounting frames in both cars.
    frames = [
        w
        for r, _, label, w, _ in instances
        if r.startswith("机械臂-") and label == "机械臂连接固定底板-2"
    ]
    left, right = sorted(frames, key=lambda w: w[0, 3])
    shift = np.array(META["base_l"]) - ROT @ left[:3, 3]
    for frame, side in [(left, "l"), (right, "r")]:
        np.testing.assert_allclose(ROT @ frame[:3, :3], META["mount_rotation"], atol=1e-8)
        np.testing.assert_allclose(ROT @ frame[:3, 3] + shift, META["base_" + side], atol=1e-8)
    return shift


def pack_model(key, folder, world, assets, archive, meshes, colors):
    filename, expected, count = REVISIONS[key]
    raw = (folder / filename).read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if digest != expected:
        raise ValueError(f"请检查 CAD 文件版本 {filename}")
    display = Display(raw, filename)
    instances = list(leaves(component_models(raw)))
    if len(instances) != count:
        raise ValueError(f"{filename} 可见实例数量不一致")
    mobile = key == "module"
    axes = MODULE_AXES if mobile else ROT
    shift = np.zeros(3) if mobile else vehicle_shift(instances)
    group = {"full": 0, "empty": 3, "module": 5}[key]
    frame = add(world, "body", name=key)
    if not mobile:
        arms = add(frame, "body", name=key + "_arms")
    tables = {}
    triangles = 0
    low, high = np.full(3, np.inf), np.full(3, -np.inf)
    for route, n, label, w, _ in instances:
        table = display.routes[route]
        if table not in tables:
            tables[table] = pack_table(display, route, archive, assets, meshes)
        name, num = tables[table]
        triangles += num
        rot = axes @ w[:3, :3]
        pos = axes @ w[:3, 3] + shift
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, rot.ravel())
        if mobile:
            points = display.section(route)[0] @ rot.T * 0.001 + pos
            low, high = np.minimum(low, points.min(0)), np.maximum(high, points.max(0))
            colors[label] = appearance(route, n, "module")
        embedded = route.startswith("移动端-")
        tint = colors[label] if embedded else appearance(route, n, key)
        arm = route.startswith("机械臂-")
        add(
            arms if arm else frame,
            "geom",
            type="mesh",
            mesh=name,
            material=tint,
            group=group,
            pos=pos,
            quat=quat,
        )
    if mobile:
        shift = -(low + high) / 2
        frame.set("pos", " ".join(map(str, shift)))
    info = dict(
        source=filename,
        sha256=digest,
        instances=count,
        triangles=triangles,
        translation=shift.tolist(),
        axes=axes.tolist(),
    )
    if mobile:
        info["display_height"] = float(high[2] - low[2])
    return info


def field_view(world, assets, archive, info):
    # The parked view is a static composition of the two separate source files.
    # Place the centre of the orange tabletop using field.stl, not the exercise prop.
    from copy import deepcopy
    from carrier_scene import PARK

    facets = read_field()
    vertices = facets["vertices"]
    z = vertices[:, :, 2].astype(float)
    top = np.where(np.ptp(z, axis=1) < 1e-6, z[:, 0].round(4), -1)
    x = vertices[:, :, 0].mean(1)
    roof = vertices[(top == 0.403) & (x > 0)].reshape(-1, 3).astype(float)
    center = (roof.max(0) + roof.min(0)) / 2
    # Rotate the field into the parked vehicle's local coordinates for rendering.
    if not np.isclose(PARK[2], np.pi):
        raise ValueError("练习停车朝向已改变")
    field = add(world, "body", name="field", pos=[*PARK[:2], 0], quat=[0, 0, 0, 1])
    for filename, data in display_meshes(field, assets, facets, top, x).items():
        archive.writestr(filename, data)
    for geom in field.findall("geom"):
        geom.set("group", "5")
    placed = deepcopy(world.find("body[@name='module']"))
    placed.set("name", "on_table")
    offset = np.array([*(PARK[:2] - center[:2]), center[2] + info["display_height"] / 2])
    placed.set("pos", " ".join(map(str, offset + info["translation"])))
    world.append(placed)


def build(folder):
    bench = ET.parse(HERE / "scene.xml").getroot()
    root = ET.Element("mujoco", model="27 | CAD")
    add(root, "compiler", inertiafromgeom="false")
    root.append(bench.find("statistic"))
    visual = bench.find("visual")
    visual.find("global").attrib.update(
        offwidth="1440", offheight="1080", azimuth="-49", elevation="-21"
    )
    visual.find("headlight").attrib.update(ambient=".48 .49 .51", diffuse=".40 .40 .42")
    visual.find("map").attrib.update(fogstart="1.7", fogend="4")
    visual.find("quality").attrib.update(shadowsize="4096")
    add(visual, "rgba", fog=".20 .25 .30 1", haze=".20 .25 .30 1")
    root.append(visual)
    add(add(root, "default"), "geom", contype=0, conaffinity=0, density=0)
    assets = add(root, "asset")
    world = add(root, "worldbody")
    assets.extend(bench.findall("asset/material"))
    world.extend(bench.findall("worldbody/light"))
    for tint, rgb in [
        ("slate", ".37 .44 .51"),
        ("midnight", ".17 .21 .25"),
        ("graphite", ".20 .24 .28"),
    ]:
        assets.find(f"material[@name='{tint}']").set("rgba", rgb + " 1")
    add(
        assets,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=".11 .16 .21",
        rgb2=".29 .35 .42",
        width=256,
        height=1536,
    )
    add(assets, "material", name="floor", rgba=".19 .23 .28 1", specular=0)
    add(world, "geom", type="plane", material="floor", size=[0, 0, 0.1], group=2)
    with TemporaryDirectory(dir=HERE / "assets") as temp:
        dest = Path(temp) / PACKAGE.name
        with ZipFile(dest, "w", ZIP_DEFLATED, compresslevel=3) as archive:
            meshes, colors = {}, {}
            info = {
                key: pack_model(key, folder, world, assets, archive, meshes, colors)
                for key in ("module", "full", "empty")
            }
            field_view(world, assets, archive, info["module"])
            preview = add(world, "body", name="preview_arms")
            for mesh in sorted(new_arms(preview, assets, bench)):
                archive.write(HERE / "assets" / (mesh + ".msh"), mesh + ".msh")
            info["replacement_arms_sha256"] = META["arm"]["assembly_sha256"]
            ET.indent(root)
            archive.writestr("model.xml", ET.tostring(root, encoding="utf-8"))
            archive.writestr("manifest.json", json.dumps(info, ensure_ascii=False, indent=2))
        with ZipFile(dest) as z:
            model = mj.MjModel.from_xml_string(
                z.read("model.xml").decode(),
                {n: z.read(n) for n in z.namelist() if n.endswith(".msh")},
            )
            if model.nq or model.nu or model.geom_contype.any() or model.geom_conaffinity.any():
                raise ValueError("对照模型中出现了物理或控制组件")
        dest.replace(PACKAGE)
    print(info)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, nargs="?", default=SOURCES)
    build(parser.parse_args().source)
