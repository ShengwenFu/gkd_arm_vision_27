"""Build the self-contained MJCF from the supplied CAD mesh bundle."""

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
META = json.loads((HERE / "assets/geometry.json").read_text())
RAD = math.pi / 180
FOCAL = 6 / 0.00345
FOVY = math.degrees(2 * math.atan(540 / FOCAL))
RANGES = [(-65, 65), (-85, 85), (-100, 95), (-95, 145)]  # Assumed bench limits in degrees.
TAG_X = {"L": -0.085, "R": 0.085}
BOARD_Y, TAG_Z, TAG_OFFSET, STANDOFF = 0.578, 0.326, 0.0042, 0.046
MARKER = 0.066
WIDTH, HEIGHT = 1440, 1080
# Illustrative game token, independent of the CAD meshes and arm kinematics.
BADGE_HOME = [0, 0.025, 0.593]


def s(a):
    if isinstance(a, (list, tuple, np.ndarray)):
        return " ".join(s(x) for x in a)
    if isinstance(a, (float, np.floating)):
        return f"{a:.10g}"
    return str(a)


def add(node, tag, **args):
    return ET.SubElement(node, tag, {k.strip("_"): s(v) for k, v in args.items()})


def box(body, pos, full, material, **attrs):
    return add(
        body, "geom", type="box", pos=pos, size=np.array(full) / 2, material=material, **attrs
    )


def cylinder(body, p0, p1, r, material, **attrs):
    return add(body, "geom", type="cylinder", fromto=[*p0, *p1], size=r, material=material, **attrs)


def collision(body, name, p0, p1, r):
    add(body, "geom", type="capsule", name=name, fromto=[*p0, *p1], size=r, class_="physics")


def appearance(body, link, side=None):
    for key in META["meshes"]:
        name, mat = key.split("_")
        if name == link:
            add(body, "geom", type="mesh", mesh=key, material=side if mat == "accent" else mat)


def arm(world, actuators, side):
    base = np.array(META["base_" + side.lower()])
    shoulder, elbow, wrist, tcp = [np.array(META[k]) for k in ("shoulder", "elbow", "wrist", "tcp")]
    pitch = np.array(META["pitch_axis"])
    normal = np.array(META["face_normal"])
    mount = add(world, "body", name=side + "_base", pos=base)
    appearance(mount, "fixed")
    # The support posts and fixed drive sit behind the yaw axis.
    add(
        mount,
        "geom",
        name=side + "_pedestal",
        pos=[0, -0.040, -0.074],
        type="box",
        size=[0.050, 0.120, 0.074],
        class_="physics",
    )
    add(
        mount,
        "geom",
        name=side + "_belt_motor",
        pos=[0, -0.108, 0.0255],
        type="cylinder",
        size=[0.0285, 0.02825],
        class_="physics",
    )
    # Approximate inertias and position servos, expressed on the joint side.
    # For the long links the inertia Y axis follows the line between pivots.
    specs = [
        (
            "yaw",
            np.zeros(3),
            [0, 0, 1],
            1.16,
            [0.008, 0, 0.074],
            [0.0027, 0.003, 0.0021],
            0.032,
            80,
            5,
            9,
        ),
        (
            "upper",
            shoulder,
            pitch,
            0.88,
            elbow * 0.63,
            [0.0072, 0.0013, 0.0072],
            0.0158,
            145,
            10,
            20,
        ),
        (
            "fore",
            elbow,
            pitch,
            0.63,
            wrist * 0.58 + [0, 0, 0.018],
            [0.0062, 0.0011, 0.0062],
            0.032,
            100,
            5,
            9,
        ),
        ("wrist", wrist, pitch, 0.26, tcp * 0.67, [0.00046, 0.00018, 0.00046], 0.006, 46, 1.9, 4),
    ]
    parent = mount
    for i, (link, pos, axis, mass, com, inertia, armature, kp, kd, torque) in enumerate(specs):
        name = f"{side}_J{i + 1}"
        b = add(parent, "body", name=f"{side}_{link}", pos=pos, gravcomp=1)
        long_axis = ([0, 1, 0], elbow, wrist, normal)[i]
        add(b, "inertial", pos=com, mass=mass, diaginertia=inertia, xyaxes=[*pitch, *long_axis])
        bounds = np.array(RANGES[i]) * RAD
        add(
            b,
            "joint",
            name=name,
            type="hinge",
            axis=axis,
            range=bounds,
            armature=armature,
            damping=0.16,
            frictionloss=0.015,
        )
        add(
            actuators,
            "position",
            name=name,
            joint=name,
            kp=kp,
            kv=kd,
            ctrlrange=bounds,
            forcerange=[-torque, torque],
        )
        appearance(b, link, side)
        if link == "yaw":
            collision(b, side + "_hub", shoulder - 0.015 * pitch, shoulder + 0.015 * pitch, 0.046)
        elif link == "upper":
            collision(b, side + "_boom", elbow * 0.18, elbow * 0.93, 0.028)
            collision(b, side + "_elbow", elbow - 0.019 * pitch, elbow + 0.019 * pitch, 0.0285)
        elif link == "fore":
            end = np.array(META["forearm_tube_end"])
            start = end - META["tube_bbox_mm"]["fore"][2] * 0.001 * np.array(
                META["forearm_direction"]
            )
            collision(b, side + "_bracket", start * 0.14, start, 0.031)
            collision(b, side + "_tube", start, end, 0.022)
            collision(
                b, side + "_wrist_motor", wrist - 0.013 * pitch, wrist + 0.013 * pitch, 0.0285
            )
        else:
            for sign, suffix in [(-1, "a"), (1, "b")]:
                edge = pitch * sign * 0.031
                collision(b, side + "_plate_" + suffix, edge, edge + 0.059 * normal, 0.009)
            # The separate magnet mesh retains its flat face and rear screw hole.
            add(
                b, "geom", name=side + "_magnet", type="mesh", mesh="magnet_alloy", material="alloy"
            )
            mag = META["magnet"]
            for suffix, front, back, radius in [
                ("tool_flange", 0.026, 0.054, 0.033),
                ("socket", mag["protrusion"], 0.026, 0.024),
                ("magnet_contact", 0.0, mag["length"], mag["radius"]),
            ]:
                add(
                    b,
                    "geom",
                    name=f"{side}_{suffix}",
                    type="cylinder",
                    zaxis=normal,
                    pos=tcp - normal * ((front + back) / 2),
                    size=[radius, (back - front) / 2],
                    class_="physics",
                )
            # Local +Z points out of the magnet, local +X follows the wrist axis.
            add(
                b,
                "site",
                name=side + "_tcp",
                pos=tcp,
                xyaxes=[*pitch, *np.cross(normal, pitch)],
                type="sphere",
                size=0.002,
                rgba=[1, 1, 1, 0],
            )
        parent = b


def inspect_angles(side):
    """Solve the default target position with the magnetic face pointing horizontally."""
    base = np.array(META["base_" + side.lower()])
    target = np.array([TAG_X[side], BOARD_Y - TAG_OFFSET - STANDOFF, TAG_Z])
    x, y, z = target - base
    shoulder, upper, fore, tip = [np.array(META[k]) for k in ("shoulder", "elbow", "wrist", "tcp")]
    lateral = sum(v[0] for v in (shoulder, upper, fore, tip))
    forward = math.sqrt(x * x + y * y - lateral * lateral)
    yaw = math.atan2(lateral, forward) - math.atan2(x, y)
    a, b, c = (np.linalg.norm(v[1:]) for v in (upper, fore, tip))
    u0, f0, t0 = (math.atan2(v[2], v[1]) for v in (upper, fore, tip))
    y = forward - shoulder[1] - c
    z -= shoulder[2]
    bend = -math.acos((y * y + z * z - a * a - b * b) / (2 * a * b))
    lift = math.atan2(z, y) - math.atan2(b * math.sin(bend), a + b * math.cos(bend))
    return [yaw, lift - u0, bend - (f0 - u0), -lift - bend - (t0 - f0)]


def marker(world, side, tag, x):
    # Upright, repositionable, generic fiducials. No official field geometry.
    b = add(world, "body", name=side + "_target", mocap="true", pos=[x, BOARD_Y, TAG_Z])
    box(b, [0, 0.017, -0.151], [0.022, 0.024, 0.285], "slate")
    box(b, [0, 0.017, -0.310], [0.108, 0.085, 0.032], "midnight")
    box(b, [0, 0.017, -0.291], [0.080, 0.061, 0.006], side)
    for dx in [-0.038, 0.038]:
        for dy in [-0.027, 0.027]:
            cylinder(b, [dx, 0.017 + dy, -0.294], [dx, 0.017 + dy, -0.29], 0.004, "steel")
    box(b, [0, 0.010, 0], [0.108, 0.017, 0.121], "midnight")
    box(b, [0, 0, 0], [0.101, 0.004, 0.114], side)
    box(b, [0, 0.019, 0.039], [0.081, 0.002, 0.008], side)
    for j in range(1 if side == "L" else 2):
        box(
            b,
            [(j - (0 if side == "L" else 0.5)) * 0.014, 0.0195, -0.001],
            [0.007, 0.002, 0.032],
            side,
        )
    box(b, [0, -0.003, 0], [0.092, 0.002, 0.092], "white")
    add(
        b,
        "geom",
        name=side + "_panel",
        type="box",
        size=[0.054, 0.011, 0.0605],
        pos=[0, 0.007, 0],
        class_="physics",
    )
    add(
        b,
        "geom",
        name=side + "_post",
        type="box",
        size=[0.011, 0.012, 0.1425],
        pos=[0, 0.017, -0.151],
        class_="physics",
    )
    grid = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), tag, 6
    )
    unit = MARKER / 6
    for r, row in enumerate(grid):
        for j, pix in enumerate(row):
            if not pix:
                box(
                    b,
                    [(j - 2.5) * unit, -0.0041, (2.5 - r) * unit],
                    [unit + 0.00001, 0.0002, unit + 0.00001],
                    "ink",
                )
    add(
        b,
        "site",
        name=f"tag_{tag}",
        pos=[0, -TAG_OFFSET, 0],
        xyaxes="1 0 0 0 0 1",
        size=0.001,
        rgba=[0, 0, 0, 0],
    )
    for dx in (-0.044, 0.044):
        for dz in (-0.051, 0.051):
            cylinder(b, [dx, -0.002, dz], [dx, -0.003, dz], 0.002, "steel")
    # Only the close-up view hides the stands to avoid obstructing the wrist.
    for geom in b.findall("geom"):
        if geom.get("class") != "physics":
            geom.set("group", "0")


def add_badge(root, asset, world, base):
    """An ornamental crystal, its display stand and an invisible mouse handle."""
    # The separate collision layer keeps the hand-operated prop out of arm tests.
    contact = dict(class_="physics", contype=2, conaffinity=2)
    dock = add(base, "body", name="badge_dock", pos=BADGE_HOME)
    for z1, z2, radius, material in [
        (-0.029, -0.019, 0.042, "slate"),
        (-0.019, -0.012, 0.054, "midnight"),
        (-0.006, -0.0005, 0.053, "graphite"),
    ]:
        cylinder(dock, [0, 0, z1], [0, 0, z2], radius, material)
    cylinder(dock, [0, 0, -0.012], [0, 0, -0.006], 0.053, "badge_lit", name="badge_ring")
    cylinder(dock, [0, 0, -0.001], [0, 0, -0.0004], 0.038, "steel")
    add(dock, "geom", name="badge_pad", type="cylinder", pos=[0, 0, -0.0055],
        size=[0.053, 0.005], **contact)

    # An eight-sided cut gem with a pointed crown. No external CAD file needed.
    vertices = [[0, 0, 0.095]]
    for r, z in ((0.039, 0.043), (0.030, 0.020)):
        for a in np.arange(8) * math.pi / 4 + math.pi / 8:
            vertices.append([r * math.cos(a), r * math.sin(a), z])
    add(asset, "mesh", name="badge_crystal", vertex=np.ravel(vertices), inertia="shell")
    token = add(world, "body", name="badge", pos=BADGE_HOME)
    add(token, "freejoint", name="badge_free")
    add(token, "inertial", pos=[0, 0, 0.032], mass=0.1, diaginertia=[0.00012, 0.00012, 0.00009])
    for z1, z2, radius, material in [
        (0, 0.005, 0.039, "steel"),
        (0.005, 0.017, 0.044, "midnight"),
        (0.017, 0.020, 0.044, "alloy"),
        (0.020, 0.025, 0.034, "graphite"),
    ]:
        cylinder(token, [0, 0, z1], [0, 0, z2], radius, material)
    add(token, "geom", type="mesh", mesh="badge_crystal", material="badge_gold")
    for a in np.arange(8) * math.pi / 4:
        box(token, [0.044 * math.cos(a), 0.044 * math.sin(a), 0.011],
            [0.001, 0.013, 0.004], "badge_gold", euler=[0, 0, a])
    add(token, "geom", name="badge_foot", type="box", pos=[0, 0, 0.010],
        size=[0.027, 0.027, 0.010], **contact)
    add(world, "body", name="badge_handle", mocap="true", pos=BADGE_HOME)
    equality = add(root, "equality")
    for name, anchor, active in [("badge_latch", "badge_dock", "true"),
                                 ("badge_hold", "badge_handle", "false")]:
        add(equality, "weld", name=name, body1=anchor, body2="badge", active=active,
            relpose="0 0 0 1 0 0 0", solref=".008 1")


def build():
    root = ET.Element("mujoco", model="GKD 27 | Dual arm bench")
    add(
        root,
        "compiler",
        angle="radian",
        meshdir="assets",
        autolimits="true",
        inertiafromgeom="false",
    )
    add(
        root,
        "option",
        timestep=0.002,
        integrator="implicitfast",
        gravity=[0, 0, -9.81],
        cone="elliptic",
        iterations=40,
    )
    add(root, "statistic", center=[0, 0.12, 0.33], extent=1.45)
    visual = add(root, "visual")
    add(visual, "global", offwidth=1600, offheight=1200, azimuth=128, elevation=-22)
    add(visual, "quality", shadowsize=2048, offsamples=4, numslices=32)
    add(visual, "map", znear=0.004, zfar=9, shadowscale=1.3, shadowclip=1.7)
    add(
        visual,
        "headlight",
        ambient=[0.425, 0.43, 0.44],
        diffuse=[0.315, 0.315, 0.315],
        specular=[0.12, 0.12, 0.12],
    )
    default = add(root, "default")
    add(default, "geom", group=2, contype=0, conaffinity=0)
    physics = add(default, "default", class_="physics")
    add(
        physics,
        "geom",
        contype=1,
        conaffinity=1,
        group=3,
        rgba=[1, 0.4, 0.02, 0],
        solref=".008 1",
        solimp=".95 .99 .001",
        friction=".8 .01 .001",
    )
    add(add(root, "custom"), "numeric", name="tag_side_m", data=MARKER)
    asset = add(root, "asset")
    add(
        asset,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=[0.46, 0.54, 0.62],
        rgb2=[0.80, 0.851, 0.89],
        width=256,
        height=1536,
    )
    for name in META["meshes"]:
        add(asset, "mesh", name=name, file=name + ".msh", inertia="shell")
    add(asset, "material", name="badge_gold", rgba="1 .55 .055 1", specular=.7,
        shininess=.48, emission=.13)
    add(asset, "material", name="badge_lit", rgba=".03 .92 .74 1", emission=.45)
    colors = {
        "L": "0.02 0.66 0.67",
        "R": "0.99 0.34 0.115",
        "porcelain": "0.79 0.83 0.87",
        "graphite": ".155 .185 .214",
        "midnight": ".095 .136 .178",
        "rubber": ".096 .109 .127",
        "slate": ".306 .362 .418",
        "steel": ".58 .65 .71",
        "alloy": ".88 .73 .49",
        "teal": ".11 .41 .46",
        "white": ".97 .975 .976",
        "ink": ".018 .022 .028",
        "glass": ".039 .125 .16",
        "line": ".565 .623 .664",
        "rim": ".28 .34 .40",
        "bed": ".676 .723 .756",
        "background": ".66 .712 .765",
    }
    for name, color in colors.items():
        add(
            asset,
            "material",
            name=name,
            rgba=color + " 1",
            specular=0.45 if name in ("steel", "graphite", "glass", "alloy") else 0.08,
            shininess=0.5 if name == "glass" else 0.26,
            emission=0.12 if name == "white" else 0.0,
        )
    world = add(root, "worldbody")
    actuators = add(root, "actuator")
    add(
        world,
        "light",
        name="key",
        type="directional",
        pos=[-0.8, 0.3, 1.65],
        dir=[0.45, -0.31, -1],
        diffuse=[0.45, 0.44, 0.42],
        specular=[0.34, 0.32, 0.3],
        castshadow="true",
    )
    add(
        world,
        "light",
        name="rim",
        type="directional",
        pos=[1, -1, 1.3],
        dir=[-0.69, 0.46, -0.85],
        diffuse=[0.245, 0.26, 0.28],
        specular=[0.3, 0.32, 0.35],
        castshadow="false",
    )
    add(world, "geom", type="plane", size=[0, 0, 0.05], pos=[0, 0, -0.043], material="background")
    box(world, [0, 0.135, -0.022], [1.32, 1.35, 0.039], "rim")
    box(
        world,
        [0, 0.135, -0.002],
        [1.31, 1.34, 0.004],
        "bed",
        contype=1,
        conaffinity=3,
        name="bench",
    )
    for i in range(-6, 7):
        box(world, [i * 0.1, 0.135, 0.00006], [0.0008, 1.30, 0.0001], "line")
        box(world, [0, i * 0.1 + 0.1, 0.00006], [1.27, 0.0008, 0.0001], "line")
    for x in (-0.628, 0.628):
        for y in (-0.5, 0.77):
            cylinder(world, [x, y, 0], [x, y, 0.0009], 0.008, "slate")
            cylinder(world, [x, y, 0.0009], [x, y, 0.0011], 0.004, "steel")
    for x, side in ((-0.17, "L"), (0.17, "R")):
        box(world, [x, 0.498, 0.00021], [0.106, 0.004, 0.0003], side)
        box(world, [x, 0.485, 0.00021], [0.003, 0.025, 0.0003], side)
    base = add(world, "body", name="base")
    appearance(base, "chassis")
    add(
        base,
        "geom",
        name="chassis_proxy",
        type="box",
        pos=[0, 0.0, 0.125],
        size=[0.2, 0.244, 0.074],
        class_="physics",
    )
    for x in [-0.23, 0.23]:
        add(
            base,
            "geom",
            name=("L" if x < 0 else "R") + "_side_proxy",
            type="box",
            pos=[x, 0.02, 0.153],
            size=[0.04, 0.235, 0.146],
            class_="physics",
        )
    # Fixed display geometry for the remaining visible assembly. Group 1 can
    # be hidden in the orbit view without changing the simulation camera.
    exterior = add(base, "body", name="static_exterior")
    appearance(exterior, "exterior")
    for geom in exterior.findall("geom"):
        geom.set("group", "1")
    cam = np.array(META["camera_front"])
    axis = np.array(META["optical_axis"])
    up = np.array(META["camera_up"])
    rig = add(base, "body", name="camera_mount", pos=cam)
    appearance(rig, "camera")
    cylinder(rig, axis * 0.0001, axis * 0.0011, 0.016, "teal")
    cylinder(rig, axis * 0.0012, axis * 0.0018, 0.0135, "glass")
    add(
        base,
        "geom",
        name="camera_proxy",
        type="box",
        pos=[0, 0.153, 0.352],
        size=[0.035, 0.052, 0.090],
        class_="physics",
    )
    add(
        rig,
        "camera",
        name="hik_cs016",
        mode="fixed",
        pos=axis * 0.0025,
        xyaxes=[*np.cross(axis, up), *up],
        fovy=FOVY,
        resolution=[WIDTH, HEIGHT],
    )
    add(
        rig,
        "site",
        name="optical_cv",
        pos=axis * 0.0025,
        xyaxes=[*np.cross(axis, up), *(-up)],
        size=0.001,
        rgba=[0, 0, 0, 0],
    )
    add(
        world,
        "camera",
        name="overview",
        pos=[1.28, -0.66, 1.02],
        xyaxes=[0.52, 0.854, 0, -0.362, 0.22, 0.906],
        fovy=39,
    )
    for side in ("L", "R"):
        arm(world, actuators, side)
    for side, tag in [("L", 17), ("R", 27)]:
        marker(world, side, tag, TAG_X[side])
    add_badge(root, asset, world, base)
    keys = add(root, "keyframe")
    for name, q in [
        ("cad", [META["arm"]["cad_yaw_rad"], 0, 0, 0] * 2),
        ("ready", np.radians([4, 27, -50, 76, -4, 27, -50, 76])),
        ("inspect", inspect_angles("L") + inspect_angles("R")),
    ]:
        add(keys, "key", name=name, qpos=[*q, *BADGE_HOME, 1, 0, 0, 0], ctrl=q)
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(HERE / "scene.xml", encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    build()
