"""Game-only removable CAD module, two magnetic sockets and a sliding receiver (SI)."""

import json
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import cv2
import mujoco as mj
import numpy as np

from build_scene import FOVY, HERE, add, box, cylinder, s
from simulation import SIDES, TAGS

PARK = (5.625, -3.134, np.pi)
HOME = np.array([5.625, -3.580, 0.403])
# Origin is directly under the midpoint of the two guide cones, at the lowest
# vertex of the standalone module. The saved display centring is not a body pose.
CAD_OFFSET = np.array([0.0, 0.040, 0.0895])
CONE_BASE = 0.1335
RIM = 0.15723447
HEIGHT = 0.1425  # game insert face. The source assembly contains no coil layout.
DEPTH = RIM - HEIGHT
GRIPS = np.array([[-0.170, 0, HEIGHT], [0.170, 0, HEIGHT]])
# Two horizontal printed covers centred on the 43 mm silver rings in module_cad_11.
BAR_TOP = 0.1255
BACKING, INK = 0.0005, 0.00002
MARKERS = np.array([[x, 0, BAR_TOP + BACKING + INK] for x in (-0.049, 0.049)])
SIDE = 0.036
MASS = 0.160
POLES = 6
POLE_OFFSETS = np.array(
    [[0.008 * np.cos(a), 0.008 * np.sin(a), 0] for a in np.arange(POLES) * 2 * np.pi / POLES]
)
PULL_RANGE = 0.006
PULL_PER_POLE = 0.085  # game force cap in N, not a measured magnet rating
AXIS_SPAN = 0.022
# Keep the camera and both pairs of brackets together when moving them to the head.
MODULE_CAMERA_GEOMS = frozenset((14, 15, 16, 23, 24))


def pitch_matrix(angle):
    c, sn = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0, 0], [0, c, -sn], [0, sn, c]])


# Common transform between the guide cones in the standalone and fitted CAD files.
PITCH = -np.arcsin(0.108182842)
FITTED = (
    np.array([0.0000807556, 0.1729153135, 0.5108069745]) - pitch_matrix(PITCH)[:, 2] * CONE_BASE
)
# A short in-game receiver stroke keeps both shoulders within the existing limits.
STROKE = 0.024
AXIS = pitch_matrix(PITCH)[:, 1]
DOCK = FITTED + STROKE * AXIS


# Top face of the 75 x 75 x 3 mm video transmitter cover (cad_200) in the empty car.
HEAD_TOP = (
    np.array([0.0005807555514, 0.07556056395, 0.5636492184]) + 0.003 * pitch_matrix(PITCH)[:, 2]
)
CAMERA_TILT = np.deg2rad(-17.5)
RISER = 0.022
BRACKET_FOOT = np.array([0, -0.045, -0.0515])  # relative to the CAD lens face


def mount_camera(base, visuals):
    """Replace the bench camera and its collision box only for the assembly exercise."""
    mount = base.find("body[@name='camera_mount']")
    for geom in mount.findall("geom"):
        mount.remove(geom)
    origin = HEAD_TOP + [0, 0, RISER] - pitch_matrix(CAMERA_TILT) @ BRACKET_FOOT
    mount.attrib.update(pos=s(origin), euler=s([CAMERA_TILT, 0, 0]))
    # OpenCV looks along +Z with +Y down. MuJoCo looks along -Z with +Y up.
    optical = s([0, 0.0025, 0])
    mount.find("camera").attrib.update(pos=optical, xyaxes="1 0 0 0 0 1", fovy=s(FOVY))
    mount.find("site[@name='optical_cv']").attrib.update(pos=optical, xyaxes="1 0 0 0 0 -1")
    proxy = base.find("geom[@name='camera_proxy']")
    base.remove(proxy)
    proxy.attrib.update(pos="0 -.0625 0", size=".021 .0625 .023")
    mount.append(proxy)
    if not visuals:
        return
    # The original assembly hangs underneath the module. Turn the brackets up
    # from the new pedestal. Optical axes above describe the upright image.
    housing = add(mount, "body", name="head_camera_cad", quat=[0, 0, 1, 0])
    adapter = add(base, "body", name="head_adapter", pos=HEAD_TOP, euler=[PITCH, 0, 0])
    box(adapter, [0, 0, 0.002], [0.068, 0.046, 0.004], "graphite", name="head_foot")
    for x in (-0.0265, 0.0265):
        cylinder(adapter, [x, 0, 0.004], [x, 0, 0.012], 0.008, "steel")
        end = pitch_matrix(-PITCH) @ [x, 0, RISER - 0.002]
        cylinder(adapter, [x, 0, 0.009], end, 0.005, "graphite")
    box(mount, BRACKET_FOOT - [0, 0, 0.002], [0.064, 0.020, 0.004], "steel")
    cylinder(mount, [0, 0, 0], [0, 0.001, 0], 0.016, "teal")
    cylinder(mount, [0, 0.001, 0], [0, 0.0018, 0], 0.0135, "glass")
    for body in (mount, adapter):
        for geom in body.findall("geom"):
            if geom is not proxy:
                geom.attrib.update(group="1", contype="0", conaffinity="0")
    return housing


def load_visuals(assets, exterior, part, housing):
    """Reuse exact meshes from the local reference package, only in the renderer."""
    files = {}
    with ZipFile(HERE / "assets/vehicle_27_dec18.zip") as archive:
        info = json.loads(archive.read("manifest.json"))
        ref = ET.fromstring(archive.read("model.xml"))
        empty = ref.findall("worldbody/body[@name='empty']/geom")
        module = ref.findall("worldbody/body[@name='module']/geom")
        # This revision packs the chassis first, then the fixed superstructure.
        # The game already draws the running gear and both articulated arms.
        if (len(empty), len(module)) != (258, 25) or info["module"]["triangles"] != 156578:
            raise ValueError("请核对空车和移动端 CAD 版本")
        for geom in list(exterior):
            exterior.remove(geom)
        lens = np.fromstring(module[16].get("pos"), sep=" ")
        for body, geoms in [(exterior, empty[189:]), (part, module)]:
            for i, geom in enumerate(geoms):
                name = geom.get("mesh")
                file = name + ".msh"
                if file not in files:
                    files[file] = archive.read(file)
                    add(assets, "mesh", name=name, file=file, inertia="shell")
                mat = geom.get("material")
                if assets.find(f"material[@name='{mat}']") is None:
                    assets.append(ref.find(f"asset/material[@name='{mat}']"))
                geom.attrib.update(group="1", contype="0", conaffinity="0")
                if body is exterior:
                    exterior.append(geom)
                    continue
                camera_part = i in MODULE_CAMERA_GEOMS
                pos = np.fromstring(geom.get("pos"), sep=" ")
                geom.set("name", f"{'camera' if camera_part else 'module'}_cad_{i:02d}")
                geom.set("pos", s(pos - lens if camera_part else pos + CAD_OFFSET))
                (housing if camera_part else part).append(geom)
    return files


def tag_board(part, tag, m):
    box(
        part,
        m - [0, 0, INK + BACKING / 2],
        [0.048, 0.048, BACKING],
        "carrier_light",
        name=f"tag_cover_{tag}",
    )
    grid = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), tag, 6
    )
    unit = SIDE / 6
    for row, col in np.argwhere(grid == 0):
        box(
            part,
            m + [(col - 2.5) * unit, (2.5 - row) * unit, -INK / 2],
            [unit + 0.00001, unit + 0.00001, INK],
            "carrier_ink",
        )


def socket_visual(part, side, p):
    x = p[0]
    cylinder(part, [x, 0, CONE_BASE - 0.008], [x, 0, HEIGHT - 0.001], 0.0178, "graphite")
    for i, offset in enumerate(POLE_OFFSETS):
        c = p + offset
        cylinder(part, c - [0, 0, 0.002], c, 0.00365, "carrier_gold", name=f"{side}_coil_{i}")
        cylinder(part, c, c + [0, 0, 0.00006], 0.0025, "steel")


def socket_physics(root, part, side, p):
    # Hollow approximation of the 23.02 -> 26.58 mm bore. A convex hull of
    # the CAD cone would cap its opening. Keep the centre completely open.
    top, bottom = RIM, CONE_BASE
    r0, r1 = 0.02302, 0.02658
    slope = np.arctan2(r1 - r0, top - bottom)
    count = 16
    for i in range(count):
        a = i * 2 * np.pi / count
        radial = np.array([np.cos(a), np.sin(a), 0])
        normal = radial * np.cos(slope) - [0, 0, np.sin(slope)]
        centre = np.array([p[0], 0, (top + bottom) / 2]) + radial * (r0 + r1) / 2 + normal * 0.003
        add(
            part,
            "geom",
            class_="physics",
            name=f"{side}_rim_{i}",
            type="box",
            pos=centre,
            xyaxes=[*normal, -np.sin(a), np.cos(a), 0],
            size=[0.003, 0.006, 0.5 * np.hypot(top - bottom, r1 - r0)],
        )
    add(
        part,
        "geom",
        name=side + "_pad_face",
        class_="physics",
        type="cylinder",
        size=[0.0178, 0.0085],
        pos=p - [0, 0, 0.0085],
    )
    # The bench used a single oversized cylinder for the tapered magnet holder.
    # Fit its two sections to the actual 21 -> 26.7 mm CAD profile instead.
    wrist = root.find(f".//body[@name='{side}_wrist']")
    socket = wrist.find(f"geom[@name='{side}_socket']")
    tcp = np.fromstring(wrist.find(f"site[@name='{side}_tcp']").get("pos"), sep=" ")
    axis = tcp / np.linalg.norm(tcp)
    wrist.remove(socket)
    for i, (lo, hi, radius) in enumerate(
        ((0.001, 0.008, 0.0218), (0.008, 0.016, 0.0237), (0.016, 0.026, 0.0257))
    ):
        add(
            wrist,
            "geom",
            type="cylinder",
            name=f"{side}_socket_{i}",
            class_="physics",
            fromto=[*(tcp - lo * axis), *(tcp - hi * axis)],
            size=radius,
        )
    # Two points on the axis constrain tilt but leave rotation about the tool free.
    add(
        wrist,
        "site",
        name=side + "_tool_axis",
        pos=tcp - axis * AXIS_SPAN,
        size=0.001,
        rgba=[0] * 4,
    )
    add(part, "site", name=side + "_pad_axis", pos=p + [0, 0, AXIS_SPAN], size=0.001, rgba=[0] * 4)


def add_carrier(root, *, display=False, combined=False, markers=True):
    assets = root.find("asset")
    world = root.find("worldbody")
    base = world.find(".//body[@name='upper_deck']" if display else "body[@name='base']")
    housing = mount_camera(base, display or combined)
    add(assets, "material", name="carrier_ink", rgba=[0.014, 0.019, 0.022, 1], specular=0)
    add(
        assets,
        "material",
        name="carrier_gold",
        rgba=[0.97, 0.56, 0.12, 1],
        specular=0.35,
        emission=0.2,
    )
    add(
        assets, "material", name="carrier_light", rgba=[0.95, 0.98, 1, 1], emission=0.48, specular=0
    )
    numeric = root.find("custom/numeric[@name='tag_side_m']")
    if numeric is None:
        numeric = add(root.find("custom"), "numeric", name="tag_side_m")
    numeric.set("data", str(SIDE))
    dock = add(base, "body", name="carrier_dock", pos=DOCK, euler=[PITCH, 0, 0])
    add(dock, "site", name="dock_frame", size=0.001, rgba=[0] * 4)
    add(
        base,
        "site",
        name="installed_frame",
        pos=FITTED,
        euler=[PITCH, 0, 0],
        size=0.001,
        rgba=[0] * 4,
    )
    part = add(world, "body", name="carrier", pos=HOME, quat=[0, 0, 0, 1])
    add(part, "site", name="carrier_frame", size=0.001, rgba=[0] * 4)
    for side, p in zip(SIDES, GRIPS, strict=True):
        add(part, "site", name=side + "_pad", pos=p, size=0.001, rgba=[0] * 4)
        add(part, "site", name=side + "_mouth", pos=p + [0, 0, DEPTH], size=0.001, rgba=[0] * 4)
    if display:
        part.set("mocap", "true")
    files = {}
    if display or combined:
        # Bring out the dark sockets when looking directly into them.
        root.find("visual/headlight").attrib.update(ambient=".51 .52 .54", diffuse=".40 .40 .42")
        for mat in ("slate", "midnight", "graphite"):
            color = assets.find(f"material[@name='{mat}']")
            color.set(
                "rgba",
                {
                    "slate": ".37 .44 .51 1",
                    "midnight": ".17 .21 .25 1",
                    "graphite": ".20 .24 .28 1",
                }[mat],
            )
        files = load_visuals(assets, base.find("body[@name='static_exterior']"), part, housing)
        # A small support replaces the camera at the existing table contact height.
        box(part, [0, 0.017, 0.003], [0.040, 0.118, 0.006], "graphite", name="carrier_foot")
        for y, top in [(-0.025, 0.0565), (0.058, 0.0505)]:
            box(part, [0, y, (top + 0.006) / 2], [0.035, 0.012, top - 0.006], "graphite")
        for side, tag, p, m in zip(SIDES, TAGS, GRIPS, MARKERS, strict=True):
            socket_visual(part, side, p)
            if markers:
                tag_board(part, tag, m)
            x = np.sign(p[0]) * 0.05
            cylinder(dock, [x, -0.080, 0.0895], [x, -0.054, 0.0895], 0.014, "steel")
            cylinder(dock, [x, -0.054, 0.0895], [x, -0.053, 0.0895], 0.012, "teal")
        for body in (part, dock):
            for geom in body.findall("geom"):
                geom.attrib.update(group="1", contype="0", conaffinity="0")
        if display:
            return files
    add(
        dock, "inertial", mass=0.12, pos=[0, -0.065, 0.0895], diaginertia=[0.00012, 0.00037, 0.0004]
    )
    add(
        dock,
        "joint",
        name="receiver_slide",
        type="slide",
        axis=[0, 1, 0],
        range=[-STROKE, 0],
        damping=40,
    )
    add(
        root.find("actuator"),
        "position",
        name="receiver",
        joint="receiver_slide",
        kp=2400,
        ctrlrange=[-STROKE, 0],
    )
    add(part, "freejoint", name="carrier_free")
    add(part, "inertial", pos=[0, 0, 0.087], mass=MASS, diaginertia=[0.00049, 0.00165, 0.00185])
    for name, pos, size in [
        ("shoe", [0, 0.017, 0.022], [0.020, 0.059, 0.022]),
        ("case", [0, 0, 0.086], [0.078, 0.040, 0.029]),
        ("bar", [0, 0, 0.123], [0.20, 0.040, 0.0025]),
        ("nose", [0, 0.098, 0.094], [0.036, 0.060, 0.030]),
    ]:
        add(part, "geom", name="carrier_" + name, class_="physics", type="box", pos=pos, size=size)
    for side, p in zip(SIDES, GRIPS, strict=True):
        socket_physics(root, part, side, p)
    add(
        world,
        "geom",
        name="catch_floor",
        type="plane",
        class_="physics",
        size=[0, 0, 0.02],
        contype=0,
        conaffinity=4,
    )
    for geom in part.findall("geom[@class='physics']"):
        geom.set("contype", "5")
    eq = add(root, "equality")
    for side in SIDES:
        for suffix, tool, pad in [("hold", "tcp", "pad"), ("align", "tool_axis", "pad_axis")]:
            add(
                eq,
                "connect",
                name=f"{side}_{suffix}",
                site1=f"{side}_{tool}",
                site2=f"{side}_{pad}",
                active="false",
                solref=".006 1",
                solimp=".99 .999 .001",
            )
    add(
        eq,
        "weld",
        name="seated",
        site1="dock_frame",
        site2="carrier_frame",
        active="false",
        solref=".006 1",
        solimp=".99 .999 .001",
        torquescale=0.085,
    )
    return files


def display_model(path):
    root = ET.parse(path).getroot()
    files = add_carrier(root, display=True)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets=files)
