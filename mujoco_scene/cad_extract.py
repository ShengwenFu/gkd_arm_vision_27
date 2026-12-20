"""Build the bench meshes from the vehicle assembly and the complete single-arm ZIP."""

import argparse
import hashlib
import json
import struct
import xml.etree.ElementTree as ET
import zlib
from collections import defaultdict
from pathlib import Path
from zipfile import ZipFile

import fast_simplification
import numpy as np
import sldkit

HERE = Path(__file__).resolve().parent
ASSETS = HERE / "assets"
# SolidWorks (X, Y, Z) -> bench (X right, Y forward, Z up), metres.
ROT = np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]])
# Model IDs and rigid groups are specific to these saved SolidWorks revisions.
VEHICLE_SHA = "348260e9a4fa20f8eb2f088107a831740339cfdba383a422f0365da91251d7ec"
ARM_SHA = "b7e3185f158d73a7227f5e3206cb149f35fd12c2a06021d550374b69f556fb29"
MAGNET_SHA = "ab498099d12749989cee16d99e1390b91744a1c16924e7eccf12579a3204f65d"


def component_models(data):
    name = b"swXmlContents/COMPINSTANCETREE"
    token = bytes((x >> 4) | ((x & 15) << 4) for x in name)
    i = data.find(token)
    if i < 16:
        raise ValueError("Missing the saved assembly instance tree")
    crc, size, raw_size, length, extra = struct.unpack_from("<IIIHH", data, i - 16)
    start = i + length + extra
    xml = zlib.decompress(data[start : start + size], -15)
    if zlib.crc32(xml) != crc or len(xml) != raw_size:
        raise ValueError("Bad instance-tree checksum")
    tree = ET.fromstring(xml)
    models = {int(e.get("id")): e for e in tree.iter() if e.tag.endswith("swModel")}
    return models


def leaves(models, mid=2, parent="", tf=None, exterior=False):
    if tf is None:
        tf = np.eye(4)
    for r in models[mid]:
        if (
            not r.tag.endswith("swReference")
            or r.get("swSuppressed") != "NO"
            or r.get("swHidden") != "NO"
        ):
            continue
        n = int(r.get("swModelRef"))
        if not parent:
            exterior = n not in {6, 604, 540, 862, 865, 899}
        label = r.get("swComponentName") + "-" + r.get("swReferenceNumber")
        route = parent + label + "@" + models[mid].get("swName")
        w = tf @ np.fromstring(r.get("swTransform"), sep=" ").reshape(4, 4).T
        if any(x.tag.endswith("swReference") for x in models[n]):
            yield from leaves(models, n, route + "/", w, exterior)
        else:
            yield route, n, label, w, exterior


def vehicle_group(route, n):
    if route.startswith("27底盘总装"):
        if n in {21, 139}:
            return "chassis", "rubber"
        if n in {12, 53, 56, 119, 150, 156, 199, 345, 251, 271, 235}:
            return "chassis", "slate"
        if n in {238, 241, 244, 247, 350, 353, 356, 359, 362, 302}:
            return "chassis", "midnight"
        if n in {30, 98, 104, 153, 197, 218, 341}:
            return "chassis", "teal"
        if n in {27, 95, 184, 190, 277, 280, 296, 338}:
            return "chassis", "graphite"
        return "chassis", "steel"
    if n in {540, 862, 865}:
        return "camera", ("graphite" if n == 540 else "steel")
    if n == 899:
        return "chassis", "steel"
    raise ValueError(f"Unassigned vehicle part: {route}")


# Shared bearings, drives and pulleys have multiple occurrences on different links.
ARM_GROUPS = {
    "fixed": {5, 8, 11, 58, 65, 68, 72, 78, 122, 136, 139, 148},
    "yaw": {93, 96, 99, 108, 111, 154, 157, 226},
    "upper": {15, 18, 21, 28, 31, 34, 55, 85, 102, 105, 145, 220, 223},
    "fore": {81, 88, 142, 161, 164, 167, 170, 176, 183, 192},
    "wrist": {186, 189, 195, 198, 202, 206, 209, 212, 216},
}
BY_OCCURRENCE = {
    "电机4340-6": "fixed",
    "电机4340-7": "upper",
    "联动限位带轮J3小-2": "fixed",
    "联动限位带轮J3小-4": "yaw",
    "J3垫高-1": "fore",
    "J3垫高-2": "wrist",
    "垫块机加件-1": "fore",
    "垫块机加件-3": "wrist",
    "轴承2-2": "fore",
    "轴承2-4": "wrist",
    "轴承2-6": "wrist",
    "J3机加件-2": "fore",
    "J3机加件-4": "wrist",
}


def arm_group(n, label):
    links = [k for k, ids in ARM_GROUPS.items() if n in ids]
    if label in BY_OCCURRENCE:
        links.append(BY_OCCURRENCE[label])
    if len(links) != 1:
        raise ValueError(f"Review rigid group for {label}")
    if n in {129, 176, 226, 209}:
        tint = "graphite"
    elif n in {28, 161}:
        tint = "porcelain"
    elif n in {34, 99, 102, 108, 142, 145, 157, 186, 189, 192, 223}:
        tint = "accent"
    elif n in {8, 11, 15, 18, 31, 58, 78, 148, 167, 170, 216}:
        tint = "slate"
    else:
        tint = "steel"
    return links[0], tint


def decimate(points, faces, count):
    # Weld the multiple copies saved per CAD surface before edge collapses.
    p, inv = np.unique(np.round(points.astype(float), 5), axis=0, return_inverse=True)
    f = inv[faces].astype(np.int32)
    if len(f) > count:
        p, f = fast_simplification.simplify(p, f, target_count=count, agg=6)
    t = p[f]
    area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
    f = f[area > 1.0e-6]
    return p, f


def write_mesh(name, pieces):
    verts = []
    faces = []
    base = 0
    for p, f in pieces:
        verts.append(p)
        faces.append(f + base)
        base += len(p)
    v = np.vstack(verts)
    f = np.vstack(faces)
    # Separate hard edges while retaining shared normals on cylinders.
    a, b, c = v[f].transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20)
    flat = f.ravel()
    norm = n.repeat(3, axis=0)
    avg = np.zeros_like(v)
    np.add.at(avg, flat, norm)
    avg /= np.maximum(np.linalg.norm(avg, axis=1, keepdims=True), 1e-20)
    smooth = (avg[flat] * norm).sum(axis=1) > 0.87
    norm[smooth] = avg[flat[smooth]]
    # Keep duplicated normal seams, pack only referenced vertices.
    key = np.column_stack((flat, np.rint(norm * 10000).astype("i4")))
    _, idx, indices = np.unique(key, axis=0, return_index=True, return_inverse=True)
    v = v[flat[idx]]
    normals = norm[idx]
    if not np.all(np.isfinite(v)) or np.max(np.abs(v)) > 1.1:
        raise ValueError(name)
    with (ASSETS / f"{name}.msh").open("wb") as file:
        file.write(struct.pack("<4i", len(v), len(v), 0, len(f)))
        v.astype("<f4").tofile(file)
        normals.astype("<f4").tofile(file)
        indices.astype("<i4").tofile(file)
    return len(f)


class Display:
    """Resolve occurrence-specific saved display tables, in millimetres."""

    def __init__(self, data, name):
        result = sldkit.decode_display_mesh_bytes(data, filename=name)
        if not result.mesh or result.mesh.length_unit != "millimeter":
            raise ValueError(str(result.diagnostics))
        self.routes = {x.path: x.tables_from for x in result.mesh.instances}
        self.sections = defaultdict(list)
        for part in result.mesh.parts:
            self.sections[part.instance_index].append(part)
        self.vertices = np.frombuffer(result.positions, "<f4").reshape(-1, 3)
        self.normals = np.frombuffer(result.normals, "<f4").reshape(-1, 3)
        self.faces = np.frombuffer(result.indices, "<u4").reshape(-1, 3)
        self.cache = {}

    def section(self, route):
        parts = self.sections[self.routes[route]]
        first, last = parts[0], parts[-1]
        v = self.vertices[first.vertex_start : last.vertex_start + last.vertex_count]
        f = (
            self.faces[first.triangle_start : last.triangle_start + last.triangle_count].astype(
                "i4"
            )
            - first.vertex_start
        )
        if not (0 <= f.min() <= f.max() < len(v)):
            raise ValueError(f"Invalid display mesh at {route}")
        return v, f

    def placed(self, route, transform, budget):
        key = self.routes[route], budget
        if key not in self.cache:
            self.cache[key] = decimate(*self.section(route), budget)
        v, f = self.cache[key]
        if not len(f):
            raise ValueError(f"Empty display mesh at {route}")
        rot = transform[:3, :3]
        p = v @ rot.T * 0.001 + transform[:3, 3]
        return p, f if np.linalg.det(rot) > 0 else f[:, [0, 2, 1]]


def load_vehicle(source, groups):
    data = source.read_bytes()
    if hashlib.sha256(data).hexdigest() != VEHICLE_SHA:
        raise ValueError("Review vehicle revision and plate references before rebuilding")
    models = component_models(data)
    display = Display(data, source.name)
    counts = defaultdict(int)
    mounts = {}
    min_z = 0.0
    top_level = set()
    for route, n, label, w, exterior in leaves(models):
        top_level.add(route.partition("/")[0])
        w[:3] = ROT @ w[:3]
        # Only the two mounting frames survive from the previous arms.
        if route.startswith("机械臂-"):
            if n == 711:
                side = {"机械臂-2": "L", "机械臂-3": "R"}[route.split("@")[0]]
                mounts[side] = w
            continue
        if exterior:
            link, tint = "exterior", ("graphite", "slate", "steel", "midnight", "steel")[n % 5]
            budget = 1800
        else:
            link, tint = vehicle_group(route, n)
            budget = {21: 13000, 139: 13000, 12: 8500, 540: 2000}.get(
                n, 1000 if link == "chassis" else 2600
            )
            if n == 540:
                camera = w.copy()
            if n in {21, 139}:
                v, _ = display.section(route)
                min_z = min(min_z, (v @ w[2, :3]).min() * 0.001 + w[2, 3])
        counts["exterior" if exterior else "base"] += 1
        points, faces = display.placed(route, w, budget)
        if not exterior and n in {21, 139}:
            min_z = min(min_z, points[:, 2].min())
        groups[link, tint].append((points, faces))
    if counts != {"base": 197, "exterior": 99} or len(top_level) != 60:
        raise ValueError(f"Unexpected vehicle inventory {counts}")
    mount_rot = mounts["L"][:3, :3]
    np.testing.assert_allclose(mount_rot, mounts["R"][:3, :3], atol=1e-8)
    shift = np.array([0.0, 0.0, -min_z])
    for (link, _), pieces in groups.items():
        for points, _ in pieces:
            points += -camera[:3, 3] if link == "camera" else shift
    return {
        "source": source.name,
        "sha256": VEHICLE_SHA,
        "units": "m",
        "visible_top_level": len(top_level),
        "visible_occurrences": dict(counts),
        "unmeshed": [],
        "base_l": mounts["L"][:3, 3] + shift,
        "base_r": mounts["R"][:3, 3] + shift,
        "mount_rotation": mount_rot,
        "camera_front": camera[:3, 3] + shift,
        "optical_axis": camera[:3, 2],
        "camera_up": -camera[:3, 0],
    }


def load_arm(archive, info, groups):
    # Read only the two explicitly named members. The assembly contains its own
    # geometry for all visible instances, including the shorter, revised tubes.
    with ZipFile(archive, metadata_encoding="gb18030") as bundle:
        data = bundle.read("机械臂.SLDASM")
        magnet = bundle.read("电磁铁.SLDPRT")
    if (
        hashlib.sha256(data).hexdigest() != ARM_SHA
        or hashlib.sha256(magnet).hexdigest() != MAGNET_SHA
    ):
        raise ValueError("Review the arm groups and the magnet fit for this revision")
    models = component_models(data)
    display = Display(data, "机械臂.SLDASM")
    parts = list(leaves(models))
    transforms = {label: w for _, _, label, w, _ in parts}
    if len(transforms) != len(parts) or len(parts) != 92:
        raise ValueError("Unexpected arm occurrences")
    hidden = [
        r.get("swComponentName") + "-" + r.get("swReferenceNumber")
        for r in models[2]
        if r.tag.endswith("swReference") and r.get("swHidden") == "YES"
    ]
    registration = np.eye(4)
    registration[:3, :3] = info["mount_rotation"]
    registration = registration @ np.linalg.inv(transforms["机械臂连接固定底板 2 个-2"])
    # Normalize only the moving chain around Z. The CAD key restores this yaw.
    axis = -(registration @ transforms["8009P-1"])[:3, 0]
    yaw = np.arctan2(axis[1], axis[0])
    undo_yaw = np.eye(4)
    undo_yaw[:3, :3] = np.array([axis, np.cross([0, 0, 1], axis), [0, 0, 1]])
    aligned = undo_yaw @ registration
    poses = {label: aligned @ w for label, w in transforms.items()}
    holder = poses["电磁铁固定-3"]
    lateral = holder[0, 3]
    pivots = {"fixed": np.zeros(3), "yaw": np.zeros(3)}
    for link, motor, column, x in [
        ("upper", "8009P-1", 0, 0.0),
        ("fore", "电机4340-7", 1, lateral),
        ("wrist", "4310 减速电机1.1-1", 1, lateral),
    ]:
        hub = poses[motor]
        np.testing.assert_allclose(abs(hub[:3, column]), [1.0, 0.0, 0.0], atol=1e-7)
        pivots[link] = np.array([x, hub[1, 3], hub[2, 3]])
    inventory = defaultdict(list)
    cad_bounds = {}
    tubes = {}
    for route, n, label, w, _ in parts:
        link, tint = arm_group(n, label)
        tf = registration @ w if link == "fixed" else poses[label]
        budget = {129: 32000, 49: 2200, 78: 4000, 28: 4200, 161: 5500, 176: 5000}.get(n, 2600)
        points, faces = display.placed(route, tf, budget)
        groups[link, tint].append((points - pivots[link], faces))
        inventory[link].append(label)
        # Record unsimplified CAD bounds independently of the articulated chain.
        raw, _ = display.section(route)
        saved = registration @ w
        pts = raw @ saved[:3, :3].T * 0.001 + saved[:3, 3]
        key = f"{link}_{tint}"
        if key in cad_bounds:
            pts = np.vstack([pts, cad_bounds[key]])
        cad_bounds[key] = np.stack([pts.min(0), pts.max(0)])
        if n in {28, 161}:
            tubes[link] = np.ptp(raw, axis=0)
    # The SLDPRT has a flat front at Z=0 and its mounting hole at Z=20 mm.
    # The saved holder has a 26 mm bore in +Y. Seat the rear on its 19 mm step.
    mag = Display(magnet, "电磁铁.SLDPRT")
    v, f = mag.vertices, mag.faces.astype("i4")
    radius = np.linalg.norm(v[:, :2], axis=1).max() * 0.001
    height = float(v[:, 2].max()) * 0.001
    socket, _ = display.section("电磁铁固定-3@机械臂")
    bore = socket[np.isclose(np.linalg.norm(socket[:, [0, 2]], axis=1), 13.0, atol=0.01), 1]
    depth = float(bore.max()) * 0.001
    np.testing.assert_allclose(
        [radius, height, depth, bore.min(), v[:, 2].min()], [0.0125, 0.020, 0.019, 0, 0], atol=1e-7
    )
    insert = np.eye(4)
    insert[:3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
    insert[1, 3] = depth - height
    tool = holder @ insert
    tcp = tool[:3, 3] - pivots["wrist"]
    groups["magnet", "alloy"].append((v @ tool[:3, :3].T * 0.001 + tcp, f))
    info["visible_occurrences"].update(L=len(parts), R=len(parts))
    info.update(
        {
            "arm": {
                "source": archive.name,
                "sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
                "assembly_sha256": ARM_SHA,
                "occurrences": inventory,
                "hidden": hidden,
                "cad_yaw_rad": yaw,
                "registration": registration,
                "cad_bounds_relative_to_mount": cad_bounds,
            },
            "magnet": {
                "source": "电磁铁.SLDPRT",
                "sha256": MAGNET_SHA,
                "added_per_arm": 1,
                "mount_inferred": True,
                "radius": float(radius),
                "length": height,
                "socket_depth": depth,
                "protrusion": height - depth,
                "part_to_holder": insert,
            },
            "shoulder": pivots["upper"],
            "elbow": pivots["fore"] - pivots["upper"],
            "wrist": pivots["wrist"] - pivots["fore"],
            "tcp": tcp,
            "pitch_axis": [1, 0, 0],
            "face_normal": -tool[:3, 2],
            "tube_bbox_mm": tubes,
            "cad_tcp_relative_to_mount": (registration @ transforms["电磁铁固定-3"] @ insert)[
                :3, 3
            ],
            "forearm_tube_end": poses["小臂吕方2个-3"][:3, 3] - pivots["fore"],
            "forearm_direction": -poses["小臂吕方2个-3"][:3, 2],
        }
    )


def main(source, archive):
    groups = defaultdict(list)
    info = load_vehicle(source, groups)
    load_arm(archive, info, groups)
    ASSETS.mkdir(exist_ok=True)
    info["meshes"] = {
        f"{link}_{tint}": write_mesh(f"{link}_{tint}", items)
        for (link, tint), items in sorted(groups.items())
    }
    (ASSETS / "geometry.json").write_text(
        json.dumps(info, default=lambda x: x.tolist(), ensure_ascii=False, indent=2) + "\n"
    )
    print(
        "CAD", info["visible_occurrences"], "+ 2 magnets, triangles", sum(info["meshes"].values())
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("assembly", type=Path)
    ap.add_argument("archive", type=Path)
    args = ap.parse_args()
    main(args.assembly, args.archive)
