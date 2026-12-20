"""Build the local Heavy game from the authorized, pinned private source archive."""

import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import mujoco as mj
import numpy as np
from drive_field import add_field

ROOT = Path(__file__).resolve().parent
PRIVATE = ROOT / "private_heavy"
BUILD = ROOT / ".cache" / "fusion"
MODEL = BUILD / "game.xml"
SDK = Path(mj.__file__).parent
DARWIN = sys.platform == "darwin"
LIB = BUILD / ("libstairs.dylib" if DARWIN else "libstairs.so")
REV = "9b00d70c1f670be8cbba1b1a45e104658616ec1f"
DIGEST = "08b8c2e9a0fd2b23de5522573fb87fb09127f37f0fac01c3393f94d6f1be6b9e"
# Only the driving simulation uses the external chassis checkout.
GKD = Path(os.environ.get("GKD_CONTROL_DIR") or ROOT.parents[1] / "GKD_Control").expanduser().resolve()
SOURCES = ["robot_model", "controller", "kinematics"]
HEADERS = SOURCES + ["heavy_config", "motor_model", "robot_types"]


def import_private(path):
    if not path.is_file():
        raise FileNotFoundError(
            "缺少本地私有底盘，请用 fusion_build.py --archive 指定已授权的参考 ZIP"
        )
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != DIGEST:
            raise ValueError("私有底盘压缩包与锁定版本不符，请检查来源和版本")
    with ZipFile(path) as archive:
        if archive.comment.decode() != REV:
            raise ValueError("参考源码版本不匹配")
        prefix = "heavy-simulation-main/"
        files = ["models/heavy.xml"] + [f"src/{name}.cc" for name in SOURCES]
        files.extend(f"include/{name}.hpp" for name in HEADERS)
        files.extend(
            "models/meshes/" + node.attrib["file"]
            for node in ET.fromstring(archive.read(prefix + files[0])).findall("asset/mesh[@file]")
        )
        for name in set(files):
            out = PRIVATE / name
            if not out.resolve().is_relative_to(PRIVATE.resolve()):
                raise ValueError(name)
            out.parent.mkdir(exist_ok=True, parents=True)
            out.write_bytes(archive.read(prefix + name))
    (PRIVATE / "REVISION").write_text(REV + "\n")


def assemble():
    BUILD.mkdir(parents=True, exist_ok=True)
    bench = ET.parse(ROOT / "scene.xml")
    doc = ET.parse(PRIVATE / "models/heavy.xml")
    root = doc.getroot()
    root.set("model", "GKD Heavy | Field · 200 mm")
    root.find("compiler").set("meshdir", str(PRIVATE / "models/meshes"))
    world, assets = root.find("worldbody"), root.find("asset")
    chassis = world.find("body[@name='chassis']")
    chassis.set("pos", "0 .55 .3")
    mount = ET.SubElement(
        chassis, "body", name="upper_deck", pos=".0135 0 -.2158", euler="0 0 -1.5707963267948966"
    )
    for name in ("static_exterior", "camera_mount", "L_base", "R_base"):
        mount.append(bench.find(f".//body[@name='{name}']"))
    mount.append(bench.find(".//geom[@name='camera_proxy']"))
    # Gravity compensation on the fixed arm bench would lift the free chassis, too.
    for body in mount.iter("body"):
        body.attrib.pop("gravcomp", None)
    for geom in mount.iter("geom"):
        if geom.attrib.pop("class", "") == "physics":
            # Only collide with scenery. Do not collide overlapping CAD approximations internally.
            geom.attrib.update(contype="2", conaffinity="1", group="3", rgba="1 0 0 0")
        else:
            geom.attrib.update(contype="0", conaffinity="0", group="1")
    used = {g.get("mesh") for g in mount.iter("geom")}
    for item in bench.findall("asset/*"):
        if item.tag == "mesh":
            if item.get("name") not in used:
                continue
            item.set("file", str(ROOT / "assets" / item.get("file")))
        elif item.tag == "material":
            if item.get("name") not in {g.get("material") for g in mount.iter("geom")} | {
                "midnight",
                "white",
            }:
                continue
        elif item.tag != "texture":
            continue
        assets.append(item)
    root.find("actuator").extend(bench.findall("actuator/position"))
    ready = bench.find("keyframe/key[@name='ready']").get("ctrl")
    ET.SubElement(root.find("custom"), "numeric", name="ready", data=ready)
    mass = sum(float(n.get("mass")) for n in mount.iter("inertial"))
    ET.SubElement(root.find("custom"), "numeric", name="arm_mass", data=str(mass))
    # Use the same field triangles and obstacle proxies as the interactive driving scene.
    meshes = add_field(world, assets)
    for name, data in meshes.items():
        (BUILD / name).write_bytes(data)
        assets.find(f"mesh[@file='{name}']").set("file", str(BUILD / name))
    for geom in world.findall("geom"):
        if geom.get("name") in ("step", "floor"):
            geom.set("group", "3")
        elif geom.attrib.pop("class", "") == "physics":
            geom.attrib.update(contype="1", conaffinity="2", group="3")
        else:
            geom.attrib.update(contype="0", conaffinity="0", group="0")
    # Split off the straight strip where the controller needs a box and its true edge.
    deck = assets.find("mesh[@name='deck_1']")
    v = np.fromstring(deck.get("vertex"), sep=" ").reshape(-1, 3).round(6)
    if not np.allclose([v[:, 0].min(), *v.max(0)], [1.5, 3.5, 1.0, 0.2]):
        raise ValueError("field.stl 高台尺寸已改变")
    v[:, 1] = np.minimum(v[:, 1], 0.1)
    deck.set("vertex", " ".join(map(str, np.unique(v, axis=0).ravel())))
    world.find("geom[@name='step']").attrib.update(pos="2.5 .55 .1", size="1 .45 .1")
    world.find("light").attrib.update(pos="-4 3 10", dir=".4 -.3 -1", diffuse=".69 .69 .69")
    root.remove(root.find("visual"))
    vis = bench.find("visual")
    vis.find("map").attrib.update(
        znear=".005", zfar="60", fogstart="28", fogend="45", shadowclip="5.5"
    )
    root.append(vis)
    ET.SubElement(root, "statistic", center="0 0 .25", extent="1.45")
    doc.write(MODEL, encoding="utf-8")
    return mass


def compile_core(mass):
    # Compile a private copy with the reference's chassis budget PLUS the arm inertias.
    for name in HEADERS:
        shutil.copyfile(PRIVATE / f"include/{name}.hpp", BUILD / f"{name}.hpp")
    cfg = BUILD / "heavy_config.hpp"
    config = cfg.read_text()
    old = "constexpr double TotalMass = 13.903;"
    if config.count(old) != 1:
        raise ValueError("请检查参考底盘的质量定义")
    cfg.write_text(config.replace(old, f"constexpr double TotalMass = 13.903 + {mass:.10g};"))
    sdk_lib = next(SDK.glob("libmujoco.*.dylib" if DARWIN else "libmujoco.so.*"))
    flags = ["-dynamiclib" if DARWIN else "-shared", "-fPIC"]
    subprocess.run(
        [
            "c++",
            "-std=c++17",
            "-O3",
            "-Wall",
            "-Wextra",
            *flags,
            "-I",
            BUILD,
            "-I",
            GKD / "sim",
            "-I",
            SDK / "include",
            *[PRIVATE / f"src/{s}.cc" for s in SOURCES],
            ROOT / "stairs.cc",
            sdk_lib,
            f"-Wl,-rpath,{SDK}",
            "-L",
            GKD / "build/heavy",
            "-lheavy",
            f"-Wl,-rpath,{GKD}/build/heavy",
            "-o",
            LIB,
        ],
        check=True,
    )


def build(archive=None):
    if archive or not (PRIVATE / "REVISION").is_file():
        import_private(archive or Path.home() / "Downloads/heavy-simulation-main.zip")
    if (PRIVATE / "REVISION").read_text().strip() != REV:
        raise ValueError("请重新导入锁定版本的底盘")
    mass = assemble()
    compile_core(mass)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path)
    build(parser.parse_args().archive)
