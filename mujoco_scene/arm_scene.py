"""Parked dual-arm scene and MuJoCo actuator I/O for either controller."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from drive_field import add_field
from simulation import ROOT, SIDES

ARM_NAMES = tuple(f"{s}_J{i}" for s in SIDES for i in range(1, 5))


def scene_options():
    """Render the same visible geometry in the assembly window and its image tests."""
    options = mj.MjvOption()
    options.geomgroup[2:] = 0
    options.sitegroup[:] = 0
    return options


def field_robot():
    root = ET.parse(ROOT / "scene.xml").getroot()
    world, asset, ctrl = root.find("worldbody"), root.find("asset"), root.find("actuator")
    base = world.find("body[@name='base']")
    order = [node.get("name") for node in ctrl]
    indices = [order.index(name) for name in ARM_NAMES]
    poses = {
        key.get("name"): np.fromstring(key.get("ctrl"), sep=" ")[indices]
        for key in root.findall("keyframe/key")
    }
    root.remove(root.find("keyframe"))
    equality = root.find("equality")
    if equality is not None:
        root.remove(equality)
    for side in SIDES:
        arm = world.find(f"body[@name='{side}_base']")
        world.remove(arm)
        base.append(arm)
    for node in list(world):
        if node.tag == "geom" or (node.tag == "body" and node is not base):
            world.remove(node)
    dock = base.find("body[@name='badge_dock']")
    if dock is not None:
        base.remove(dock)
    root.find("compiler").set("meshdir", str(ROOT / "assets"))
    root.set("model", "GKD Heavy | Field")
    root.find("statistic").set("center", "0 0 0.2")
    root.find("visual/map").attrib.update(
        zfar="60", znear="0.025", fogstart="28", fogend="45", shadowclip="5.5"
    )
    root.find("visual/quality").set("shadowsize", "4096")
    world.find("light[@name='key']").set("pos", "-4.5 3.1 10")
    meshes = add_field(world, asset)
    return root, base, meshes, poses


class ArmControl:
    """Rate-limited joint references for MuJoCo position servos."""

    def __init__(self, model, data, poses):
        self.data, self.poses = data, poses
        self.dt = model.opt.timestep
        self.q = [model.joint(name).qposadr[0] for name in ARM_NAMES]
        self.act = [model.actuator(name).id for name in ARM_NAMES]
        self.limits = np.array([model.joint(name).range for name in ARM_NAMES])
        self.limits[:, 0] = np.maximum(self.limits[:, 0], model.actuator_ctrlrange[self.act, 0])
        self.limits[:, 1] = np.minimum(self.limits[:, 1], model.actuator_ctrlrange[self.act, 1])
        self.advance_reference = None
        self.speed_deg_s = 45
        self.target = np.empty(8)
        self.reference = np.zeros(8)

    @property
    def actual(self):
        return self.data.qpos[self.q]

    def reset(self):
        self.data.qpos[self.q] = self.poses["ready"]
        self.hold()

    def move(self, angles):
        angles = np.asarray(angles, dtype=float)
        if angles.shape != (8,) or not np.all(np.isfinite(angles)):
            raise ValueError("需要 8 个有限关节角")
        np.clip(angles, *self.limits.T, out=self.target)
        self.moving = not np.array_equal(self.target, self.reference)

    def set_joint(self, index, degrees):
        angles = self.target.copy()
        angles[index] = np.deg2rad(degrees)
        self.move(angles)

    def hold(self):
        # Stop commanding farther motion, without moving a joint or zeroing its momentum.
        self.move(self.actual)
        self.data.ctrl[self.act] = self.reference[:] = self.target
        self.moving = False

    def step(self):
        if not self.moving:
            return
        speed = np.deg2rad(self.speed_deg_s)
        if self.advance_reference is not None:
            try:
                self.moving = self.advance_reference(self.reference, self.target, speed, self.dt)
            except ValueError:
                self.hold()
                raise
        else:
            step = speed * self.dt
            if not np.isfinite(step) or step <= 0:
                self.hold()
                raise ValueError("关节限速必须是正数")
            delta = self.target - self.reference
            span = np.max(abs(delta))
            if span <= step:
                self.reference[:] = self.target
            else:
                self.reference += delta * (step / span)
            self.moving = not np.array_equal(self.reference, self.target)
        self.data.ctrl[self.act] = self.reference


class ArmScene:
    """The camera sees the same bodies and joint states used for contact dynamics."""

    def __init__(self, *, markers=True):
        self.markers = markers
        from carrier_scene import PARK, add_carrier

        root, base, meshes, poses = field_robot()
        base.attrib.update(pos=f"{PARK[0]} {PARK[1]} 0", quat="0 0 0 1")
        root.find("default/geom").set("group", "1")
        root.find("statistic").set("center", f"{PARK[0]} {PARK[1]} 0.4")
        meshes.update(add_carrier(root, combined=True, markers=markers))
        poses["ready"] = np.deg2rad([14, 35, -25, -20, -14, 35, -25, -20])
        # Both the camera and the orbit view render at 1440 x 1080. Avoid two
        # full-field shadow passes per exposure on the interactive path.
        root.find("worldbody/light[@name='key']").set("castshadow", "false")
        self.model = mj.MjModel.from_xml_string(
            ET.tostring(root, encoding="unicode"), assets=meshes
        )
        self.data = mj.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.arm = ArmControl(self.model, self.data, poses)
        self.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        self.arm.reset()
        mj.mj_forward(self.model, self.data)

    def step(self, n=1):
        for _ in range(n):
            self.arm.step()
            mj.mj_step(self.model, self.data)
        mj.mj_forward(self.model, self.data)
