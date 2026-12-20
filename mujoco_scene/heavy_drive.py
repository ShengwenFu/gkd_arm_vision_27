"""Opt-in GKD Heavy driving scene. The original bench XML and meshes stay untouched."""

import ctypes as ct
import struct
import sys
import weakref
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from build_scene import add
from arm_scene import ArmControl as JointControl, field_robot
from drive_field import SPAWN
from fusion_build import GKD
from simulation import ROOT

WHEELS = ("FL", "FR", "RL", "RR")
# Signed traction directions in base axes. The same convention is used by GKD's wheel mixer.
TRACTION = ((-1, -1), (-1, 1), (1, -1), (1, 1))


# Passive contact parameters of the game. Forces act equally on tyre and chassis.
SLIP_DAMPING = 450.0  # N per m/s of slip along a wheel's traction direction
GRIP_LIMIT = 90.0  # N per contact


class Gains(ct.Structure):
    _fields_ = [(name, ct.c_float) for name in ("kp", "ki", "kd")]


class Layout(ct.Structure):
    _fields_ = [
        ("timestep_s", ct.c_double),
        ("radius_m", ct.c_double),
        ("xy_m", (ct.c_double * 2) * 4),
        ("gains", Gains),
    ]


class Command(ct.Structure):
    _fields_ = [
        ("right_mps", ct.c_double),
        ("forward_mps", ct.c_double),
        ("yaw_rad_s", ct.c_double),
        ("wheel_rad_s", ct.c_double * 4),
        ("spin", ct.c_int),
    ]


def load_controller():
    ext = "dylib" if sys.platform == "darwin" else "so"
    path = GKD / "build" / "heavy" / f"libheavy.{ext}"
    if not path.is_file():
        raise FileNotFoundError(f"未找到 {path}，请运行 启动重装驾驶.command 或在 {GKD} 下执行 make heavy")
    lib = ct.CDLL(str(path))
    lib.heavy_layout.argtypes = []
    lib.heavy_layout.restype = Layout
    lib.heavy_create.argtypes = [ct.POINTER(Gains)]
    lib.heavy_create.restype = ct.c_void_p
    lib.heavy_destroy.argtypes = [ct.c_void_p]
    lib.heavy_destroy.restype = None
    lib.heavy_input.argtypes = [ct.c_void_p, ct.c_char_p]
    lib.heavy_input.restype = Command
    lib.heavy_velocity.argtypes = [ct.c_void_p, ct.c_double, ct.c_double, ct.c_double]
    lib.heavy_velocity.restype = Command
    wheel_values = ct.POINTER(ct.c_double)
    lib.heavy_step.argtypes = [ct.c_void_p, wheel_values, wheel_values]
    lib.heavy_step.restype = ct.c_int
    lib.heavy_arm_step.argtypes = [ct.c_double, wheel_values, wheel_values]
    lib.heavy_arm_step.restype = ct.c_int
    return lib


def wheel_meshes(layout):
    """Split the four disconnected CAD tyres by quadrant, preserving their normals and faces."""
    with (ROOT / "assets/chassis_rubber.msh").open("rb") as f:
        nv, nn, nt, nf = struct.unpack("<4i", f.read(16))
        if nn != nv or nt:
            raise ValueError("Expected positions and per-vertex normals in chassis_rubber.msh")
        verts = np.fromfile(f, "<f4", nv * 3).reshape(-1, 3)
        normals = np.fromfile(f, "<f4", nn * 3).reshape(-1, 3)
        faces = np.fromfile(f, "<i4", nf * 3).reshape(-1, 3)
    group = (verts[:, 0] > 0).astype(int) + 2 * (verts[:, 1] < 0).astype(int)
    if np.any(group[faces] != group[faces[:, :1]]):
        raise ValueError("A tyre crosses quadrants. Check the new CAD grouping.")
    for i, name in enumerate(WHEELS):
        ids, local = np.unique(faces[group[faces[:, 0]] == i], return_inverse=True)
        v = verts[ids].copy()
        centre = (v.min(0) + v.max(0)) * 0.5
        if not np.allclose(centre[:2], layout.xy_m[i], atol=0.002):
            raise ValueError(f"{name} wheel does not match the heavy configuration")
        centre[:2] = layout.xy_m[i]
        v -= centre
        header = struct.pack("<4i", len(v), len(v), 0, local.size // 3)
        yield name, centre, header + v.tobytes() + normals[ids].tobytes() + local.astype(
            "<i4"
        ).tobytes()


def drive_model(layout, *, chassis_mass=25.0, assembly=False):
    root, base, meshes, poses = field_robot()
    asset, ctrl = root.find("asset"), root.find("actuator")
    base.remove(base.find("geom[@mesh='chassis_rubber']"))
    asset.remove(asset.find("mesh[@name='chassis_rubber']"))
    # The four motor joints include virtual drivetrain inertia. A passive tyre model
    # transfers their motion to the base at the four sites, with no velocity servos.
    # Offset the virtual chassis mass to balance the forward arm load in the ready pose.
    add(
        base,
        "inertial",
        mass=chassis_mass - 1.0,
        pos=[0, -0.075, 0.2],
        diaginertia=np.array([1.6, 1.6, 1.7]) * ((chassis_mass - 1.0) / 24.0),
    )
    for name, kind, axis in (
        ("x", "slide", [1, 0, 0]),
        ("y", "slide", [0, 1, 0]),
        ("yaw", "hinge", [0, 0, 1]),
    ):
        add(base, "joint", name="drive_" + name, type=kind, axis=axis)
    for (name, centre, mesh), (sx, sy) in zip(wheel_meshes(layout), TRACTION):
        meshes[name + ".msh"] = mesh
        add(asset, "mesh", name=name, file=name + ".msh", inertia="shell")
        wheel = add(base, "body", name=name, pos=centre)
        add(wheel, "inertial", mass=0.25, pos=[0, 0, 0], diaginertia=[0.010, 0.0055, 0.0055])
        add(wheel, "joint", name=name, type="hinge", axis=[-sy, 0, 0])
        add(wheel, "geom", type="mesh", mesh=name, material="rubber")
        # Collision proxies stay on the base and interact only with field obstacles.
        add(
            base,
            "geom",
            type="cylinder",
            pos=centre,
            size=[layout.radius_m, 0.023],
            euler=[0, np.pi / 2, 0],
            class_="physics",
            contype=2,
            conaffinity=0,
        )
        add(ctrl, "motor", name="roll_" + name, joint=name, gear=layout.radius_m)
        add(base, "site", name=name, pos=[*centre[:2], 0], size=0.001, rgba=[0, 0, 0, 0])
        add(ctrl, "motor", name="drive_" + name, site=name, gear=[sx, sy, 0, 0, 0, 0])
    if assembly:
        from carrier_scene import add_carrier

        add_carrier(root)
        # The original driving pose intersects the raised guide cones at reset.
        poses["ready"] = np.deg2rad([14, 35, -25, -20, -14, 35, -25, -20])
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets=meshes)
    if not np.isclose(model.opt.timestep, layout.timestep_s, rtol=0, atol=1e-12):
        raise ValueError("Heavy 控制周期和场景步长不一致")
    return model, poses


class ArmControl(JointControl):
    """The driving scene retains the GKD ramp used by the chassis game."""

    def __init__(self, model, data, lib, poses):
        super().__init__(model, data, poses)
        self.lib = lib
        self._goal = self.target.ctypes.data_as(ct.POINTER(ct.c_double))
        self._ref = self.reference.ctypes.data_as(ct.POINTER(ct.c_double))

    def step(self):
        if self.moving:
            state = self.lib.heavy_arm_step(np.deg2rad(self.speed_deg_s), self._goal, self._ref)
            if state < 0:
                self.hold()
                raise ValueError("GKD_Control 收到异常的机械臂目标或速度")
            self.data.ctrl[self.act] = self.reference
            self.moving = not state


class HeavyScene:
    def __init__(self, *, pid=None, chassis_mass=25.0, assembly=False):
        self.lib = load_controller()
        self.layout = self.lib.heavy_layout()
        self.assembly = assembly
        self.model, poses = drive_model(self.layout, chassis_mass=chassis_mass, assembly=assembly)
        self.ready = poses["ready"]
        self.data = mj.MjData(self.model)
        self.arm = ArmControl(self.model, self.data, self.lib, poses)
        self.dt = self.layout.timestep_s
        self.traction = [self.model.actuator("drive_" + name).id for name in WHEELS]
        self.rolling = [self.model.actuator("roll_" + name).id for name in WHEELS]
        self.wheel_dofs = [self.model.joint(name).dofadr[0] for name in WHEELS]
        self.gains = self.layout.gains if pid is None else Gains(*pid)
        self.controller = self.lib.heavy_create(None if pid is None else ct.byref(self.gains))
        if not self.controller:
            raise RuntimeError("GKD_Control 初始化失败，请检查 Heavy PID 参数")
        self._release = weakref.finalize(self, self.lib.heavy_destroy, self.controller)
        self.feedback_mps = np.zeros(4)
        self.effort_n = np.zeros(4)
        self._feedback = self.feedback_mps.ctypes.data_as(ct.POINTER(ct.c_double))
        self._effort = self.effort_n.ctypes.data_as(ct.POINTER(ct.c_double))
        self.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        self.input(None)
        self.feedback_mps.fill(0)
        self.data.qpos[:2] = SPAWN
        if self.assembly:
            from carrier_scene import PARK

            self.data.qpos[:3] = PARK
        self.arm.reset()
        mj.mj_forward(self.model, self.data)

    def input(self, keys):
        # None cancels latched spin as well as translation. An empty string just releases keys.
        self.command = self.lib.heavy_input(
            self.controller, keys.encode("ascii") if keys is not None else None
        )
        if keys is None:
            self.effort_n.fill(0)
            self.data.ctrl[self.rolling] = self.data.ctrl[self.traction] = 0
            self.data.qfrc_applied[self.wheel_dofs] = 0

    def velocity(self, right, forward, yaw):
        self.command = self.lib.heavy_velocity(self.controller, right, forward, yaw)

    def step(self, n=1):
        m, d = self.model, self.data
        for _ in range(n):
            mj.mj_step1(m, d)
            self.arm.step()
            # Motor gear is the radius, so its conjugate velocity is signed rim speed.
            self.feedback_mps[:] = d.actuator_velocity[self.rolling]
            if not self.lib.heavy_step(self.controller, self._feedback, self._effort):
                self.input(None)
                raise RuntimeError("GKD_Control 收到无效的轮速反馈，已清空控制输出")
            d.ctrl[self.rolling] = self.effort_n
            # Tyre slip transfers effort to the chassis and applies the opposing joint
            # torque. This passive contact law only sees physical velocities, never targets.
            slip = self.feedback_mps - d.actuator_velocity[self.traction]
            force = np.clip(SLIP_DAMPING * slip, -GRIP_LIMIT, GRIP_LIMIT)
            d.ctrl[self.traction] = force
            d.qfrc_applied[self.wheel_dofs] = -self.layout.radius_m * force
            mj.mj_step2(m, d)
        mj.mj_forward(m, d)
