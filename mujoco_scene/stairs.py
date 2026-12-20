"""Drive the free-body simulation in small batches and expose synchronized observations."""

import ctypes as ct
import weakref
from enum import IntEnum

import mujoco as mj
import numpy as np

from fusion_build import LIB, MODEL


class Stage(IntEnum):
    MANUAL = 0
    APPROACH = 1
    HOOK = 2
    PUSH = 3
    RECOVER = 4
    TRAVERSE = 5
    SETTLE = 6
    COMPLETE = 7
    REVERSE = 8
    LOWER_REAR = 9
    LOWER_FRONT = 10
    BRAKE = 11
    LANDED = 12
    FAILED = 13


TITLES = (
    "手动",
    "接近台阶",
    "履带挂阶",
    "后腿蹬伸",
    "收回后腿",
    "驶上台面",
    "台面制动",
    "登台完成",
    "倒车靠边",
    "后轮先落地",
    "履带托住前端",
    "地面制动",
    "往返完成",
    "越障未完成",
)


def scene_options():
    opt = mj.MjvOption()
    opt.geomgroup[2:] = 0
    opt.sitegroup[:] = 0
    return opt


class Stairs:
    def __init__(self, track=0.60, approach=0.60, *, assembly=False):
        if assembly:
            # The visual carrier is a mocap copy. It adds no DOFs to the chassis model.
            from carrier_scene import display_model

            self.model = m = display_model(MODEL)
        else:
            self.model = m = mj.MjModel.from_xml_path(str(MODEL))
        self.data = mj.MjData(m)
        self.lib = lib = ct.CDLL(str(LIB))
        lib.stairs_error.argtypes = []
        lib.stairs_error.restype = ct.c_char_p
        lib.stairs_new.argtypes = [ct.c_char_p, ct.c_double, ct.c_double]
        lib.stairs_new.restype = ct.c_void_p
        lib.stairs_delete.argtypes = [ct.c_void_p]
        lib.stairs_delete.restype = None
        lib.stairs_advance.argtypes = [
            ct.c_void_p,
            ct.c_int,
            np.ctypeslib.ndpointer(np.float64, flags="C_CONTIGUOUS"),
            ct.c_int,
        ]
        lib.stairs_advance.restype = ct.c_int
        self.ptr = lib.stairs_new(bytes(MODEL), track, approach)
        if not self.ptr:
            raise RuntimeError(lib.stairs_error().decode())
        self.close = weakref.finalize(self, lib.stairs_delete, self.ptr)
        self.frame = np.empty(28 + m.nq + m.nv + m.nsensordata + m.nu)
        self.targets, self.feedback_mps, self.effort_n = self.frame[16:28].reshape(3, 4)
        self.qpos, self.qvel, self.sensors, self.forces = np.split(
            self.frame[28:], np.cumsum([m.nq, m.nv, m.nsensordata])
        )
        self.advance(0)
        self.initial = self.frame.copy()
        # Match the reference loader's chassis inertia on the render-only model as well.
        body = m.body("chassis")
        mass = self.frame[12] - (mj.mj_getTotalmass(m) - body.mass[0])
        body.inertia[:] *= mass / body.mass[0]
        body.mass[0] = mass
        mj.mj_setConst(m, self.data)

    @property
    def stage(self):
        return Stage(int(self.frame[1]))

    @property
    def done(self):
        return self.stage == Stage.LANDED and self.frame[0] - self.frame[13] >= 0.7

    def run_into(self, steps, buffer):
        if not self.close.alive:
            raise RuntimeError("仿真实例已经关闭")
        if not self.lib.stairs_advance(self.ptr, steps, buffer, buffer.size):
            raise RuntimeError(self.lib.stairs_error().decode())

    def advance(self, steps):
        self.run_into(steps, self.frame)
        return self.stage

    def reset(self):
        self.advance(-1)

    def descend(self):
        self.advance(-2)

    def sync(self, wheel_q=None, phase=None):
        # The native instance owns physics. Python only updates geometry for rendering.
        d = self.data
        d.time = self.frame[0]
        d.qpos[:] = self.qpos
        if wheel_q is not None:
            # Tire contact cylinders are axially symmetric. Preserve wheel phase visually.
            d.qpos[wheel_q] += phase
        d.qvel[:] = self.qvel
        mj.mj_fwdPosition(self.model, d)
        d.sensordata[:] = self.sensors
        d.actuator_force[:] = self.forces
