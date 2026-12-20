"""ctypes mirror of heavy_arm/io/simulation.h. No MuJoCo, Qt or scene imports."""

import ctypes as ct
from enum import IntEnum
import os
from pathlib import Path
import sys
import weakref

import numpy as np

PROJECT = Path(__file__).resolve().parents[1] / "heavy_arm"
BUILD = Path(os.environ.get("HEAVY_ARM_BUILD", PROJECT / "build")).resolve()
LIBRARY = BUILD / ("libheavy_sim.dylib" if sys.platform == "darwin" else "libheavy_sim.so")
CONFIG = PROJECT / "configs/heavy.yaml"


class _Tag(ct.Structure):
    _fields_ = [
        ("id", ct.c_int),
        ("camera_tag", ct.c_double * 16),
        ("pixels", ct.c_double * 8),
        ("rms", ct.c_double),
    ]


_Tags = _Tag * 2
_Doubles = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
_RGB = np.ctypeslib.ndpointer(dtype=np.uint8, ndim=3, flags="C_CONTIGUOUS")


class Event(IntEnum):
    TICK, RESET, FOLLOW, MANUAL, START, LIFT_ONLY, TOGGLE_PAUSE = range(7)


class ControlInput(ct.Structure):
    _fields_ = [
        ("event", ct.c_int),
        ("dragging", ct.c_int),
        ("continuous", ct.c_int),
        ("poles_ok", ct.c_int),
        ("held", ct.c_int),
        ("seated", ct.c_int),
        ("now", ct.c_double),
        ("frame_time", ct.c_double),
        ("actual", ct.c_double * 8),
        ("reference", ct.c_double * 8),
        ("depth", ct.c_double * 2),
        ("radial", ct.c_double * 2),
        ("alignment", ct.c_double * 2),
        ("gaps", ct.c_double * 2),
        ("pull", ct.c_double * 2),
        ("lift", ct.c_double),
        ("seat_error", ct.c_double * 2),
        ("fitted_error", ct.c_double * 2),
        ("camera_in_base", ct.c_double * 16),
        ("tags", _Tags),
    ]


class ControlOutput(ct.Structure):
    _fields_ = [
        (name, ct.c_int)
        for name in (
            "accepted entered stage tracking running paused lift_only checked frames valid_frames "
            "settled has_estimate retracting hold move attract grips seat set_receiver"
        ).split()
    ] + [
        ("started", ct.c_double),
        ("next_sample", ct.c_double),
        ("estimate", ct.c_double * 4),
        ("target", ct.c_double * 8),
        ("receiver", ct.c_double),
        ("error", ct.c_char_p),
        ("warning", ct.c_char_p),
    ]


def load_library():
    lib = ct.CDLL(str(LIBRARY))
    if not hasattr(lib, "heavy_control") or not hasattr(lib, "heavy_advance_reference"):
        raise RuntimeError("动态库版本过旧，请运行 heavy_arm/run_heavy.sh 重新构建")
    joints = np.ctypeslib.ndpointer(dtype=np.float64, shape=(8,), flags="C_CONTIGUOUS")
    writable_joints = np.ctypeslib.ndpointer(
        dtype=np.float64, shape=(8,), flags="C_CONTIGUOUS,WRITEABLE"
    )
    lib.heavy_advance_reference.argtypes = [writable_joints, joints, ct.c_double, ct.c_double]
    lib.heavy_control.argtypes = [
        ct.c_void_p,
        ct.POINTER(ControlInput),
        ct.POINTER(ControlOutput),
        ct.c_size_t,
        ct.c_size_t,
    ]
    lib.heavy_error.argtypes = []
    lib.heavy_error.restype = ct.c_char_p
    lib.heavy_create.argtypes = [ct.c_char_p, ct.c_char_p]
    lib.heavy_create.restype = ct.c_void_p
    lib.heavy_delete.argtypes = [ct.c_void_p]
    lib.heavy_delete.restype = None
    lib.heavy_hover.argtypes = [ct.c_void_p]
    lib.heavy_hover.restype = ct.c_double
    lib.heavy_plan.argtypes = [ct.c_void_p, _Doubles, _Doubles]
    lib.heavy_sample.argtypes = [ct.c_void_p, ct.c_int, ct.c_double, _Doubles, _Doubles]
    lib.heavy_detect.argtypes = [ct.c_void_p, _RGB, ct.c_size_t, _Tags]
    lib.heavy_locate.argtypes = [ct.c_void_p, _Tags, _Doubles, _Doubles]
    lib.heavy_ik.argtypes = [ct.c_void_p, _Doubles, ct.c_double, ct.c_double, _Doubles]
    return lib


def _array(value, shape):
    out = np.ascontiguousarray(value, dtype=np.float64)
    if out.shape != shape:
        raise ValueError(f"输入维度应为 {shape}")
    return out


class NativeBackend:
    def __init__(self, scene_yaml, *, image_shape, tag_ids):
        self.shape = image_shape
        self.tag_ids = tuple(tag_ids)
        self.lib = load_library()
        self.ctx = self.lib.heavy_create(os.fsencode(CONFIG), scene_yaml.encode())
        if not self.ctx:
            raise RuntimeError(self.lib.heavy_error().decode())
        weakref.finalize(self, self.lib.heavy_delete, self.ctx)
        self.hover = self.lib.heavy_hover(self.ctx)

    def _check(self, status):
        if status:
            raise ValueError(self.lib.heavy_error().decode())

    def detect(self, rgb):
        if rgb.shape != self.shape or rgb.dtype != np.uint8:
            raise ValueError("相机图像格式或分辨率不匹配")
        frame = np.ascontiguousarray(rgb)
        tags = _Tags()
        self._check(self.lib.heavy_detect(self.ctx, frame, frame.nbytes, tags))
        return {
            tag.id: {
                "T_camera_tag": np.ctypeslib.as_array(tag.camera_tag).reshape(4, 4).copy(),
                "corners_px": np.ctypeslib.as_array(tag.pixels).reshape(4, 2).copy(),
                "reprojection_rms_px": tag.rms,
            }
            for tag in tags
            if tag.id >= 0
        }

    def encode_tags(self, detections):
        tags = _Tags()
        for tag_id, tag in zip(self.tag_ids, tags, strict=True):
            tag.id = -1
            if tag_id in detections:
                data = detections[tag_id]
                tag.id = tag_id
                tag.camera_tag[:] = _array(data["T_camera_tag"], (4, 4)).ravel()
                tag.pixels[:] = _array(data["corners_px"], (4, 2)).ravel()
                tag.rms = data["reprojection_rms_px"]
        return tags

    def locate(self, detections, camera_in_base):
        tags = self.encode_tags(detections)
        pose = np.empty(4)
        self._check(self.lib.heavy_locate(self.ctx, tags, _array(camera_in_base, (4, 4)), pose))
        return pose[:3], float(pose[3])

    def advance_reference(self, reference, target, max_speed, dt):
        result = self.lib.heavy_advance_reference(reference, target, max_speed, dt)
        if result < 0:
            self._check(result)
        return bool(result)

    def control(self, inputs):
        out = ControlOutput()
        self._check(
            self.lib.heavy_control(
                self.ctx, ct.byref(inputs), ct.byref(out), ct.sizeof(inputs), ct.sizeof(out)
            )
        )
        return out

    def plan(self, centre, yaw):
        pickup = _array([*centre, yaw], (4,))
        durations = np.empty(7)
        self._check(self.lib.heavy_plan(self.ctx, pickup, durations))
        return durations

    def sample(self, stage, u, pose):
        live = _array([*pose[0], pose[1]], (4,))
        joints = np.empty(8)
        self._check(self.lib.heavy_sample(self.ctx, stage, u, live, joints))
        return joints

    def solve(self, centre, yaw=0, pitch=0):
        joints = np.empty(8)
        self._check(self.lib.heavy_ik(self.ctx, _array(centre, (3,)), yaw, pitch, joints))
        return joints
