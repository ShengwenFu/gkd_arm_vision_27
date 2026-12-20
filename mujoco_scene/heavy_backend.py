"""Connect MuJoCo sensors and actuators to the selected assembly controller."""

import json
import os

import numpy as np

from assembly_scene import AssemblyScene, arm_geometry, camera_in_base
from carrier_scene import DEPTH, DOCK, GRIPS, HOME, MARKERS, PITCH, STROKE
from heavy_native import ControlInput, Event, LIBRARY, NativeBackend
from simulation import TAGS, Vision


def scene_calibration(vision, *, snapshot=False):
    """Only fixed calibration and kinematic geometry cross the bridge, never the part pose."""
    scene = vision.bench
    camera = camera_in_base(scene.data)
    limits = scene.arm.limits
    optics = {
        "width": vision.width,
        "height": vision.height,
        "camera_matrix": vision.K.ravel().tolist(),
        "distort_coeffs": [0] * 5,
        "T_base_camera": camera.ravel().tolist(),
    }
    cfg = {
        "marker_ids": TAGS,
        "marker_side_m": vision.length,
    }
    for i, links in enumerate(arm_geometry(scene.model)):
        side = ("left_", "right_")[i]
        cfg[side + "marker_m"] = MARKERS[i].tolist()
        cfg[side + "grip_m"] = GRIPS[i].tolist()
        for name, v in zip(("shoulder", "upper", "fore", "tool"), links, strict=True):
            cfg[side + name + "_m"] = v.tolist()
    cfg["dock_m"] = DOCK.tolist()
    cfg["dock_pitch_rad"] = float(PITCH)
    cfg["insert_depth_m"] = float(DEPTH)
    cfg["receiver_stroke_m"] = float(STROKE)
    cfg["joint_lower_rad"] = limits[:, 0].tolist()
    cfg["joint_upper_rad"] = limits[:, 1].tolist()

    def fields(values, indent=""):
        return "".join(f"{indent}{k}: {json.dumps(v, allow_nan=False)}\n" for k, v in values.items())

    # The in-memory C interface stays flat. Only the on-disk snapshot nests camera values.
    if snapshot:
        return "mujoco:\n" + fields(optics, "  ") + "\n" + fields(cfg)
    return fields(optics) + fields(cfg)


class FrameTags(dict):
    """Preserve the simulation timestamp when replaying the same exposure."""

    def __init__(self, detections, time):
        super().__init__(detections)
        self.time = time


class NativeVision(Vision):
    def __init__(self, game):
        super().__init__(game)
        try:
            self.backend = NativeBackend(
                scene_calibration(self), image_shape=(self.height, self.width, 3), tag_ids=TAGS
            )
        except Exception:
            self.close()
            raise

    def detect(self, rgb):
        return FrameTags(self.backend.detect(rgb), self.bench.data.time)


class NativeAssembly(AssemblyScene):
    """Read MuJoCo sensors, execute native commands, and mirror status for the Qt window."""

    def __init__(self, scene, camera_matrix=None, *, backend):
        super().__init__(scene)
        self.backend = backend
        self.hover = backend.hover
        self.ik = backend
        self.reset()

    def measure(self, tags):
        return self.backend.locate(tags, self.camera_in_base)

    def reset(self, placement=(0, 0, 0)):
        self.arm.advance_reference = self.backend.advance_reference
        self.reset_scene()
        self._attracting = False
        self._dispatch(Event.RESET)
        self.place(placement)

    def follow(self, rescan):
        event = Event.FOLLOW if rescan is not None else Event.MANUAL
        if not self._dispatch(event):
            return False
        self.rescan = rescan
        self.dragging = False
        return True

    def start(self, detections, *, lift_only=False, rescan=None):
        event = Event.LIFT_ONLY if lift_only else Event.START
        if not self._dispatch(event, detections, continuous=rescan is not None):
            return False
        self.rescan = rescan
        return True

    def toggle_pause(self):
        self.dragging = False
        self._dispatch(Event.TOGGLE_PAUSE)

    def _dispatch(self, event, detections=None, *, continuous=False):
        inputs = self._feedback(event, detections, continuous)
        out = self.backend.control(inputs)
        self._apply(out)
        self._update_status(out)
        return bool(out.accepted)

    def _feedback(self, event, detections, continuous):
        f = ControlInput(
            event=event, now=self.d.time, dragging=self.dragging, continuous=continuous
        )
        f.actual[:] = self.arm.actual
        f.reference[:] = self.arm.reference
        f.poles_ok = bool(self.poles.all())
        if detections is not None:
            # A cached mapping without its exposure time cannot authorize an insertion.
            f.frame_time = getattr(detections, "time", np.nan)
            f.camera_in_base[:] = self.camera_in_base.ravel()
            f.tags = self.backend.encode_tags(detections)
        if event == Event.TICK and self.running:
            # Update the force measurement at the current geometry before the latch check.
            if self._attracting:
                self.attract(True)
            f.depth[:], f.radial[:], f.alignment[:] = self.insertion
            f.gaps[:] = self.gaps
            f.pull[:] = self.pull
            f.held = bool(self.d.eq_active[self.holds].all())
            f.seated = bool(self.d.eq_active[self.seat])
            f.lift = self.bodies[0].xpos[2] - HOME[2]
            f.seat_error[:] = self.seat_error
            f.fitted_error[:] = self.fitted_error
        return f

    def _apply(self, out):
        if out.hold:
            self.arm.hold()
        if out.move:
            self.arm.move(np.ctypeslib.as_array(out.target))
        if out.attract >= 0 and self._attracting != bool(out.attract):
            self._attracting = bool(out.attract)
            self.attract(self._attracting)
        if out.grips >= 0:
            self.d.eq_active[self.holds] = bool(out.grips)
        if out.seat >= 0:
            self.d.eq_active[self.seat] = bool(out.seat)
        if out.set_receiver:
            self.receiver.ctrl[0] = out.receiver

    def _update_status(self, out):
        self.stage, self.started, self.next_sample = out.stage, out.started, out.next_sample
        self.frames, self.valid_frames = out.frames, out.valid_frames
        self.tracking, self.running = bool(out.tracking), bool(out.running)
        self.paused, self.lift_only = bool(out.paused), bool(out.lift_only)
        self.checked, self.settled = bool(out.checked), bool(out.settled)
        self.retracting = bool(out.retracting)
        self.error, self.warning = out.error.decode(), out.warning.decode()
        self.estimate = (np.array(out.estimate[:3]), out.estimate[3]) if out.has_estimate else None
        if not self.tracking:
            self.rescan = None
        if out.entered:
            self.log.append((self.stage, self.d.time - self.started, self.gaps, self.seat_error))

    def advance(self, n):
        while n > 0 and not self.paused:
            batch = min(n, 5)
            if self.tracking or self.running:
                due = self.tracking and self.d.time >= self.next_sample - 1e-9
                tags = self.rescan() if due and self.rescan is not None else None
                self._dispatch(Event.TICK, tags)
                if self.paused:
                    break
                if self.tracking:
                    remaining = round((self.next_sample - self.d.time) / self.scene.dt)
                    batch = min(batch, max(1, remaining))
            self.scene.step(batch)
            n -= batch


def assembly_vision(game):
    choice = os.environ.get("HEAVY_ARM_BACKEND", "auto")
    if choice not in ("auto", "cpp", "python"):
        raise ValueError("HEAVY_ARM_BACKEND 仅支持 auto、cpp 或 python")
    if choice == "cpp" or (choice == "auto" and LIBRARY.is_file()):
        if not LIBRARY.is_file():
            raise RuntimeError("未找到 C++ 动态库，请在项目根目录运行 ./run_heavy.sh")
        return NativeVision(game)
    return Vision(game)


def assembly_task(vision):
    if isinstance(vision, NativeVision):
        return NativeAssembly(vision.bench, vision.K, backend=vision.backend)
    from assembly import Assembly

    return Assembly(vision.bench, vision.K)


if __name__ == "__main__":
    from arm_scene import ArmScene

    with Vision(ArmScene()) as vision:
        print(scene_calibration(vision, snapshot=True), end="")
