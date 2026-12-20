"""Local dual-arm bench. All poses use metres, seconds, and radians internally."""

import json
from collections import deque
from datetime import datetime
from pathlib import Path

import cv2
import mujoco as mj
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parent
CAMERA = "hik_cs016"
TAGS = (17, 27)
SIDES = ("L", "R")
# Horizontal offset, centre-to-centre spacing and world Y of the two stands, in mm.
BOARD_DEFAULT = (0, 170, 578)
BOARD_RANGES = ((-60, 60), (120, 270), (560, 730))


def transform(frame):
    """Homogeneous transform from the local frame into the MuJoCo world."""
    T = np.eye(4)
    T[:3, :3] = frame.xmat.reshape(3, 3)
    T[:3, 3] = frame.xpos
    return T


def error_metrics(estimate, truth):
    delta = np.linalg.inv(truth) @ estimate
    theta = np.arccos(np.clip((np.trace(delta[:3, :3]) - 1) / 2, -1, 1))
    return {
        "position_mm": float(1000 * np.linalg.norm(delta[:3, 3])),
        "rotation_deg": float(np.degrees(theta)),
    }


class GainBadge:
    """Manual, simulated handling of the decorative token only."""

    def __init__(self, model, data):
        self.model, self.data = model, data
        self.joint = data.joint("badge_free")
        self.dock = data.body("badge_dock").xpos
        self.handle = model.body("badge_handle").mocapid[0]
        self.latch_id = model.equality("badge_latch").id
        self.hold_id = model.equality("badge_hold").id
        self.ring = model.geom("badge_ring")

    def reset(self):
        self.powered = True
        self.motion = None
        self.data.eq_active[self.hold_id] = False
        self.data.eq_active[self.latch_id] = True
        self.data.mocap_pos[self.handle] = self.dock
        self.joint.qpos[:] = [*self.dock, 1, 0, 0, 0]
        self.joint.qvel[:] = 0
        self._light()
        mj.mj_forward(self.model, self.data)

    @property
    def attached(self):
        return bool(self.data.eq_active[self.latch_id])

    @property
    def held(self):
        return bool(self.data.eq_active[self.hold_id])

    @property
    def gap(self):
        return float(np.linalg.norm(self.joint.qpos[:3] - self.dock))

    @property
    def seated(self):
        # A distant, tilted or still falling token cannot activate the bonus.
        return (self.gap < 0.002 and abs(self.joint.qpos[3]) > 0.999
                and np.linalg.norm(self.joint.qvel[:3]) < 0.05)

    @property
    def phase(self):
        if self.motion:
            return self.motion[0]
        if self.held:
            return "held"
        if self.attached:
            return "attached"
        return "resting" if self.seated else "free"

    def _light(self):
        material = "badge_lit" if self.attached else ("badge_gold" if self.powered else "slate")
        self.ring.matid[0] = self.model.mat(material).id

    def set_power(self, on):
        self.powered = bool(on)
        self.data.eq_active[self.latch_id] = self.powered and not self.held and (
            self.attached or self.seated
        )
        self._light()
        mj.mj_forward(self.model, self.data)

    def lift(self):
        if self.powered or self.held or not self.seated:
            return False
        self.data.mocap_pos[self.handle] = self.joint.qpos[:3]
        self.data.eq_active[self.hold_id] = True
        self.motion = ("lifting", self.data.time, self.joint.qpos[:3].copy(),
                       self.dock + [0, 0, 0.105])
        return True

    def place(self):
        if self.motion or not self.held:
            return False
        self.motion = ("placing", self.data.time, self.data.mocap_pos[self.handle].copy(),
                       self.dock + [0, 0, 0.008])
        return True

    def before_step(self):
        if self.motion:
            direction, start, a, b = self.motion
            u = min(1.0, (self.data.time - start) / 0.7)
            self.data.mocap_pos[self.handle] = a + (b - a) * (u * u * (3 - 2 * u))
            if u >= 1:
                self.motion = None
                if direction == "placing":
                    # Release above the pad. Gravity and contact finish the move.
                    self.data.eq_active[self.hold_id] = False
        if self.powered and not self.held and not self.attached and self.seated:
            self.data.eq_active[self.latch_id] = True
            self._light()

    def snapshot(self):
        return {"powered": self.powered, "attached": self.attached, "held": self.held,
                "phase": self.phase, "gap_mm": 1000 * self.gap}


class Bench:
    """A deterministic controller shared by the desktop tool and the checks."""

    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "scene.xml"))
        self.data = mj.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.boards = [self.model.body(s + "_target").mocapid[0] for s in SIDES]
        self.arm_joints = self.model.actuator_trnid[:, 0].copy()
        self.badge = GainBadge(self.model, self.data)
        self.queue = deque()
        self.reset()

    def reset(self, name="ready"):
        mj.mj_resetDataKeyframe(self.model, self.data, self.model.key(name).id)
        self.stop()
        self.pose = name
        mj.mj_forward(self.model, self.data)
        self.badge.reset()

    @property
    def arm_qpos(self):
        return self.data.qpos[self.model.jnt_qposadr[self.arm_joints]]

    @property
    def arm_qvel(self):
        return self.data.qvel[self.model.jnt_dofadr[self.arm_joints]]

    def set_boards(self, offset, spacing, y):
        values = np.array([offset, spacing, y], dtype=float)
        limits = np.array(BOARD_RANGES)
        if not np.all((limits[:, 0] <= values) & (values <= limits[:, 1])):
            raise ValueError("标记板超出台面调节范围")
        for i, sign in zip(self.boards, (-1, 1)):
            self.data.mocap_pos[i, :2] = [(offset + sign * spacing / 2) * 0.001, y * 0.001]
        mj.mj_forward(self.model, self.data)

    def stop(self):
        self.queue.clear()
        self.manual = self.data.ctrl.copy()
        self.demo = False
        self.pose = None

    def set_joint(self, index, degrees):
        if self.queue:
            self.stop()
        self.pose = None
        self.manual[index] = np.clip(np.radians(degrees), *self.model.actuator_ctrlrange[index])

    @property
    def targets(self):
        return self.data.ctrl if self.queue else self.manual

    def move_to(self, pose):
        # Direct interpolation between these two presets swings the new wrist
        # through the default panels. Retract via the clear ready posture.
        retract = {self.pose, pose} == {"cad", "inspect"}
        self.stop()
        self.pose = pose
        if retract:
            self._add_segment("ready")
        self._add_segment(pose)

    def demonstrate(self):
        self.stop()
        self.demo = True
        for pose in ("ready", "inspect", "ready", "cad", "ready"):
            self._add_segment(pose)

    def _add_segment(self, pose):
        start = self.queue[-1][2] if self.queue else self.data.ctrl.copy()
        end = self.model.key(pose).ctrl.copy()
        delta = np.max(np.abs(end - start))
        duration = max(1.65, np.degrees(delta) / 46) if delta > 1e-5 else 0.0
        begin = self.queue[-1][-1] if self.queue else self.data.time
        self.queue.append((pose, start, end, begin, duration, begin + duration + 0.7))

    def step(self, n=1):
        # The virtual handle and servo targets move. MuJoCo integrates all bodies.
        d = self.data
        for _ in range(n):
            if self.queue:
                pose, start, end, begin, duration, finish = self.queue[0]
                u = min(1.0, (d.time + self.dt - begin) / duration) if duration else 1.0
                d.ctrl[:] = start + (end - start) * (u * u * (3 - 2 * u))
                if d.time + self.dt >= finish - 1e-10:
                    self.queue.popleft()
                    if not self.queue:
                        self.stop()
                        self.pose = pose
            else:
                rate = np.radians(80) * self.dt
                d.ctrl[:] += np.clip(self.manual - d.ctrl, -rate, rate)
            self.badge.before_step()
            mj.mj_step(self.model, d)
        # mj_step leaves site positions at the previous dynamics evaluation.
        mj.mj_forward(self.model, d)

    def frames(self):
        d = self.data
        T_wc = transform(d.site("optical_cv"))
        T_cw = np.linalg.inv(T_wc)
        base = {s: transform(d.body(s + "_base")) for s in SIDES}
        return {
            "T_world_badge": transform(d.body("badge")),
            "T_world_badge_dock": transform(d.body("badge_dock")),
            "T_world_camera": T_wc,
            "T_base_camera": {s: np.linalg.inv(base[s]) @ T_wc for s in SIDES},
            "T_world_base": base,
            "T_world_tcp": {s: transform(d.site(s + "_tcp")) for s in SIDES},
            "T_camera_tag": {i: T_cw @ transform(d.site(f"tag_{i}")) for i in TAGS},
        }


class Vision:
    """Render raw RGB and estimate tag pose from pixels without ground-truth input."""

    def __init__(self, bench):
        self.bench = bench
        m = bench.model
        cam = m.camera(CAMERA).id
        w, h = map(int, m.cam_resolution[cam])
        self.width, self.height = w, h
        f = 0.5 * h / np.tan(np.radians(m.cam_fovy[cam]) * 0.5)
        self.K = np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1.0]])
        self.length = float(m.numeric("tag_side_m").data[0])
        self.points = (
            np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], dtype=float)
            * self.length
            / 2
        )
        params = cv2.aruco.DetectorParameters()
        # The two horizontal covers are foreshortened in the head camera.
        # Fit their long edges rather than searching a square corner patch.
        params.cornerRefinementMethod = (
            cv2.aruco.CORNER_REFINE_APRILTAG
            if getattr(bench, "markers", False)
            else cv2.aruco.CORNER_REFINE_SUBPIX
        )
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params
        )
        # Use a single GL context for both views. The optical view is never cropped.
        self.renderer = mj.Renderer(m, width=w, height=h)

    def close(self):
        self.renderer.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def render(self, camera=CAMERA, options=None):
        self.renderer.update_scene(self.bench.data, camera, scene_option=options)
        return self.renderer.render()

    def detect(self, rgb):
        if rgb.shape != (self.height, self.width, 3):
            raise ValueError("Expected the native, uncropped RGB frame")
        corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
        out = {}
        if ids is None:
            return out
        for index, tag in enumerate(ids.ravel().tolist()):
            if tag not in TAGS:
                continue
            points = corners[index].reshape(4, 2).astype(float)
            ok, r, t = cv2.solvePnP(
                self.points, points, self.K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if not ok:
                continue
            r, t = cv2.solvePnPRefineLM(self.points, points, self.K, None, r, t)
            if t[2, 0] <= 0 or not np.isfinite([r, t]).all():
                continue
            T = np.eye(4)
            T[:3, :3] = cv2.Rodrigues(r)[0]
            T[:3, 3] = t.ravel()
            projected = cv2.projectPoints(self.points, r, t, self.K, None)[0].reshape(4, 2)
            rms = np.sqrt(np.mean(np.sum((projected - points) ** 2, axis=1)))
            out[tag] = {"T_camera_tag": T, "corners_px": points, "reprojection_rms_px": float(rms)}
        return out

    def capture(self, directory=ROOT / "output"):
        rgb = self.render()
        estimates = self.detect(rgb)
        frames = self.bench.frames()
        for i, item in estimates.items():
            item["error"] = error_metrics(item["T_camera_tag"], frames["T_camera_tag"][i])
        d = self.bench.data
        payload = {
            "sim_time_s": d.time,
            "camera": {
                "name": CAMERA,
                "resolution_wh": [self.width, self.height],
                "K": self.K,
                "distortion": [0] * 5,
                "axes": "x right, y down, z forward",
                "model": "ideal pinhole, uncalibrated",
            },
            "transform_convention": "T_A_B maps B to A, homogeneous column vectors in metres",
            "tag_dictionary": "DICT_4X4_50",
            "tag_side_m": self.length,
            "joints": [self.bench.model.joint(int(i)).name for i in self.bench.arm_joints],
            "qpos_rad": self.bench.arm_qpos,
            "qvel_rad_s": self.bench.arm_qvel,
            "ctrl_rad": d.ctrl,
            "badge": self.bench.badge.snapshot(),
            "ground_truth": frames,
            "detections": estimates,
        }
        path = Path(directory) / datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
        path.mkdir(parents=True)
        Image.fromarray(rgb).save(path / "rgb.png")
        (path / "frame.json").write_text(
            json.dumps(payload, default=lambda x: x.tolist(), indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        return path
