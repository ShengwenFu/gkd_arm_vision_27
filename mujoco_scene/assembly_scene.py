"""Shared sensors, magnetic forces and geometry for the MuJoCo assembly task."""

from math import acos, cos, hypot, pi, sin

import mujoco as mj
import numpy as np

from carrier_scene import DEPTH, HOME, POLE_OFFSETS, POLES, PULL_PER_POLE, PULL_RANGE
from simulation import SIDES, transform

FRAME_DT = 0.05
# Game input bounds on the edge of the tray, in mm, mm, degrees.
DRAG_LIMITS = np.array([[-50, 50], [-16, 14], [-9, 9]])


def arm_geometry(model):
    """Shoulder and local link offsets shared by both inverse kinematics implementations."""
    arms = []
    for s in SIDES:
        origin = model.body(s + "_base").pos + model.body(s + "_upper").pos
        u = model.body(s + "_fore").pos
        v = model.body(s + "_wrist").pos
        t = model.site(s + "_tcp").pos
        arms.append((origin, u, v, t))
    return arms


# These labels follow the public assembly::Trajectory::Stage values.
STEPS = (
    "等待识别",
    "移至两侧圆槽上方",
    "双臂垂直入槽",
    "两组电磁铁吸合",
    "抬升移动端",
    "移至车端",
    "沿导向轴送入",
    "车端吸合",
    "撤臂与接收座回收",
    "装配完成",
)


def camera_in_base(data):
    """Fixed-head extrinsic shared by the controller and the calibration export."""
    return np.linalg.inv(transform(data.body("base"))) @ transform(data.site("optical_cv"))


class AssemblyScene:
    """Shared MuJoCo geometry, measurements and physical interaction for both controllers."""

    def __init__(self, scene):
        self.scene = scene
        self.arm = scene.arm
        self.d = scene.data
        self.holds = [
            scene.model.equality(s + suffix).id for s in SIDES for suffix in ("_hold", "_align")
        ]
        self.poles = np.ones((2, POLES), dtype=bool)
        self.pull = np.zeros(2)
        self.bodies = [self.d.body(n) for n in ("carrier", "L_wrist", "R_wrist")]
        self.receiver = self.d.actuator("receiver")
        self.seat = scene.model.equality("seated").id
        self.camera_in_base = camera_in_base(self.d)

    def reset_scene(self):
        self.scene.reset()
        self.poles[:] = True
        self.pull[:] = 0
        self.dragging = False
        self.log = []
        self.rescan = None

    def place(self, placement):
        """External manipulation of the free body only. No command goes to the arms."""
        if self.paused or self.stage > 1 or self.retracting or self.d.eq_active.any():
            return False
        values = np.asarray(placement, dtype=float)
        if values.shape != (3,) or not np.all(np.isfinite(values)):
            raise ValueError("需要水平位移、前后位移和偏航角")
        self.placement = np.clip(values, *DRAG_LIMITS.T)
        dx, dy, yaw = self.placement
        joint = self.d.joint("carrier_free")
        joint.qpos[:3] = HOME - np.array([dx, dy, 0.0]) * 0.001
        angle = (pi + np.deg2rad(yaw)) / 2
        joint.qpos[3:] = [cos(angle), 0, 0, sin(angle)]
        joint.qvel[:] = 0
        mj.mj_forward(self.scene.model, self.d)
        return True

    @property
    def gaps(self):
        return np.array(
            [
                np.linalg.norm(self.d.site(s + "_tcp").xpos - self.d.site(s + "_pad").xpos)
                for s in SIDES
            ]
        )

    @property
    def insertion(self):
        """Depth below each lip, transverse error and tool/guide axis cosine."""
        rows = []
        for side in SIDES:
            rim = self.d.site(side + "_mouth")
            tool = self.d.site(side + "_tcp")
            frame = rim.xmat.reshape(3, 3).T
            x, y, z = frame @ (tool.xpos - rim.xpos)
            rows.append((-z, hypot(x, y), -frame[2] @ tool.xmat.reshape(3, 3)[:, 2]))
        return np.array(rows).T

    def attract(self, enabled):
        # A bounded local attraction for the final millimetres. Opposite forces
        # act at the tips and inserts. No suction outside the mouths or at a distance.
        self.pull[:] = 0
        for body in self.bodies:
            body.xfrc_applied[:] = 0
        if not enabled:
            return
        depth, radial, alignment = self.insertion
        for i, side in enumerate(SIDES):
            remaining = DEPTH - depth[i]
            if not (
                -0.0005 <= remaining < PULL_RANGE
                and radial[i] < 0.002
                and alignment[i] >= cos(np.deg2rad(3))
            ):
                continue
            pad = self.d.site(side + "_pad")
            tcp = self.d.site(side + "_tcp")
            frame = pad.xmat.reshape(3, 3)
            up = frame[:, 2]
            normal = tcp.xmat.reshape(3, 3)[:, 2]
            points = pad.xpos + POLE_OFFSETS @ frame.T
            # Intersect each pole's line of action with the tilted tool face.
            gaps = ((tcp.xpos - points) @ normal) / (up @ normal)
            strengths = self.poles[i] * PULL_PER_POLE * np.clip(1 - gaps / PULL_RANGE, 0, 1) ** 2
            self.pull[i] = strengths.sum()
            if self.pull[i] == 0:
                continue
            point = strengths @ points / self.pull[i]
            force = self.pull[i] * up
            for body, f in ((self.bodies[0], force), (self.bodies[i + 1], -force)):
                body.xfrc_applied[:3] += f
                body.xfrc_applied[3:] += np.cross(point - body.xipos, f)

    def frame_error(self, name):
        dock = self.d.site(name)
        part = self.d.site("carrier_frame")
        difference = dock.xmat.reshape(3, 3).T @ part.xmat.reshape(3, 3)
        return np.linalg.norm(dock.xpos - part.xpos), acos(
            np.clip((difference.trace() - 1) / 2, -1, 1)
        )

    @property
    def seat_error(self):
        return self.frame_error("dock_frame")

    @property
    def fitted_error(self):
        return self.frame_error("installed_frame")
