"""Python reference controller for comparisons and installations without heavy_sim."""

from math import acos, atan2, cos, hypot, sin

import numpy as np

from arm_vision import displacement, locate, rotation
from assembly_scene import AssemblyScene, FRAME_DT, STEPS, arm_geometry
from carrier_scene import AXIS, DEPTH, DOCK, GRIPS, HOME, PITCH, STROKE, pitch_matrix

HOVER = 0.048  # Metres above the inserts, about 33 mm above the guide lips.


class SocketIK:
    """Analytic branch for the two Z-X-X-X chains with a specified tool pitch."""

    def __init__(self, model, limits):
        self.limits = limits
        self.arms = arm_geometry(model)

    def solve(self, centre, yaw=0, pitch=0):
        q = []
        axes = rotation(yaw) @ pitch_matrix(pitch)
        for (origin, u, v, t), pad in zip(self.arms, GRIPS, strict=True):
            x, y, z = centre + axes @ pad - origin
            dx = u[0] + v[0] + t[0]
            if hypot(x, y) <= abs(dx):
                raise ValueError("圆槽过于靠近回转轴")
            forward = np.sqrt(x * x + y * y - dx * dx)
            j1 = atan2(y, x) - atan2(forward, dx)
            reach = hypot(t[1], t[2])
            forward -= reach * sin(pitch)
            z += reach * cos(pitch)
            a, b = hypot(*u[1:]), hypot(*v[1:])
            scale = (forward**2 + z**2 - a * a - b * b) / (2 * a * b)
            if abs(scale) > 1:
                raise ValueError("圆槽超出双臂工作范围")
            bend = -acos(scale)
            j2 = atan2(z, forward) - atan2(b * sin(bend), a + b * cos(bend)) - atan2(u[2], u[1])
            j3 = bend + atan2(u[2], u[1]) - atan2(v[2], v[1])
            j4 = pitch - atan2(t[1], -t[2]) - j2 - j3
            q.extend([j1, j2, j3, j4])
        q = np.array(q)
        if not np.all((q >= self.limits[:, 0]) & (q <= self.limits[:, 1])):
            raise ValueError("轨迹超出关节限位")
        return q


class Assembly(AssemblyScene):
    """Python reference controller for regression tests and builds without the native library."""

    backend = None

    def __init__(self, scene, camera_matrix=None):
        super().__init__(scene)
        self.camera_matrix = camera_matrix
        self.hover = HOVER
        self.ik = SocketIK(scene.model, self.arm.limits)
        self.reset()

    def measure(self, tags):
        return locate(tags, self.camera_in_base, self.camera_matrix)

    @property
    def retracting(self):
        return self.retract is not None

    def toggle_pause(self):
        self.dragging = False
        self.paused = not self.paused
        if self.tracking:
            self.next_sample = self.d.time
        if not self.paused and self.stage == 5:
            self.lift_only = False

    def reset(self, placement=(0, 0, 0)):
        self.arm.advance_reference = None
        self.reset_scene()
        self.stage = 0
        self.error = ""
        self.paused = False
        self.lift_only = False
        self.estimate = None
        self.checked = False
        self.started = 0.0
        self.retract = None
        self._reset_tracking()
        self.place(placement)

    def _reset_tracking(self):
        self.next_sample = self.d.time
        self.frames = 0
        self.valid_frames = 0
        self.warning = ""
        self.anchor = None
        self.settled = False
        self.still_since = self.d.time

    @property
    def tracking(self):
        return self.rescan is not None and self.stage <= 2 and not self.error

    def follow(self, rescan):
        """Install a fresh image source, or pass None to return to joint control."""
        if self.stage != 0 or self.paused:
            return False
        self.arm.hold()
        self.error = ""
        self.rescan = rescan
        self.estimate = None
        self.dragging = False
        self._reset_tracking()
        return True

    def _interrupt_insertion(self):
        # Upon reacquisition first retract vertically along the *previous* guide axes.
        self.attract(False)
        self.arm.hold()
        self.retract = self.ik.solve(self.approach, self.yaw)
        self.stage = 1
        self.checked = False
        self.anchor = None
        self.settled = False

    def sample(self):
        """Advance visual servoing once per exposure, independent of the GUI timer."""
        self.next_sample = self.d.time + FRAME_DT
        self.frames += 1
        try:
            pose = self.measure(self.rescan())
            centre, yaw = pose
            above = centre + [0, 0, self.hover]
            target = self.ik.solve(above, yaw)
            self.ik.solve(centre, yaw)
        except ValueError as e:
            if self.stage == 2:
                self._interrupt_insertion()
            if self.valid_frames or not self.warning:
                self.arm.hold()
            self.warning = str(e)
            self.valid_frames = 0
            self.estimate = self.anchor = None
            self.settled = False
            return
        self.valid_frames += 1
        if self.valid_frames < 2:
            self.warning = "正在确认双标记"
            return
        self.warning = ""
        if self.stage == 2:
            # Guard against slow drift as well as one-frame jumps. Never chase sideways
            # through a lip. Reacquire at hover height before descending again.
            if displacement(pose, self.anchor) > 0.0013:
                self._interrupt_insertion()
            else:
                # Suppress subpixel chatter when the two tips contact the inserts.
                if displacement(pose, self.estimate) > 0.00045:
                    self.estimate = pose
                return
        self.estimate = pose
        if self.retract is not None:
            self.arm.move(self.retract)
            if np.max(abs(self.arm.actual - self.retract)) < np.deg2rad(0.15):
                self.retract = None
            return
        self.arm.move(target)
        if (
            self.dragging
            or self.anchor is None
            or displacement(pose, self.anchor) > 0.0008
            or np.max(abs(self.arm.actual - target)) > np.deg2rad(0.10)
        ):
            self.still_since = self.d.time
            self.anchor = pose
        self.settled = self.d.time - self.still_since >= 0.25 - 1e-9
        if self.stage == 1 and self.settled:
            if not self.poles.all():
                self.fail("电磁铁组不完整，未入槽")
                return
            try:
                self.plan(centre, yaw)
            except ValueError as e:
                self.fail(str(e))
                return
            self.anchor = pose
            self.checked = True
            self.next_stage()

    @property
    def running(self):
        return 0 < self.stage < len(STEPS) - 1 and not self.error

    def plan(self, centre, yaw):
        self.estimate = (centre, yaw)
        self.approach = above = centre + [0, 0, self.hover]
        self.yaw = yaw
        # After clearing the tray, retract 30 mm to leave reach for a rotated part.
        lifted = centre + [0, -0.030, 0.089]
        high = DOCK + AXIS * 0.085
        clear = DOCK + pitch_matrix(PITCH)[:, 2] * 0.090
        # Retract while rising to clear the front of the receiver.
        transit = (lifted + high) * 0.5 + [0, 0, 0.048]
        self.segments = [
            None,  # Stage 1 tracks the live images instead of replaying a timed path.
            (above, centre, 1.0),
            (centre, centre, 0.15),
            (centre, lifted, 1.35),
            (lifted, high, 3.0),
            (high, DOCK, 1.6),
            (DOCK, DOCK, 0.16),
            (DOCK, clear, 1.35),
        ]
        self.transit = transit
        self.durations = [s[2] for s in self.segments[1:]]
        # Reject an unreachable path before the arms start to move.
        for stage in range(2, 9):
            for u in np.linspace(0, 1, 21):
                self.command(stage, u)

    def start(self, detections, *, lift_only=False, rescan=None):
        if self.stage != 0 or self.paused or self.dragging:
            return False
        try:
            pose = self.measure(detections)
            self.ik.solve(pose[0] + [0, 0, self.hover], pose[1])
            if rescan is None:
                raise ValueError("取件需要连续相机画面")
        except ValueError as e:
            self.arm.hold()
            if not self.tracking:
                self.error = str(e)
            return False
        self.follow(rescan)
        self.estimate = pose
        self.lift_only = lift_only
        self.started = self.d.time
        self.next_stage()
        return True

    def command(self, stage, u):
        a, b, _ = self.segments[stage - 1]
        p = a + (b - a) * u
        yaw = self.yaw if stage <= 4 else 0.0
        pitch = PITCH if stage >= 6 else 0
        if stage == 2:
            centre, yaw = self.estimate
            p = centre + [0, 0, self.hover * (1 - u)]
        if stage == 4:
            p[1] = a[1] + (b[1] - a[1]) * max(0, (u - 0.22) / 0.78) ** 1.6
        if stage == 5:
            pitch = PITCH * u
            p = (1 - u) ** 2 * a + 2 * u * (1 - u) * self.transit + u**2 * b
            yaw = self.yaw * (1 - u)
        return self.ik.solve(p, yaw, pitch)

    def next_stage(self):
        self.stage += 1
        if self.stage == 5 and self.lift_only:
            self.paused = True
        self.begin = self.d.time
        self.log.append((self.stage, self.begin - self.started, self.gaps.copy(), self.seat_error))

    def fail(self, text):
        self.attract(False)
        self.arm.hold()
        self.error = text

    def update(self):
        elapsed = self.d.time - self.begin
        duration = self.durations[self.stage - 2]
        u = min(1.0, elapsed / duration)
        try:
            self.arm.move(self.command(self.stage, u * u * (3 - 2 * u)))
        except ValueError as e:
            self.fail(str(e))
            return
        if self.stage == 2:
            if not self.poles.all():
                self.fail("电磁铁组不完整，未吸取")
                return
            self.attract(True)
        if self.stage == 8 and not self.d.eq_active[self.seat]:
            self.fail("车端固定失效，已停止回收")
            return
        if self.stage == 8 and u >= 0.50:
            # Only draw the receiver in once both tools have cleared the guides.
            if self.insertion[0].max() > -0.008:
                self.fail("末端尚未退出圆槽，接收座已停止")
                return
            v = min(1, (u - 0.50) / 0.48)
            self.receiver.ctrl[0] = -STROKE * v * v * (3 - 2 * v)
        if 3 <= self.stage <= 7 and (
            not self.d.eq_active[self.holds].all()
            or self.gaps.max() > 0.005
            or not self.poles.all()
        ):
            self.d.eq_active[self.holds] = False
            self.fail("吸合偏差过大，已停止搬运")
            return
        if elapsed < duration + 0.40:
            return
        if (self.arm.moving and self.stage != 2) or np.max(
            abs(self.arm.actual - self.arm.target)
        ) > np.deg2rad(1.3):
            if elapsed > duration + 2.5:
                self.fail("关节未到位，请检查姿态与接触")
            return
        if self.stage == 2:
            # Only a fresh, valid observation can authorize the physical latch.
            if self.next_sample - self.d.time < FRAME_DT - 1e-8:
                return
            depth, lateral, alignment = self.insertion
            if (
                np.any(np.abs(DEPTH - depth) > 0.0015)
                or np.any(lateral > 0.0015)
                or np.any(alignment < cos(np.deg2rad(3)))
                or self.gaps.max() > 0.002
            ):
                self.fail("双臂未同时插入两侧圆槽，未吸取")
                return
            if not self.poles.all() or np.any(self.pull <= 0):
                self.fail("电磁铁组不完整，未吸取")
                return
            self.attract(False)
            try:
                self.plan(*self.estimate)
            except ValueError as e:
                self.fail(str(e))
                return
            self.rescan = None
            self.d.eq_active[self.holds] = True
        if self.stage == 4 and self.d.body("carrier").xpos[2] < HOME[2] + 0.07:
            self.fail("移动端未离开平台，已停止搬运")
            return
        if self.stage == 6:
            distance, angle = self.seat_error
            if distance > 0.004 or angle > np.deg2rad(3):
                self.fail("安装位偏差过大，保留两组电磁铁吸合")
                return
            self.d.eq_active[self.seat] = True
        if self.stage == 7:
            distance, angle = self.seat_error
            if not self.d.eq_active[self.seat] or distance > 0.001 or angle > np.deg2rad(1):
                self.fail("车端尚未固定，保留两组电磁铁吸合")
                return
            self.d.eq_active[self.holds] = False
        if self.stage == 8:
            distance, angle = self.fitted_error
            if not self.d.eq_active[self.seat] or distance > 0.001 or angle > np.deg2rad(1):
                self.fail("装配后检查未通过")
                return
        self.next_stage()

    def advance(self, n):
        while n > 0 and not self.paused:
            batch = min(n, 5)
            if self.tracking:
                if self.d.time >= self.next_sample - 1e-9:
                    self.sample()
                remaining = int(round((self.next_sample - self.d.time) / self.scene.dt))
                batch = min(batch, max(1, remaining))
            if self.running and self.stage >= 2:
                self.update()
                if self.paused:
                    break
            self.scene.step(batch)
            n -= batch
