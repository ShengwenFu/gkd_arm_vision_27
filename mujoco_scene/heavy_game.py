"""One field and render model, with a fast planar plant and a free-body stair solver."""

from math import cos, sin, pi, hypot, remainder, atan2
from concurrent.futures import ThreadPoolExecutor
from threading import Event

import mujoco as mj
import numpy as np

from heavy_drive import HeavyScene, WHEELS
from stairs import Stairs, Stage, TITLES

SPINS = ("front_spin_left", "front_spin_right", "rear_spin_left", "rear_spin_right")
SIGNS = np.array([-1, 1, -1, 1])


def heading(quat):
    w, x, y, z = quat
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class HeavyGame:
    def __init__(self, *, assembly=False):
        self.stairs = st = Stairs(assembly=assembly)
        self.flat = HeavyScene(chassis_mass=13.903, assembly=assembly)
        self.model, self.data = st.model, st.data
        self.wheel_q = [self.model.joint(n).qposadr[0] for n in SPINS]
        self.flat_q = [self.flat.model.joint(n).qposadr[0] for n in WHEELS]
        self.arms = self.flat.arm.q
        self.offset = self.model.body("upper_deck").pos[0]
        self.start = st.qpos[:2].copy() + [self.offset, 0.0]
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="MuJoCo")
        self.future = None
        self.halt = Event()
        self.reset()

    def join(self):
        self.halt.set()
        if self.future is not None:
            task, self.future = self.future, None
            try:
                task.result()
            except RuntimeError as error:
                self.failure = str(error)
                self.paused = True

    def close(self):
        try:
            self.join()
        finally:
            self.worker.shutdown()
            self.stairs.close()

    def reset(self):
        self.join()
        self.stairs.reset()
        self.flat.reset()
        self.active = self.paused = False
        self.route = []
        self.result = ""
        self.failure = ""
        self.stance = self.stairs.qpos.copy()
        self.stance_yaw = heading(self.stance[3:7])
        self.wheel_phase = np.zeros(4)
        self.sync_flat()

    def sync_flat(self):
        # No second chassis is drawn. In cruise the two suspension loops are held at rest.
        d, fd = self.data, self.flat.data
        d.qpos[:] = self.stance
        x, y, theta = fd.qpos[:3]
        a = theta + pi / 2
        d.qpos[:2] = (x - self.offset * cos(a), y - self.offset * sin(a))
        turn = (a - self.stance_yaw) / 2
        mj.mju_mulQuat(d.qpos[3:7], np.array([cos(turn), 0.0, 0.0, sin(turn)]), self.stance[3:7])
        d.qpos[self.wheel_q] = fd.qpos[self.flat_q] * SIGNS
        d.qpos[-8:] = fd.qpos[self.arms]
        if self.flat.assembly:
            # Match the flat plant's base datum, including the 2.3 mm ride-height offset.
            d.qpos[2] = -self.model.body("upper_deck").pos[2]
            from carrier_scene import AXIS, DOCK

            self.model.body("carrier_dock").pos[:] = (
                DOCK + AXIS * fd.joint("receiver_slide").qpos[0]
            )
            prop = fd.body("carrier")
            idx = self.model.body("carrier").mocapid[0]
            d.mocap_pos[idx] = prop.xpos
            d.mocap_quat[idx] = prop.xquat
        d.time = fd.time
        mj.mj_fwdPosition(self.model, d)

    def request(self):
        if self.failure or self.flat.assembly:
            return
        if self.active:
            if self.paused and self.stairs.stage != Stage.FAILED:
                self.paused = False
                self.launch()
            else:
                self.pause()
            return
        if self.route:
            self.pause()
            return
        self.flat.input(None)
        self.result = ""
        x, y = self.flat.data.qpos[:2]
        self.route = []
        # Approach from either of the two outer aisles, or directly from the centre.
        if abs(x) > 1.20:
            side = 1 if x > 0 else -1
            if side * y < 1.55:
                if abs(x) < 3.98:
                    self.result = "请先驶入中央或外侧通道"
                    return
                self.route.append((side * 4.65, side * 2.0))
            self.route.append((side * 0.35, side * 2.0))
        if abs(y - 0.55) > 0.35 or self.route:
            self.route.append((0.35, 0.55))
        self.route.append(tuple(self.start))
        self.deadline = self.flat.data.time + 35

    def pause(self):
        self.flat.input(None)
        self.route = []
        if self.active:
            self.join()
            self.paused = True
            self.receive()

    def drive(self, n):
        if self.active:
            return
        d = self.flat.data
        while n > 0 and self.route:
            x, y, theta = d.qpos[:3]
            dx, dy = self.route[0][0] - x, self.route[0][1] - y
            distance = hypot(dx, dy)
            turn = remainder(-pi / 2 - theta, 2 * pi)
            if d.time > self.deadline or d.ncon:
                self.pause()
                self.result = "引导中断，请移至开阔处"
                break
            if len(self.route) > 1 and distance < 0.07:
                self.route.pop(0)
                continue
            if distance < 0.0001 and abs(turn) < 0.0001 and max(abs(d.qvel[:3])) < 0.001:
                self.begin()
                return
            gain = min(3.0, 1 / max(distance, 1e-6))
            self.flat.velocity(
                gain * (dx * cos(theta) + dy * sin(theta)),
                gain * (-dx * sin(theta) + dy * cos(theta)),
                3 * turn,
            )
            batch = min(5, n)
            self.flat.step(batch)
            n -= batch
        if n:
            self.flat.step(n)
        self.sync_flat()

    def begin(self):
        self.route = []
        self.flat.input(None)
        self.wheel_phase = self.flat.data.qpos[self.flat_q] * SIGNS
        self.stairs.reset()
        self.stairs.sync(self.wheel_q, self.wheel_phase)
        self.active = True
        self.paused = False
        self.launch()

    def launch(self):
        self.halt.clear()
        self.latest = self.stairs.frame.copy()
        self.future = self.worker.submit(self.compute)

    def compute(self):
        # Only this worker advances C++. The UI consumes complete immutable snapshots.
        st = self.stairs
        buf = st.frame.copy()
        while not self.halt.is_set():
            stage = Stage(int(buf[1]))
            if stage == Stage.FAILED or (stage == Stage.LANDED and buf[0] - buf[13] >= 0.7):
                break
            st.run_into(-2 if stage == Stage.COMPLETE else 80, buf)
            self.latest = buf.copy()

    def receive(self):
        st = self.stairs
        if self.future is not None and self.future.done():
            self.join()
        st.frame[:] = self.latest
        st.sync(self.wheel_q, self.wheel_phase)
        if self.failure or st.stage == Stage.FAILED:
            self.paused = True
            self.result = "越障未完成，请复位"
        elif st.done:
            self.join()
            self.finish()

    def finish(self):
        # Return the actual landing position, heading, wheel phase and arm configuration.
        st = self.stairs
        fd = self.flat.data
        self.stance = st.qpos.copy()
        a = self.stance_yaw = heading(st.qpos[3:7])
        self.flat.input(None)
        self.flat.feedback_mps.fill(0.0)
        fd.qpos[:3] = (
            st.qpos[0] + self.offset * cos(a),
            st.qpos[1] + self.offset * sin(a),
            a - pi / 2,
        )
        fd.qpos[self.flat_q] = self.data.qpos[self.wheel_q] * SIGNS
        fd.qpos[self.arms] = st.qpos[-8:]
        fd.qvel[:] = 0
        fd.time += st.frame[0]
        mj.mj_forward(self.flat.model, fd)
        self.active = self.paused = False
        self.result = f"往返完成  ·  {st.frame[13]:.2f} s"
        self.sync_flat()

    @property
    def status(self):
        if self.active:
            if self.failure or self.stairs.stage == Stage.FAILED:
                return self.result
            return (
                "已暂停" if self.paused else TITLES[self.stairs.stage]
            ) + f"  ·  {self.stairs.frame[0]:.2f} s"
        if self.route:
            return "自动驶向右侧高台"
        if self.flat.data.ncon:
            return "场地接触"
        return self.result or ("自旋开启" if self.flat.command.spin else "自由驾驶")
