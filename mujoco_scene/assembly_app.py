"""Heavy game • dual-arm alignment, lifting and handoff."""

import argparse
import sys
import time
from pathlib import Path

import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QFont, QShortcut
from PySide6.QtWidgets import QApplication, QGridLayout, QMessageBox, QVBoxLayout, QWidget

from app import COLORS, ORANGE, STYLES, TEAL, Control, ImageView, Logo, button, label, panel, row
from assembly_scene import FRAME_DT, STEPS
from carrier_scene import DEPTH, HOME, POLES, RIM
from arm_scene import ArmScene, scene_options
from heavy_backend import assembly_task, assembly_vision
from simulation import SIDES, transform

# Lateral, forward (millimetres) and yaw (degrees) in the parked vehicle's axes.
POSITIONS = ((0, 0, 0), (4, 3, 1), (-4, 4, -2), (7, -2, 1.5), (-7, 0, 1), (2, 5, 2))


class AssemblyView(ImageView):
    recenter = Signal()
    grab_started = Signal()

    def __init__(self, task):
        super().__init__(task.scene.model)
        self.task = task
        self.setToolTip("视觉跟随时左拖平移，右拖或 Shift + 左拖转动。关闭跟随后左拖旋转视角。")

    def plane_point(self, pos):
        """Unproject through the centred, cropped image onto the guide lip plane."""
        cam = self.camera
        az, el = np.radians([cam.azimuth, cam.elevation])
        right = np.array([np.sin(az), -np.cos(az), 0.0])
        forward = np.array([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
        up = np.cross(right, forward)
        eye = cam.lookat - cam.distance * forward
        h = max(self.height(), self.width() * self.image.height() / max(1, self.image.width()))
        scale = 2 * np.tan(np.deg2rad(self.model.vis.global_.fovy / 2)) / h
        ray = forward + scale * (
            (pos.x() - self.width() / 2) * right + (self.height() / 2 - pos.y()) * up
        )
        if ray[2] >= -0.05 or eye[2] <= HOME[2] + RIM:
            return None
        return (eye + ray * ((HOME[2] + RIM - eye[2]) / ray[2]))[:2]

    def mousePressEvent(self, event):
        t = self.task
        left, right = Qt.MouseButton.LeftButton, Qt.MouseButton.RightButton
        if (
            event.button() in (left, right)
            and t.tracking
            and not t.paused
            and t.stage <= 1
            and not t.retracting
            and not event.modifiers() & Qt.KeyboardModifier.AltModifier
        ):
            self.turn = event.button() == right or bool(
                event.modifiers() & Qt.KeyboardModifier.ShiftModifier
            )
            self.origin = self.plane_point(event.position())
            if self.turn or self.origin is not None:
                self.grab_started.emit()
                self.start_x = event.position().x()
                self.initial = t.placement.copy()
                t.dragging = True
                self.setCursor(Qt.CursorShape.ClosedHandCursor)
                return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if not self.task.dragging:
            return super().mouseMoveEvent(event)
        values = self.initial.copy()
        if self.turn:
            values[2] -= (event.position().x() - self.start_x) * 0.10
        else:
            point = self.plane_point(event.position())
            if point is None:
                return
            # Parked base X and Y point opposite world X and Y.
            values[:2] -= 1000 * (point - self.origin)
        self.task.place(values)
        self.changed.emit()

    def mouseReleaseEvent(self, event):
        if self.task.dragging:
            self.mouseMoveEvent(event)
            self.task.dragging = False
            self.changed.emit()
        super().mouseReleaseEvent(event)

    def mouseDoubleClickEvent(self, event):
        self.recenter.emit()


class AssemblyWindow(QWidget):
    finished = Signal()

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Heavy  ·  双臂视觉装配")
        self.setObjectName("root")
        self.setStyleSheet(STYLES)
        self.resize(1350, 850)
        self.setMinimumSize(1030, 640)
        self.game = ArmScene()
        self.vision = assembly_vision(self.game)
        self.task = assembly_task(self.vision)
        self.arm = self.task.arm
        self.options = scene_options()
        self.pose = 0
        self.controls = []
        self.feedback = []
        self.tcp = []
        self.arm_buttons = []
        self.progress = []
        self.views = {}
        outer = QVBoxLayout(self)
        outer.setContentsMargins(16, 12, 16, 16)
        outer.setSpacing(12)
        header = row(outer)
        header.addWidget(Logo())
        header.addWidget(label("双臂视觉装配", "title"))
        engine = "C++" if self.task.backend is not None else "Python"
        header.addWidget(label(f"Heavy  /  MuJoCo  /  {engine}", "muted"))
        header.addStretch()
        self.status = label("", "headline", TEAL)
        header.addWidget(self.status)
        self.time = label("0.00 s", "mono")
        header.addWidget(self.time)
        self.follow_button = button(
            "视觉跟随",
            self.switch_follow,
            tip="持续看标记，双臂悬停在圆槽上方。关闭后手动调节关节。",
        )
        self.follow_button.setCheckable(True)
        self.follow_button.setChecked(True)
        header.addWidget(self.follow_button)
        self.pause_button = button("暂停  Space", self.pause)
        header.addWidget(self.pause_button)
        header.addWidget(button("重置", self.reset))
        self.lift_button = button(
            "只吸起", lambda: self.start(True), tip="离开台面后暂停，可继续装配"
        )
        header.addWidget(self.lift_button)
        self.start_button = button("自动装配", self.start, "primary")
        header.addWidget(self.start_button)
        QShortcut(Qt.Key.Key_Space, self, activated=self.pause)
        grid = QGridLayout()
        grid.setSpacing(12)
        outer.addLayout(grid, 1)
        card, layout = panel()
        grid.addWidget(card, 0, 0, 1, 2)
        top = row(layout, 6)
        top.addWidget(label("橙色平台", "headline"))
        top.addWidget(label("403 mm", "mono", ORANGE))
        top.addStretch()
        self.reference_button = button(
            "原车总装", self.open_reference, "slim", "暂停练习，查看完整 3D 模型和实拍视频"
        )
        top.addWidget(self.reference_button)
        for key, text in [
            ("home", "双臂全景"),
            ("pickup", "双圆槽"),
            ("L", "左槽"),
            ("R", "右槽"),
            ("dock", "安装座"),
            ("head", "头部相机"),
        ]:
            b = button(text, lambda checked=False, k=key: self.set_view(k), "slim")
            b.setCheckable(True)
            self.views[key] = b
            top.addWidget(b)
        self.view = AssemblyView(self.task)
        self.view.grab_started.connect(self.stop_demo)
        self.view.recenter.connect(lambda: self.set_view("home"))
        self.view.changed.connect(self.invalidate)
        layout.addWidget(self.view, 1)
        footer = row(layout)
        self.placement = label("", "small", "#b9cadb")
        footer.addWidget(self.placement)
        footer.addStretch()
        self.demo_button = button(
            "往复演示", self.demo, "slim", "连续移动并旋转移动端，拖动即可接管"
        )
        self.demo_button.setCheckable(True)
        footer.addWidget(self.demo_button)
        self.change_button = button(
            "换个摆位",
            self.change_placement,
            "slim",
            "重置机械臂，改变平台上移动端的初始位置和偏航",
        )
        footer.addWidget(self.change_button)
        self.hold_button = button("保持当前位置", self.hold, "slim")
        self.ready_button = button("双臂预备", self.ready, "slim")
        footer.addWidget(self.hold_button)
        footer.addWidget(self.ready_button)
        self.arm_buttons.extend([self.hold_button, self.ready_button])
        for i in range(2):
            grid.addWidget(self.arm_card(i), 1, i)
            grid.setColumnStretch(i, 1)
        grid.addWidget(self.camera_card(), 0, 2)
        grid.addWidget(self.transfer_card(), 1, 2)
        grid.setRowStretch(0, 1)
        grid.setColumnStretch(2, 1)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.set_view("home")
        self.reset()
        self.timer.start(33)

    def open_reference(self):
        from reference_app import ReferenceWindow

        running = self.timer.isActive()
        self.timer.stop()
        try:
            QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
            try:
                dialog = ReferenceWindow(self)
            finally:
                QApplication.restoreOverrideCursor()
            dialog.exec()
            dialog.deleteLater()
        except (OSError, ValueError, RuntimeError) as exc:
            QMessageBox.warning(self, "无法查看原车总装", str(exc))
        finally:
            self.previous = time.perf_counter()
            if running and self.isVisible():
                self.timer.start()

    def camera_card(self):
        card, layout = panel()
        top = row(layout)
        top.addWidget(label("头部相机", "headline"))
        self.count = label("", "small", TEAL)
        top.addWidget(self.count)
        top.addStretch()
        self.mask = button("模拟遮挡", self.invalidate, "slim", "遮挡相机中央，解除后自动重新识别")
        self.mask.setCheckable(True)
        top.addWidget(self.mask)
        self.live = button("实时画面", self.invalidate, "slim", "切换取件帧与实时图像")
        self.live.setCheckable(True)
        top.addWidget(self.live)
        self.optical = ImageView()
        layout.addWidget(self.optical, 1)
        self.camera_title = label("", "muted")
        layout.addWidget(self.camera_title)
        self.measurement = label("", "mono", TEAL)
        layout.addWidget(self.measurement)
        line = row(layout, 5)
        for title in ("定位", "入槽吸合", "抬升", "搬运", "装配"):
            step = label(title, "small")
            step.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self.progress.append(step)
            line.addWidget(step, 1)
        return card

    def arm_card(self, index):
        card, layout = panel()
        tint = COLORS[index]
        top = row(layout, 5)
        top.addWidget(label(("左臂  L", "右臂  R")[index], "headline", tint))
        top.addStretch()
        top.addWidget(label("目标角         实际角       误差", "muted"))
        for j, name in enumerate(("J1  回转", "J2  肩部", "J3  肘部", "J4  腕部")):
            i = index * 4 + j
            ctl = Control(
                layout,
                name,
                np.rad2deg(self.arm.limits[i]).round(1),
                tint,
                lambda deg, k=i: self.set_joint(k, deg),
                angle=True,
            )
            ctl.number.setSingleStep(0.1)
            ctl.number.setFixedWidth(66)
            ctl.caption.setFixedWidth(49)
            ctl.line.setSpacing(5)
            ctl.slider.setMinimumWidth(52)
            self.controls.append(ctl)
            feedback = label("", "mono")
            feedback.setFixedWidth(117)
            feedback.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            feedback.setToolTip("误差 = 目标角 − 实际角")
            ctl.line.addWidget(feedback)
            self.feedback.append(feedback)
        self.tcp.append(label("", "mono", tint))
        self.tcp[-1].setToolTip("车体坐标系，X 向右，Y 向前，Z 向上")
        layout.addWidget(self.tcp[-1])
        return card

    def transfer_card(self):
        card, layout = panel()
        top = row(layout)
        top.addWidget(label("吸合与交接", "headline"))
        top.addStretch()
        self.magnets = label("", "small", TEAL)
        top.addWidget(self.magnets)
        self.fields = []
        switches = row(layout, 6)
        for i in range(len(SIDES)):
            b = button(
                "",
                lambda checked, k=i: self.set_array(k, checked),
                "slim",
                "取件前可切换该组电磁铁，任一组断电时禁止抬升",
            )
            b.setCheckable(True)
            self.fields.append(b)
            switches.addWidget(b, 1)
        self.metrics = []
        self.metric_titles = []
        for name in (
            "左槽插入深度 / 偏心",
            "右槽插入深度 / 偏心",
            "相对台面高度",
            "接收座偏差",
            "总装误差 / 角差",
        ):
            line = row(layout)
            self.metric_titles.append(label(name, "muted"))
            line.addWidget(self.metric_titles[-1])
            line.addStretch()
            value = label("", "mono")
            line.addWidget(value)
            self.metrics.append(value)
        self.hint = label("", "small", TEAL)
        layout.addWidget(self.hint)
        return card

    def set_array(self, i, enabled):
        if self.task.stage == 0:
            self.task.poles[i] = enabled
            self.invalidate()
            self.refresh()

    def invalidate(self):
        self.dirty = True

    def set_view(self, key):
        self.view_key = key
        cam = self.view.camera
        cam.azimuth, cam.elevation, self.view.zoom, cam.lookat[:] = {
            "home": (54, -32, 0.674, [5.625, -3.433, 0.481]),
            "pickup": (82, -55, 0.352, HOME + [0, 0, 0.122]),
            "L": (130, -51, 0.122, HOME + [0.17, 0, 0.15]),
            "R": (50, -51, 0.122, HOME + [-0.17, 0, 0.15]),
            "dock": (119, -24, 0.405, [5.625, -3.35, 0.492]),
            "head": (102, -23, 0.171, self.game.data.body("head_adapter").xpos + [0, -0.01, 0.022]),
        }[key]
        for name, b in self.views.items():
            b.setChecked(name == key)
        self.view.update_distance()

    def switch_follow(self, enabled):
        self.stop_demo()
        if self.task.follow(self.rescan if enabled else None):
            self.mask.setChecked(False)
            self.follow_button.setChecked(enabled)
            self.capture = None
            self.update_targets()
            self.refresh()

    def stop_demo(self):
        self.demo_button.setChecked(False)

    def demo(self, enabled):
        if enabled:
            if not self.task.tracking:
                self.switch_follow(True)
                self.demo_button.setChecked(True)
            self.demo_start = self.task.d.time
            self.demo_origin = self.task.placement.copy()
        self.invalidate()

    def advance(self, n):
        if self.demo_button.isChecked() and not self.task.paused:
            elapsed = self.task.d.time - self.demo_start
            phase = elapsed * 2 * np.pi / 8
            pose = np.array([47 * np.sin(phase), 12 * np.sin(phase * 2), 8 * np.sin(phase + 0.5)])
            blend = min(1, elapsed / 1.2)
            self.task.place(self.demo_origin * (1 - blend) + pose * blend)
        self.task.advance(n)

    def set_joint(self, index, degrees):
        self.arm.set_joint(index, degrees)
        self.invalidate()

    def hold(self):
        if self.task.tracking:
            self.switch_follow(False)
        self.arm.hold()
        self.update_targets()

    def ready(self):
        if self.task.tracking:
            self.switch_follow(False)
        self.arm.move(self.arm.poses["ready"])
        self.update_targets()

    def update_targets(self):
        for control, target in zip(self.controls, np.rad2deg(self.arm.target), strict=True):
            control.set(target)
        self.invalidate()

    def reset(self):
        self.stop_demo()
        self.mask.setChecked(False)
        self.task.reset(POSITIONS[self.pose])
        if self.follow_button.isChecked():
            self.task.follow(self.rescan)
        self.capture = None
        self.live.setChecked(False)
        self.last = None
        self.last_stage = 0
        self.last_error = None
        self.stop_time = None
        self.update_targets()
        self.refresh()
        self.rest = 0.0
        self.previous = time.perf_counter()

    def change_placement(self):
        self.pose = (self.pose + 1) % len(POSITIONS)
        self.reset()

    def scan(self):
        rgb = self.vision.render(options=self.options)
        if self.mask.isChecked():
            rgb[:, self.vision.width // 5 : 4 * self.vision.width // 5] = 20
        return rgb, self.vision.detect(rgb)

    def rescan(self):
        self.capture = self.scan()
        self.invalidate()
        return self.capture[1]

    def start(self, lift_only=False):
        if self.task.running:
            self.pause()
            return
        if self.task.stage:
            self.reset()
        self.stop_demo()
        self.stop_time = None
        rgb, tags = self.scan()
        if self.task.start(tags, lift_only=lift_only, rescan=self.rescan):
            self.capture = rgb, tags
            self.live.setChecked(False)
        self.invalidate()
        self.refresh()

    def pause(self):
        self.task.toggle_pause()
        self.previous = time.perf_counter()
        self.invalidate()
        self.refresh()

    def tick(self):
        now = time.perf_counter()
        if not self.task.paused:
            self.rest += min(FRAME_DT if self.task.tracking else 0.10, now - self.previous)
            n = int(self.rest / self.game.dt)
            self.rest -= n * self.game.dt
            self.advance(n)
        self.previous = now
        self.refresh()

    def refresh(self):
        t = self.task
        d = t.d
        if (
            not self.dirty
            and self.last_stage == t.stage
            and self.last is not None
            and max(abs(d.qpos - self.last)) < 1e-6
            and not (t.running and not t.paused)
            and not (self.arm.moving and not t.paused)
            and self.last_error == t.error
        ):
            return
        self.last_error = t.error
        stage_changed = self.last_stage != t.stage
        self.last_stage = t.stage
        self.last = d.qpos.copy()
        self.dirty = False
        if self.view_key in SIDES and (not t.tracking or t.stage >= 2):
            self.view.camera.lookat[:] = d.site(self.view_key + "_mouth").xpos + [0, 0, 0.009]
        elif self.view_key == "pickup" and (not t.tracking or t.stage >= 2):
            self.view.camera.lookat[:] = d.body("carrier").xpos + [0, 0, 0.128]
        for i, side in enumerate(SIDES):
            for j, enabled in enumerate(t.poles[i]):
                mat = "carrier_gold" if enabled else "graphite"
                coil = self.game.model.geom(f"{side}_coil_{j}")
                coil.matid[0] = self.game.model.material(mat).id
        self.view.show_frame(self.vision.render(self.view.camera, self.options))
        saved = self.capture is not None and not t.tracking
        frozen = saved and not self.live.isChecked()
        rgb, tags = (
            self.capture if frozen or (t.tracking and self.capture is not None) else self.scan()
        )
        self.optical.show_frame(rgb, tags)
        self.live.setEnabled(saved)
        self.live.setVisible(saved)
        self.mask.setVisible(t.tracking)
        self.mask.setEnabled(not t.paused)
        self.mask.setText("解除遮挡" if self.mask.isChecked() else "模拟遮挡")
        self.live.setText("取件帧" if self.live.isChecked() else "实时画面")
        self.count.setText(f"识别 {len(tags)} / 2")
        self.camera_title.setText(
            (
                ("复核帧" if t.checked else "取件帧")
                if frozen
                else (f"实时跟随  #{t.frames}" if t.tracking else "实时")
            )
            + "  ·  车体系 XYZ (mm)  /  偏航"
        )
        try:
            p, yaw = t.measure(tags)
            self.measurement.setText(
                "   ".join(f"{x:+z.1f}" for x in 1000 * p) + f"    {np.degrees(yaw):+.2f}°"
            )
        except ValueError as e:
            self.measurement.setText(str(e))
        idle = t.stage == 0
        done = t.stage == len(STEPS) - 1
        status = STEPS[t.stage]
        if idle and len(tags) == 2:
            status = "已识别双标记"
        if t.tracking:
            if t.warning:
                status = "跟随暂停" if not t.valid_frames else "确认目标中"
            elif t.retracting:
                status = "退回槽口上方"
            elif idle:
                status = "已对准双槽" if t.settled else "跟随中"
        if t.lift_only and t.paused and t.stage == 5:
            status = "已吸起"
        self.status.setText(("暂停  ·  " if t.paused else "") + (t.error or status))
        self.status.setStyleSheet("color:" + (ORANGE if t.error or t.paused or t.warning else TEAL))
        if (done or t.error) and self.stop_time is None:
            self.stop_time = t.log[-1][1] if done else d.time - t.started
        elapsed = (
            max(0, t.frames - 1) * FRAME_DT
            if idle and t.tracking
            else (
                0.0
                if idle
                else (self.stop_time if self.stop_time is not None else d.time - t.started)
            )
        )
        self.time.setText(f"{elapsed:.2f} s")
        for step, threshold in zip(self.progress, (0, 3, 4, 5, 7), strict=True):
            tint = TEAL if t.stage >= threshold and (not idle or len(tags) == 2) else "#64798c"
            step.setStyleSheet(f"border-top:3px solid {tint};padding-top:5px;color:{tint}")
        self.pause_button.setText("继续  Space" if t.paused else "暂停  Space")
        self.follow_button.setEnabled(idle and not t.paused)
        self.follow_button.setVisible(idle)
        self.demo_button.setEnabled(idle and not t.paused)
        self.demo_button.setText("停止演示" if self.demo_button.isChecked() else "往复演示")
        can_pick = not (t.dragging or self.mask.isChecked() or (t.tracking and t.warning))
        self.lift_button.setEnabled(idle and not t.paused and bool(can_pick))
        if t.running:
            self.start_button.setText("继续装配" if t.paused else "装配中")
        else:
            self.start_button.setText("自动装配" if idle else "重新装配")
        self.start_button.setEnabled(t.running == t.paused and (not idle or bool(can_pick)))
        self.change_button.setEnabled(not t.running)
        if t.tracking and t.stage <= 1:
            self.placement.setText("左拖平移  ·  Shift + 左拖转动  ·  Alt + 左拖视角")
        elif t.running:
            self.placement.setText("入槽后锁定拖动  ·  左拖旋转视角")
        else:
            self.placement.setText(
                f"摆位 {self.pose+1:02d} / {len(POSITIONS):02d}    ·    车体坐标系  /  mm"
            )
        editable = (idle or done) and not t.paused
        for b in self.arm_buttons:
            b.setEnabled(editable)
        editable = editable and not t.tracking
        if t.tracking or t.running or stage_changed or (t.error and not idle):
            self.update_targets()
            self.dirty = False
        for ctl, item, actual, err in zip(
            self.controls,
            self.feedback,
            np.rad2deg(self.arm.actual),
            np.rad2deg(self.arm.target - self.arm.actual),
            strict=True,
        ):
            ctl.slider.setEnabled(editable)
            ctl.number.setEnabled(editable)
            item.setText(f"{actual:+z.1f}°  {err:+z.2f}°")
        T = np.linalg.inv(transform(d.body("base")))
        for side, out in zip(SIDES, self.tcp, strict=True):
            xyz = (T @ transform(d.site(side + "_tcp")))[:3, 3] * 1000
            out.setText(
                "TCP    " + "    ".join(f"{ax} {v:+.1f}" for ax, v in zip("XYZ", xyz)) + " mm"
            )
        dist, _ = t.seat_error
        fitted, angle = t.fitted_error
        depths, offsets, _ = t.insertion
        for i, field in enumerate(self.fields):
            powered = t.poles[i].all()
            field.setEnabled(idle and not t.paused)
            field.setChecked(bool(powered))
            count = int(t.poles[i].sum())
            group = ("左槽", "右槽")[i]
            if not powered:
                state = "断电"
            elif idle:
                state = "就绪"
            elif d.eq_active[t.holds[2 * i]]:
                state = "吸合"
            elif t.pull[i] > 0:
                state = "吸引"
            elif t.stage >= 8:
                state = "释放"
            else:
                state = "待吸合"
            field.setText(f"{group}  {count}/{POLES}  {state}")
            field.setStyleSheet(
                "QPushButton:disabled {color:#57dfcd; background:#173c40;}"
                if state in ("吸合", "吸引")
                else ""
            )
        hover = t.tracking and t.stage <= 1
        for i, side in enumerate(("左槽", "右槽")):
            self.metric_titles[i].setText(
                side + ("上方高度 / 偏心" if hover else "插入深度 / 偏心")
            )
        height = d.body("carrier").xpos[2] - HOME[2]
        for out, val in zip(
            self.metrics,
            [
                *(
                    f"{(-z if hover else max(0, z))*1000:.2f} / {r*1000:.2f} mm"
                    for z, r in zip(depths, offsets, strict=True)
                ),
                f"{height*1000:+z.1f} mm",
                f"{dist*1000:.2f} mm",
                f"{fitted*1000:.2f} mm / {np.rad2deg(angle):.2f}°",
            ],
            strict=True,
        ):
            out.setText(val)
        hold = d.eq_active[t.holds].all()
        seat = d.eq_active[t.seat]
        self.magnets.setText(
            "双臂 + 车端"
            if hold and seat
            else ("车端固定" if seat else ("双臂吸合" if hold else "未吸合"))
        )
        if t.error:
            hint = "请重置后重试"
        elif done:
            hint = "移动端已留在安装座上"
        elif t.paused and t.running:
            hint = "点击「继续装配」完成交接"
        elif t.tracking and t.warning:
            hint = "已保持  ·  " + t.warning
        elif t.tracking and t.stage == 0:
            hint = "悬停在槽口上方 33 mm  ·  关闭跟随后手调"
        elif t.tracking:
            hint = "连续视觉纠偏中" if t.stage == 2 else "双槽稳定对齐后开始入槽"
        elif idle:
            hint = f"插入目标 {1000*DEPTH:.2f} mm  ·  可单独调节 8 个关节"
        else:
            hint = "双臂带动移动端  ·  车端按预设安装位交接"
        self.hint.setText(hint)

    def closeEvent(self, event):
        self.timer.stop()
        self.vision.close()
        self.finished.emit()
        super().closeEvent(event)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", type=Path)
    args = parser.parse_args()
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    if sys.platform == "darwin":
        app.setFont(QFont("PingFang SC", 13))
    window = AssemblyWindow()
    if not args.preview:
        area = app.primaryScreen().availableGeometry()
        window.resize(min(1350, area.width() - 40), min(850, area.height() - 60))
    window.show()
    if args.preview:
        window.timer.stop()
        app.processEvents()
        window.advance(650)
        window.refresh()
        app.processEvents()
        args.preview.parent.mkdir(parents=True, exist_ok=True)
        saved = window.grab().save(str(args.preview))
        window.close()
        sys.exit(0 if saved else 1)
    sys.exit(app.exec())
