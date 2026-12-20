"""Standalone Heavy driving window. Launch with 启动重装驾驶.command."""

import argparse
import copy
import math
import sys
import time
from pathlib import Path

import mujoco as mj
from PySide6.QtCore import QEvent, Qt, QTimer, Signal
from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication, QGridLayout, QStackedLayout, QVBoxLayout, QWidget

from app import ImageView, Logo, ORANGE, STYLES, TEAL, button, label, panel, row
from drive_field import HALF_SIZE, INNER_HALF_SIZE, WALL_HEIGHT, follow_elevation
from heavy_game import HeavyGame, heading, Stage
from stairs import scene_options

KEYS = {ord(k): k for k in "WASDQER"}


class DriveView(ImageView):
    recenter = Signal()

    def mouseDoubleClickEvent(self, event):
        self.recenter.emit()


class DriveWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("GKD_Control  ·  重装场地")
        self.setObjectName("root")
        self.setStyleSheet(STYLES)
        self.game = HeavyGame()
        self.scene = self.game.flat
        self.renderer = mj.Renderer(self.game.model, height=840, width=1120, max_geom=3000)
        self.options = scene_options()
        self.onboard = False
        self.was_active = False
        self.held = set()
        self.overhead = False
        self.resize(1240, 790)
        self.setMinimumSize(920, 660)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(18, 12, 18, 16)
        outer.setSpacing(12)
        head = row(outer)
        head.addWidget(Logo())
        head.addWidget(label("GKD_Control  ·  重装场地", "title"))
        field_w, field_h = INNER_HALF_SIZE
        head.addWidget(label(f"MuJoCo   /   {2 * field_w:g} × {2 * field_h:g} m", "muted"))
        head.addStretch()
        self.status = label("", "small")
        head.addWidget(self.status)
        self.view_button = button("全场  C", self.switch_view)
        head.addWidget(self.view_button)
        head.addWidget(button("回到起点", self.reset))
        self.stop_button = button("停车  空格", self.stop)
        head.addWidget(self.stop_button)
        body = row(outer, 12)
        self.view = DriveView(self.game.model)
        self.view.recenter.connect(self.set_camera)
        self.view.changed.connect(self.invalidate)
        stage = QVBoxLayout()
        stage.setSpacing(10)
        body.addLayout(stage, 1)
        self.frames = QStackedLayout()
        stage.addLayout(self.frames, 1)
        self.frames.addWidget(self.view)
        self.optical = ImageView()
        self.frames.addWidget(self.optical)
        commands = row(stage)
        self.trip_button = button(
            "200 mm 台阶往返  T",
            self.trip,
            "primary",
            "从出生点或通道自动对齐高台，启动六自由度仿真。越障时按 T 暂停或继续。",
        )
        commands.addWidget(self.trip_button)
        self.assembly_button = button(
            "机械臂", self.open_assembly, tip="切换到橙色平台的双臂装配练习，关闭练习窗口后返回驾驶"
        )
        commands.addWidget(self.assembly_button)
        self.optical_button = button("机载相机  V", self.switch_optical)
        commands.addWidget(self.optical_button)
        commands.addStretch()
        self.mode = label("", "small")
        commands.addWidget(self.mode)
        side = QVBoxLayout()
        side.setSpacing(12)
        body.addLayout(side)
        self.readouts = []
        for title, headings, names in [
            ("车身状态", (), ["平移速度", "角速度", "航向角", "X 坐标", "Y 坐标"]),
            ("轮速闭环", ("rad/s", "目标", "反馈", "输出 N"), ["左前", "右前", "左后", "右后"]),
        ]:
            card, inner = panel()
            card.setFixedWidth(292)
            side.addWidget(card, 1)
            line = row(inner)
            line.addWidget(label(title, "headline"))
            if headings:
                gains = self.scene.gains
                line.addStretch()
                line.addWidget(
                    label(f"P {gains.kp:g}   I {gains.ki:g}   D {gains.kd:g}", "mono", TEAL)
                )
            grid = QGridLayout()
            grid.setVerticalSpacing(7)
            inner.addLayout(grid, 1)
            for j, text in enumerate(headings):
                grid.addWidget(
                    label(text, "small"),
                    0,
                    j,
                    Qt.AlignmentFlag.AlignRight if j else Qt.AlignmentFlag.AlignLeft,
                )
            for i, name in enumerate(names, 1):
                grid.addWidget(label(name, "muted"), i, 0)
                for j in range(1, len(headings) or 2):
                    value = label("", "mono", TEAL if j == 2 else None)
                    self.readouts.append(value)
                    grid.addWidget(value, i, j, Qt.AlignmentFlag.AlignRight)
        card, inner = panel()
        side.addWidget(card)
        self.controls = label("驾驶操作", "headline")
        inner.addWidget(self.controls)
        self.keys = []
        for keys, text in [
            ("W / S", "前进 / 后退"),
            ("A / D", "左移 / 右移"),
            ("Q / E", "左转 / 右转"),
            ("R", "切换自旋"),
        ]:
            line = row(inner)
            key, desc = label(keys, "mono", TEAL), label(text, "muted")
            self.keys.append((key, desc, keys, text))
            line.addWidget(key)
            line.addStretch()
            line.addWidget(desc)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.reset()
        self.timer.start(33)

    def invalidate(self):
        self.dirty = True

    def open_assembly(self):
        from assembly_app import AssemblyWindow

        self.stop()
        self.assembly_window = AssemblyWindow()
        self.assembly_window.finished.connect(self.resume_driving)
        self.timer.stop()
        self.assembly_window.show()
        self.hide()

    def resume_driving(self):
        self.previous = time.perf_counter()
        self.invalidate()
        self.show()
        self.timer.start(33)
        self.assembly_window.deleteLater()
        self.assembly_window = None

    def reset(self):
        self.held.clear()
        self.game.reset()
        self.was_active = False
        self.onboard = self.overhead = False
        self.frames.setCurrentIndex(0)
        self.optical_button.setText("机载相机  V")
        self.rest = 0.0
        self.last_yaw = 0.0
        self.last_position = None
        self.previous = time.perf_counter()
        self.set_camera()
        self.refresh()

    def stop(self):
        self.held.clear()
        self.game.pause()
        self.invalidate()

    def trip(self):
        self.held.clear()
        self.game.request()
        self.invalidate()

    def switch_optical(self):
        if self.overhead:
            self.overhead = False
            self.set_camera()
        self.onboard = not self.onboard
        self.frames.setCurrentIndex(int(self.onboard))
        self.optical_button.setText("返回跟车  V" if self.onboard else "机载相机  V")
        self.invalidate()

    def set_camera(self):
        cam = self.view.camera
        cam.azimuth = 90 if self.overhead else 119 + self.last_yaw
        cam.elevation = -90 if self.overhead else -29
        self.view.zoom = 1.52
        if self.game.active and not self.overhead:
            cam.azimuth, cam.elevation = -67, -18
            self.view.zoom = 1.23
        self.view.setEnabled(not self.overhead)
        self.view.setCursor(
            Qt.CursorShape.ArrowCursor if self.overhead else Qt.CursorShape.OpenHandCursor
        )
        self.view.update_distance()
        self.view_button.setText("跟车  C" if self.overhead else "全场  C")

    def switch_view(self):
        if self.onboard:
            self.switch_optical()
        self.overhead = not self.overhead
        self.set_camera()

    def event(self, event):
        if event.type() == QEvent.Type.WindowDeactivate and hasattr(self, "held"):
            self.stop()
        return super().event(event)

    def keyPressEvent(self, event):
        if event.isAutoRepeat() or event.modifiers() & (
            Qt.KeyboardModifier.ControlModifier | Qt.KeyboardModifier.MetaModifier
        ):
            return
        if event.key() == Qt.Key.Key_Space:
            self.stop()
        elif event.key() == Qt.Key.Key_C:
            self.switch_view()
        elif event.key() == Qt.Key.Key_V:
            self.switch_optical()
        elif event.key() == Qt.Key.Key_T:
            self.trip()
        elif event.key() in KEYS:
            if self.game.active:
                return
            self.game.route = []
            self.game.result = ""
            self.held.add(KEYS[event.key()])
            self.scene.input("".join(self.held))
            self.invalidate()
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat() and event.key() in KEYS:
            if self.game.active or self.game.route:
                return
            self.held.discard(KEYS[event.key()])
            self.scene.input("".join(self.held))
            self.invalidate()
        else:
            super().keyReleaseEvent(event)

    def tick(self):
        now = time.perf_counter()
        self.rest += min(0.1, now - self.previous)
        self.previous = now
        steps = int(self.rest / self.scene.dt)
        if self.game.active:
            self.rest = 0
            if not self.game.paused:
                self.game.receive()
        elif steps:
            self.game.drive(steps)
            self.rest -= steps * self.scene.dt
        self.refresh()

    def refresh(self):
        s = self.scene
        game = self.game
        st = game.stairs
        d = game.data
        if game.active != self.was_active:
            self.was_active = game.active
            self.last_yaw = math.degrees(heading(d.qpos[3:7])) - 90
            self.set_camera()
            self.invalidate()
        if (
            not self.dirty
            and self.last_position is not None
            and max(abs(d.qpos - self.last_position)) < 1e-6
        ):
            return
        self.dirty = False
        self.last_position = d.qpos.copy()
        if game.active:
            x, y = d.body("upper_deck").xpos[:2]
            theta = heading(d.qpos[3:7]) - math.pi / 2
            vx, vy = st.qvel[:2]
            omega = d.sensor("gyro").data[2]
        else:
            x, y, theta = s.data.qpos[:3]
            vx, vy, omega = s.data.qvel[:3]
        yaw = math.degrees(theta)
        cam = self.view.camera
        if self.overhead:
            # Fit the whole course even when the image is cropped by a narrow or wide window.
            aspect = self.view.width() / self.view.height()
            crop = max(1.0, aspect / (self.renderer.width / self.renderer.height))
            half_view = 1.065 * max(HALF_SIZE[1], HALF_SIZE[0] / aspect) * crop
            cam.distance = WALL_HEIGHT + half_view / math.tan(
                math.radians(s.model.vis.global_.fovy / 2)
            )
        else:
            cam.azimuth += yaw - self.last_yaw
        self.last_yaw = yaw
        z = d.qpos[2] + 0.135 if game.active else 0.32
        cam.lookat[:] = (0, 0, 0) if self.overhead else (x, y, z)
        if not self.overhead:
            # Keep the mouse-selected pitch intact when the vehicle leaves the wall.
            cam = copy.copy(cam)
            if not game.active:
                cam.elevation = follow_elevation(game.model, d, cam)
        self.renderer.update_scene(
            d, camera="hik_cs016" if self.onboard else cam, scene_option=self.options
        )
        self.frames.currentWidget().show_frame(self.renderer.render())
        self.status.setText("●  " + game.status)
        warning = game.paused or (not game.active and s.data.ncon)
        self.status.setStyleSheet("color: " + (ORANGE if warning else TEAL))
        self.stop_button.setText("暂停  空格" if game.active else "停车  空格")
        self.trip_button.setEnabled(
            not (game.failure or (game.active and st.stage == Stage.FAILED))
        )
        self.status.setToolTip(game.failure)
        self.trip_button.setText(
            ("继续越障  T" if game.paused else "暂停越障  T")
            if game.active
            else ("取消引导  T" if game.route else "200 mm 台阶往返  T")
        )
        self.mode.setText(
            "六自由度  /  慢速求解  ·  0.05 ms" if game.active else "全向驾驶  ·  2 ms"
        )
        self.controls.setText("IMU 与履带" if game.active else "驾驶操作")
        telemetry = [
            ("俯仰角", f"{math.degrees(st.frame[2]):+.2f}°"),
            ("横滚角", f"{math.degrees(st.frame[3]):+.2f}°"),
            ("左履带", f"{st.frame[6]:+.3f} m/s"),
            ("右履带", f"{st.frame[7]:+.3f} m/s"),
        ]
        for (k, t, keys, text), reading in zip(self.keys, telemetry, strict=True):
            left, right = reading if game.active else (keys, text)
            k.setText(left)
            t.setText(right)
        readings = [
            f"{math.hypot(vx, vy):.2f} m/s",
            f"{omega:+z.2f} rad/s",
            f"{math.remainder(yaw, 360):+z.1f}°",
            f"{x:+z.3f} m",
            f"{y:+z.3f} m",
        ]
        # Show the exact sample used by GKD for this output, in wheel rad/s.
        source = st if game.active else s
        targets = st.targets if game.active else s.command.wheel_rad_s
        feedback = source.feedback_mps / s.layout.radius_m
        for target, actual, effort in zip(targets, feedback, source.effort_n, strict=True):
            readings.extend(f"{v:+.2f}" if abs(v) >= 0.005 else "0.00" for v in (target, actual))
            readings.append(f"{effort:+.1f}" if abs(effort) >= 0.05 else "0.0")
        for label_, value in zip(self.readouts, readings, strict=True):
            label_.setText(value)

    def closeEvent(self, event):
        self.timer.stop()
        self.game.close()
        self.renderer.close()
        super().closeEvent(event)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", type=Path)
    parser.add_argument("--overhead", action="store_true", help="从全场俯视图开始")
    parser.add_argument("--stairs", action="store_true", help="从出生区自动驶向右侧高台并往返")
    parser.add_argument("--camera", action="store_true", help="机载相机视角")
    parser.add_argument("--arms", action="store_true", help="在橙色平台前调节双臂并进行视觉装配")
    args = parser.parse_args()
    if args.arms and (args.overhead or args.stairs or args.camera):
        parser.error("--arms 不能与驾驶视角或台阶启动参数混用")
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    if sys.platform == "darwin":
        app.setFont(QFont("PingFang SC", 13))
    if args.arms:
        from assembly_app import AssemblyWindow

        window = AssemblyWindow()
    else:
        window = DriveWindow()
    if args.overhead:
        window.switch_view()
    if args.camera:
        window.switch_optical()
    window.show()
    if args.stairs:
        window.trip()
    if args.preview:
        window.timer.stop()
        app.processEvents()
        window.refresh()
        app.processEvents()
        args.preview.parent.mkdir(exist_ok=True, parents=True)
        ok = window.grab().save(str(args.preview))
        window.close()
        return 0 if ok else 1
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
