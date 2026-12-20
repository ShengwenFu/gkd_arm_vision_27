"""Interactive MuJoCo workbench. Run with .venv/bin/python app.py."""

import argparse
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from PySide6.QtCore import QPointF, QRectF, QSignalBlocker, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen, QShortcut
from PySide6.QtWidgets import (
    QAbstractSpinBox,
    QApplication,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from simulation import BOARD_DEFAULT, BOARD_RANGES, SIDES, TAGS, Bench, Vision

TEAL, ORANGE = "#42d4c3", "#ff965e"
COLORS = (TEAL, ORANGE)
STYLES = """
QWidget { color:#e7eef6; font-size:14px; }
QWidget#root { background:#0e141c; }
QFrame#panel { background:#19222e; border:1px solid #2b3745; border-radius:12px; }
QLabel { background:transparent; }
QLabel#title { font-size:20px; font-weight:650; }
QLabel#headline { font-size:15px; font-weight:600; }
QLabel#muted { color:#9caec1; font-size:12px; }
QLabel#small { font-size:12px; }
QLabel#mono { font-family:Menlo, monospace; font-size:12px; }
QPushButton { background:#243142; border:1px solid #364455; border-radius:7px;
               font-weight:500; padding:0 13px; min-height:32px; }
QPushButton:hover { background:#334459; border-color:#526578; }
QPushButton:pressed { background:#1b2938; }
QPushButton:checked { background:#173c40; color:#62e4d1; border-color:#30736e; }
QPushButton#primary { background:#51d4c4; border-color:#51d4c4; color:#0e282c; font-weight:600; }
QPushButton#primary:hover { background:#82e3d8; }
QPushButton#primary:pressed { background:#3ab6a8; }
QPushButton#slim { min-height:26px; font-size:12px; padding:0 10px; }
QPushButton:disabled { background:#1c2734; color:#78899b; border-color:#2d3947; }
QDoubleSpinBox { font:13px Menlo, monospace; background:#111a24; color:#eef6fa;
                 border:1px solid #344456; border-radius:5px; padding:3px 4px; }
QDoubleSpinBox:focus { border-color:#66bcbb; }
QSlider::groove:horizontal { background:#39495a; height:4px; border-radius:2px; }
QSlider::handle:horizontal { margin:-5px 0; width:14px; border-radius:7px; }
QToolTip { background:#152232; color:#eff6fc; border:1px solid #445465; padding:4px; }
"""


def label(text, kind="", color=None):
    widget = QLabel(text)
    widget.setObjectName(kind)
    if color:
        widget.setStyleSheet(f"color:{color};")
    return widget


def button(text, action, kind="", tip=None):
    widget = QPushButton(text)
    widget.setObjectName(kind)
    widget.setCursor(Qt.CursorShape.PointingHandCursor)
    widget.setFocusPolicy(Qt.FocusPolicy.NoFocus)
    if tip:
        widget.setToolTip(tip)
    widget.clicked.connect(action)
    return widget


def row(layout, gap=10):
    child = QHBoxLayout()
    child.setSpacing(gap)
    layout.addLayout(child)
    return child


def panel():
    frame = QFrame()
    frame.setObjectName("panel")
    v = QVBoxLayout(frame)
    v.setContentsMargins(16, 14, 16, 14)
    v.setSpacing(9)
    return frame, v


class Logo(QWidget):
    def __init__(self):
        super().__init__()
        self.setFixedSize(42, 38)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        for side, color in ((1, TEAL), (-1, ORANGE)):
            p.setPen(QPen(QColor(color), 3.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            x = 21 - 13 * side
            p.drawLine(x - 4, 32, x + 4, 32)
            p.drawLine(x, 30, x - 2 * side, 16)
            p.drawLine(x - 2 * side, 16, x + 5 * side, 6)
            p.drawLine(x + 5 * side, 6, x + 10 * side, 11)
            p.setBrush(QColor("#0e141c"))
            p.drawEllipse(QPointF(x - 2 * side, 16), 3, 3)
        p.end()


class ImageView(QWidget):
    """Keep the optical frame uncropped. Only crop the external orbit view."""

    changed = Signal()

    def __init__(self, model=None):
        super().__init__()
        self.image = QImage()
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(200, 140)
        self.camera = None
        self.axes = None
        self.drag_pos = None
        self.model = model
        self.detections = {}
        if model is not None:
            self.camera = mj.MjvCamera()
            self.home()
            self.setCursor(Qt.CursorShape.OpenHandCursor)
            self.setToolTip("拖动旋转视角，滚轮缩放，双击恢复默认视角")

    def home(self):
        self.focus_target = None
        mj.mjv_defaultFreeCamera(self.model, self.camera)
        self.camera.elevation = -18
        self.camera.azimuth = -72
        self.camera.lookat[:] = [0, 0.122, 0.303]
        self.zoom = 1.0
        self.update_distance()

    def front(self):
        self.focus_target = None
        self.camera.elevation = -13
        self.camera.azimuth = -90
        self.camera.lookat[:] = [0, 0.055, 0.365]
        self.zoom = 0.89
        self.update_distance()

    def closeup(self, target):
        if self.focus_target == target:
            self.home()
            return
        self.focus_target = target
        if target == "badge":
            self.camera.azimuth = -69
            self.camera.elevation = -17
            self.zoom = 0.255
        else:
            self.camera.azimuth = -40 if target == "L" else -140
            self.camera.elevation = 43
            self.zoom = 0.136
        self.update_distance()

    def follow_target(self, data):
        if self.focus_target == "badge":
            # Keep both the stand and the tip in frame throughout the lift.
            self.camera.lookat[:] = data.body("badge_dock").xpos + [0, 0, 0.067]
        elif self.focus_target:
            tip = data.site(self.focus_target + "_tcp").xpos
            joint = data.body(self.focus_target + "_wrist").xpos
            self.camera.lookat[:] = 0.55 * tip + 0.45 * joint

    def update_distance(self):
        aspect = self.width() / max(1, self.height())
        self.camera.distance = self.zoom * 1.45 * max(1.0, aspect / (4 / 3))
        self.changed.emit()

    def resizeEvent(self, event):
        if self.camera is not None:
            self.update_distance()

    def mousePressEvent(self, event):
        if self.camera is not None and event.button() == Qt.MouseButton.LeftButton:
            self.drag_pos = event.position()
            self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def mouseMoveEvent(self, event):
        if self.drag_pos is None:
            return
        delta = event.position() - self.drag_pos
        self.drag_pos = event.position()
        self.camera.azimuth -= delta.x() * 0.37
        self.camera.elevation = float(
            np.clip(
                self.camera.elevation - delta.y() * 0.30, -88.0, 88.0 if self.focus_target else -2.0
            )
        )
        self.changed.emit()

    def mouseReleaseEvent(self, event):
        if self.camera is not None:
            self.drag_pos = None
            self.setCursor(Qt.CursorShape.OpenHandCursor)

    def mouseDoubleClickEvent(self, event):
        if self.camera is not None:
            self.home()

    def wheelEvent(self, event):
        if self.camera is not None:
            self.zoom = float(
                np.clip(
                    self.zoom * np.exp(-0.001 * event.angleDelta().y()),
                    0.075 if self.focus_target else 0.38,
                    2.6,
                )
            )
            self.update_distance()
            event.accept()

    def show_frame(self, rgb, detections=None):
        h, w, _ = rgb.shape
        self.image = QImage(rgb.data, w, h, rgb.strides[0], QImage.Format.Format_RGB888).copy()
        self.detections = detections or {}
        self.update()

    def paintEvent(self, event):
        if self.image.isNull():
            return
        p = QPainter(self)
        p.setRenderHints(
            QPainter.RenderHint.Antialiasing | QPainter.RenderHint.SmoothPixmapTransform
        )
        w, h = self.image.width(), self.image.height()
        choose = max if self.camera is not None else min
        scale = choose(self.width() / w, self.height() / h)
        x, y = (self.width() - scale * w) / 2, (self.height() - scale * h) / 2
        dst = QRectF(x, y, w * scale, h * scale)
        clip = QPainterPath()
        clip.addRoundedRect(QRectF(self.rect()) if self.camera is not None else dst, 8, 8)
        p.setClipPath(clip)
        p.drawImage(dst, self.image)
        if self.axes is not None:
            origin = QPointF(50, self.height() - 48)
            p.setFont(QFont("Menlo", 10, QFont.Weight.Bold))
            for axis, vec, color in zip("XYZ", self.axes, ("#c53c38", "#117e68", "#2454ba")):
                delta = QPointF(*vec)
                p.setPen(QPen(QColor(color), 2.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
                p.drawLine(origin, origin + delta * 25)
                end = origin + delta * 37
                p.drawText(
                    QRectF(end.x() - 7, end.y() - 7, 14, 14), Qt.AlignmentFlag.AlignCenter, axis
                )
        for tag, detection in self.detections.items():
            pts = detection["corners_px"] * scale + [x, y]
            tint = QColor(COLORS[TAGS.index(tag)])
            p.setPen(QPen(tint, 1.8))
            for i, c in enumerate(pts):
                for j in (i - 1, (i + 1) % 4):
                    p.drawLine(QPointF(*c), QPointF(*(c * 0.84 + pts[j] * 0.16)))
            rect = QRectF(pts[0, 0] - 1, pts[0, 1] - 22, 30, 18)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(tint)
            p.drawRoundedRect(rect, 4, 4)
            p.setPen(QColor("#0a2026"))
            p.setFont(QFont("Menlo", 11, QFont.Weight.Bold))
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, str(tag))
        p.end()


class Control:
    """Slider and editable number with one shared value-change callback."""

    def __init__(self, layout, name, limits, tint, callback, angle=False):
        line = row(layout, 9)
        caption = label(name, "small", "#c2cede")
        caption.setFixedWidth(64)
        line.addWidget(caption)
        self.factor = 10 if angle else 1
        self.callback = callback
        self.line, self.caption = line, caption
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(*[round(x * self.factor) for x in limits])
        self.slider.setStyleSheet(f"""QSlider::handle:horizontal {{background:{tint};}}
            QSlider::sub-page:horizontal {{background:{tint};border-radius:2px;}}""")
        self.slider.setCursor(Qt.CursorShape.PointingHandCursor)
        self.slider.setAccessibleName(name)
        line.addWidget(self.slider, 1)
        self.number = QDoubleSpinBox()
        self.number.setDecimals(1 if angle else 0)
        self.number.setRange(*limits)
        self.number.setSuffix("°" if angle else " mm")
        self.number.setFixedSize(78, 26)
        self.number.setAlignment(Qt.AlignmentFlag.AlignRight)
        self.number.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        self.number.setKeyboardTracking(False)
        self.number.setAccessibleName(name)
        line.addWidget(self.number)
        self.slider.valueChanged.connect(lambda n: self.update_value(n / self.factor))
        self.number.valueChanged.connect(self.update_value)

    def update_value(self, value):
        self.set(value)
        self.callback(value)

    def set(self, value):
        with QSignalBlocker(self.slider), QSignalBlocker(self.number):
            self.slider.setValue(round(value * self.factor))
            self.number.setValue(value)


class Window(QWidget):
    def __init__(self):
        super().__init__()
        self.setObjectName("root")
        self.setWindowTitle("GKD  ·  双臂仿真台")
        self.setStyleSheet(STYLES)
        self.bench = Bench()
        self.vision = Vision(self.bench)
        self.joints, self.boards, self.tcp, self.readouts = [], [], [], {}
        self.tool_views = {}
        self.coord_frame = "camera"
        self.paused = False
        self.last_qpos = None
        self.dirty = self.orbit_dirty = True
        self.rest = 0.0
        self.setMinimumSize(1040, 676)
        self.resize(1360, 852)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 13, 18, 16)
        layout.setSpacing(13)
        self.header(layout)
        grid = QGridLayout()
        grid.setSpacing(12)
        layout.addLayout(grid, 1)
        grid.addWidget(self.overview_panel(), 0, 0, 1, 2)
        grid.addWidget(self.camera_panel(), 0, 2)
        for idx in range(2):
            grid.addWidget(self.arm_panel(idx), 1, idx)
        grid.addWidget(self.target_panel(), 1, 2)
        for i in range(3):
            grid.setColumnStretch(i, 1)
        grid.setRowStretch(0, 1)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.note_timer = QTimer(self)
        self.note_timer.setSingleShot(True)
        self.note_timer.timeout.connect(self.clear_note)
        self.reset()
        self.timer.start(33)

    def header(self, layout):
        bar = row(layout, 10)
        bar.addWidget(Logo())
        bar.addWidget(label("GKD  双臂仿真台", "title"))
        bar.addSpacing(7)
        bar.addWidget(label("MuJoCo   /   27 总装", "muted"))
        bar.addStretch()
        self.status = label("", "small", TEAL)
        bar.addWidget(self.status)
        self.elapsed = label("0.00 s", "mono", "#c6d2e1")
        self.elapsed.setMinimumWidth(74)
        bar.addWidget(self.elapsed)
        self.pause_btn = button("暂停", self.pause, tip="空格键可暂停或继续")
        bar.addWidget(self.pause_btn)
        bar.addWidget(button("重置", self.reset, tip="恢复预备姿态、增益道具、标记板和视角"))
        self.save_btn = button(
            "保存这一帧", self.save, "primary", "保存相机原图、内外参、真值和识别结果"
        )
        bar.addWidget(self.save_btn)
        self.shortcut = QShortcut(Qt.Key.Key_Space, self)
        self.shortcut.activated.connect(self.pause)

    def overview_panel(self):
        frame, layout = panel()
        head = row(layout)
        head.addWidget(label("场景视图", "headline"))
        self.contacts = label("", "muted")
        head.addWidget(self.contacts)
        head.addStretch()
        head.addWidget(label("拖动旋转  ·  滚轮缩放  ·  双击复位", "muted"))
        self.overview = ImageView(self.bench.model)
        self.overview.changed.connect(self.invalidate_orbit)
        self.orbit_options = mj.MjvOption()
        self.exterior = button(
            "整车外观",
            self.invalidate_orbit,
            "slim",
            "切换外部视图中的静态外形，机载相机画面保持不变",
        )
        self.exterior.setCheckable(True)
        self.exterior.setChecked(True)
        head.addWidget(self.exterior)
        head.addWidget(button("正面", self.overview.front, "slim"))
        layout.addWidget(self.overview, 1)
        motion = row(layout, 8)
        motion.addWidget(label("姿态", "muted"))
        self.pose_btns = {}
        for pose, text in [("cad", "装配姿态"), ("ready", "预备"), ("inspect", "靠近标记板")]:
            b = button(text, lambda checked=False, p=pose: self.go(p))
            b.setCheckable(True)
            self.pose_btns[pose] = b
            motion.addWidget(b)
        motion.addStretch()
        self.demo_btn = button("自动演示", self.demo, tip="预备、靠近、收回、装配姿态，再返回预备")
        self.demo_btn.setCheckable(True)
        motion.addWidget(self.demo_btn)
        self.badge_controls(layout)
        return frame

    def badge_controls(self, layout):
        line = row(layout, 8)
        line.addWidget(label("增益道具", "muted"))
        self.badge_status = label("", "small")
        line.addWidget(self.badge_status)
        self.badge_gap = label("", "mono", "#aebed0")
        line.addWidget(self.badge_gap)
        line.addStretch()
        view = button("道具近景", lambda: self.overview.closeup("badge"), "slim",
                      "查看道具和底座，再点一次返回整车视图")
        view.setCheckable(True)
        self.tool_views["badge"] = view
        line.addWidget(view)
        self.badge_power = button("断电", self.switch_badge, "slim", "控制道具底座的虚拟电磁铁")
        self.badge_lift = button("提起", lambda: self.move_badge(self.bench.badge.lift), "slim",
                                 "先断电，再用虚拟手柄向上提起道具")
        self.badge_place = button("放回", lambda: self.move_badge(self.bench.badge.place), "slim",
                                  "将道具放回底座，通电后才会吸附")
        for action in (self.badge_power, self.badge_lift, self.badge_place):
            line.addWidget(action)
        line.addWidget(button("复位", self.reset_badge, "slim", "只恢复道具和底座的初始状态"))

    def switch_badge(self):
        badge = self.bench.badge
        badge.set_power(not badge.powered)
        self.invalidate()
        self.sync_badge()

    def move_badge(self, action):
        if action():
            self.set_paused(False)
            self.sync_badge()

    def reset_badge(self):
        self.bench.badge.reset()
        self.invalidate()
        self.sync_badge()

    def sync_badge(self):
        badge = self.bench.badge
        phase = badge.phase
        title = {"attached": "已吸附", "lifting": "提起中", "held": "已提起",
                 "placing": "放回中", "free": "已松手", "resting": "未吸附"}[phase]
        status = "增益生效" if badge.attached else ("已通电" if badge.powered else "已断电")
        text = f"●  {title}  ·  {status}"
        if self.badge_status.text() != text:
            self.badge_status.setText(text)
            self.badge_status.setStyleSheet("color:" + (TEAL if badge.attached else ORANGE))
            self.badge_power.setText("断电" if badge.powered else "通电")
            self.badge_lift.setEnabled(not badge.powered and phase == "resting")
            self.badge_place.setEnabled(phase == "held")
            self.invalidate()
        self.badge_gap.setText(f"离座 {badge.gap * 1000:.0f} mm" if badge.gap > 0.002 else "")

    def camera_panel(self):
        frame, layout = panel()
        head = row(layout, 8)
        head.addWidget(label("机载相机", "headline"))
        self.count = label("", "small")
        head.addWidget(self.count)
        head.addStretch()
        self.overlay = button("标记框", self.invalidate, "slim")
        self.overlay.setCheckable(True)
        self.overlay.setChecked(True)
        head.addWidget(self.overlay)
        self.optical = ImageView()
        layout.addWidget(self.optical, 1)
        model = row(layout)
        model.addWidget(label("MV-CS016-10UC   /   6 mm", "mono"))
        model.addStretch()
        model.addWidget(label("1440 × 1080", "mono", "#aebed0"))
        selection = row(layout, 5)
        self.coord_buttons = {}
        for name, title in [
            ("camera", "相机"),
            ("world", "世界"),
            ("L", "左臂基座"),
            ("R", "右臂基座"),
        ]:
            btn = button(title, lambda checked=False, k=name: self.set_frame(k), "slim")
            btn.setCheckable(True)
            btn.setChecked(name == self.coord_frame)
            selection.addWidget(btn, 1 if len(title) == 2 else 2)
            self.coord_buttons[name] = btn
        table = QGridLayout()
        table.setVerticalSpacing(7)
        table.setHorizontalSpacing(5)
        layout.addLayout(table)
        for col, caption in enumerate(("mm", "X", "Y", "Z", "位置误差")):
            table.addWidget(
                label(caption, "muted"),
                0,
                col,
                Qt.AlignmentFlag.AlignRight if col else Qt.AlignmentFlag.AlignLeft,
            )
        for i, tag in enumerate(TAGS):
            table.addWidget(label("ID " + str(tag), "mono", COLORS[i]), i + 1, 0)
            self.readouts[tag] = []
            for j in range(4):
                widget = label("—", "mono")
                table.addWidget(widget, i + 1, j + 1, Qt.AlignmentFlag.AlignRight)
                self.readouts[tag].append(widget)
        return frame

    def set_frame(self, name):
        self.coord_frame = name
        for key, btn in self.coord_buttons.items():
            btn.setChecked(key == name)
        self.invalidate()

    def arm_panel(self, idx):
        frame, layout = panel()
        head = row(layout)
        head.addWidget(label(("左臂   L", "右臂   R")[idx], "headline", COLORS[idx]))
        head.addStretch()
        side = SIDES[idx]
        closeup = button(
            "末端近景",
            lambda: self.overview.closeup(side),
            "slim",
            "跟随腕部和电磁铁，近景隐藏标记板。再点一次返回整车视图",
        )
        closeup.setCheckable(True)
        self.tool_views[side] = closeup
        head.addWidget(closeup)
        for j, name in enumerate(("J1  回转", "J2  肩部", "J3  肘部", "J4  腕部")):
            i = self.bench.model.actuator(f"{side}_J{j + 1}").id
            if i != len(self.joints):
                raise ValueError("关节顺序与仿真模型不符")
            limits = np.round(np.degrees(self.bench.model.actuator_ctrlrange[i]), 1)
            ctrl = Control(
                layout,
                name,
                limits,
                COLORS[idx],
                lambda deg, k=i: self.set_joint(k, deg),
                angle=True,
            )
            self.joints.append(ctrl)
        coords = row(layout, 6)
        coords.addWidget(label("TCP", "mono", COLORS[idx]))
        coords.addStretch()
        xyz = label("", "mono")
        xyz.setToolTip("电磁铁吸附面中心在世界坐标系下的位置，单位为毫米")
        coords.addWidget(xyz)
        self.tcp.append(xyz)
        return frame

    def target_panel(self):
        frame, layout = panel()
        head = row(layout)
        head.addWidget(label("标记板位置", "headline"))
        head.addStretch()
        head.addWidget(button("恢复位置", self.center_boards, "slim"))
        for name, limits in zip(("横向偏移", "中心间距", "前向坐标"), BOARD_RANGES):
            self.boards.append(Control(layout, name, limits, "#9ab9ee", self.place_boards))
        layout.addWidget(label("ArUco   4×4_50    ·    码边长 66 mm    ·    高度 326 mm", "muted"))
        return frame

    def invalidate_orbit(self):
        for target, view in self.tool_views.items():
            view.setChecked(self.overview.focus_target == target)
        self.orbit_dirty = True

    def invalidate(self):
        self.dirty = True

    def center_boards(self):
        for c, x in zip(self.boards, BOARD_DEFAULT):
            c.set(x)
        self.place_boards()

    def place_boards(self, *args):
        self.bench.set_boards(*(c.number.value() for c in self.boards))
        self.invalidate()

    def set_joint(self, index, degrees):
        self.bench.set_joint(index, degrees)
        self.sync_controls()

    def sync_controls(self):
        for c, x in zip(self.joints, np.degrees(self.bench.targets)):
            if self.bench.pose is not None or self.bench.demo or not c.number.hasFocus():
                c.set(x)
        for name, b in self.pose_btns.items():
            b.setChecked(name == self.bench.pose)
        self.demo_btn.setChecked(self.bench.demo)
        self.demo_btn.setText("停止演示" if self.bench.demo else "自动演示")

    def reset(self):
        self.bench.reset()
        self.center_boards()
        self.overview.home()
        self.exterior.setChecked(True)
        self.set_frame("camera")
        self.overlay.setChecked(True)
        self.rest = 0
        self.set_paused(False)
        self.sync_controls()
        self.sync_badge()

    def go(self, pose):
        self.bench.move_to(pose)
        self.set_paused(False)
        self.sync_controls()

    def demo(self):
        if self.bench.demo:
            self.bench.stop()
        else:
            self.bench.demonstrate()
            self.set_paused(False)
        self.sync_controls()

    def set_paused(self, value):
        self.paused = value
        self.pause_btn.setText("继续" if self.paused else "暂停")
        self.previous = time.perf_counter()
        self.status.setText("●  已暂停" if self.paused else "●  仿真运行中")
        self.status.setStyleSheet("color:" + (ORANGE if self.paused else TEAL))

    def pause(self):
        self.set_paused(not self.paused)

    def save(self):
        try:
            path = self.vision.capture()
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, "保存失败", str(exc))
            return
        self.save_btn.setText("已存入 output")
        self.save_btn.setToolTip(str(path))
        self.note_timer.start(2500)

    def clear_note(self):
        self.save_btn.setText("保存这一帧")
        self.save_btn.setToolTip("保存相机原图、内外参、真值和识别结果")

    def tick(self):
        now = time.perf_counter()
        sim = self.bench
        if not self.paused:
            self.rest += min(now - self.previous, 0.1)
            n = int(self.rest / sim.dt)
            self.rest -= n * sim.dt
            moving = bool(sim.queue)
            if n:
                sim.step(n)
            if moving:
                self.sync_controls()
        self.previous = now
        self.refresh()

    def refresh(self):
        d = self.bench.data
        self.sync_badge()
        self.elapsed.setText(f"{d.time:6.2f} s")
        if self.last_qpos is None or np.max(np.abs(d.qpos - self.last_qpos)) > 1e-5:
            self.dirty = True
        if self.dirty or self.orbit_dirty:
            self.overview.follow_target(d)
            self.orbit_options.geomgroup[0] = int(self.overview.focus_target is None)
            self.orbit_options.geomgroup[1] = int(self.exterior.isChecked())
            self.overview.show_frame(self.vision.render(self.overview.camera, self.orbit_options))
            cam = self.vision.renderer.scene.camera[0]
            self.overview.axes = np.column_stack([np.cross(cam.forward, cam.up), -cam.up])
            self.orbit_dirty = False
        if not self.dirty:
            return
        self.last_qpos = d.qpos.copy()
        self.dirty = False
        self.contacts.setText(f"接触点  {d.ncon}")
        self.contacts.setStyleSheet("color:" + (ORANGE if d.ncon else "#9caec1"))
        for s, widget in zip(SIDES, self.tcp):
            x, y, z = d.site(s + "_tcp").xpos * 1000
            widget.setText(f"X {x:.1f}  Y {y:.1f}  Z {z:.1f} mm")
        rgb = self.vision.render()
        poses = self.vision.detect(rgb)
        self.optical.show_frame(rgb, poses if self.overlay.isChecked() else None)
        self.count.setText(f"已识别  {len(poses)} / 2")
        self.count.setStyleSheet("color:" + (TEAL if len(poses) == 2 else ORANGE))
        frames = self.bench.frames()
        view = {"camera": np.eye(4), "world": frames["T_world_camera"], **frames["T_base_camera"]}[
            self.coord_frame
        ]
        for tag, widgets in self.readouts.items():
            values = ["—"] * 4
            if tag in poses:
                measured = poses[tag]["T_camera_tag"]
                xyz = (view @ measured)[:3, 3] * 1000
                err = np.linalg.norm(measured[:3, 3] - frames["T_camera_tag"][tag][:3, 3]) * 1000
                values = [f"{val:.1f}" for val in xyz] + [f"{err:.2f}"]
            for widget, value in zip(widgets, values):
                widget.setText(value)

    def closeEvent(self, event):
        self.timer.stop()
        self.vision.close()
        super().closeEvent(event)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", type=Path, help="Save the initial window as a PNG and exit")
    args = parser.parse_args()
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    if sys.platform == "darwin":
        app.setFont(QFont("PingFang SC", 13))
    window = Window()
    if not args.preview:
        area = app.primaryScreen().availableGeometry()
        window.resize(min(1380, area.width() - 50), min(864, area.height() - 65))
    window.show()
    if args.preview:
        window.timer.stop()
        app.processEvents()
        window.refresh()
        app.processEvents()
        args.preview.parent.mkdir(parents=True, exist_ok=True)
        saved = window.grab().save(str(args.preview))
        window.close()
        return 0 if saved else 1
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
