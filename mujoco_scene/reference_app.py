"""Read-only 27 CAD and local video comparison. No physics or controls."""

import argparse
import json
import sys
from pathlib import Path
from zipfile import BadZipFile, ZipFile

import cv2
import mujoco as mj
import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication, QDialog, QSlider, QVBoxLayout

from app import STYLES, TEAL, ImageView, Logo, button, label, panel, row

HERE = Path(__file__).resolve().parent
PACKAGE = HERE / "assets/vehicle_27_dec18.zip"
CLIP = HERE / "private_reference/bench.mp4"
# Camera framing in the unmodified saved assembly's orientation.
SCENES = {"full": "整车", "empty": "空车", "module": "移动端", "platform": "橙色平台"}
CAR_VIEWS = {
    "全景": (-53, -23, 1.25, [0, 0.050, 0.306]),
    "近景": (-64, -19, 0.64, [0, 0.168, 0.455]),
    "正面": (-90, -11, 1.18, [0, 0.043, 0.31]),
    "俯视": (90, -87, 0.70, [0, 0.16, 0.445]),
}
MODULE_VIEWS = {
    "全景": (-55, -26, 0.51, [-0.018, -0.014, 0.008]),
    "近景": (-32, -8, 0.46, [-0.015, -0.035, 0.004]),
    "正面": (-90, -7, 0.56, [0, 0, 0]),
    "俯视": (90, -87, 0.55, [0, 0, 0]),
}
FIELD_VIEWS = {
    "全景": (-145, -34, 1.60, [0, 0.288, 0.314]),
    "近景": (-140, -26, 0.82, [0, 0.586, 0.492]),
    "正面": (-90, -47, 1.70, [0, 0.21, 0.37]),
    "俯视": (90, -87, 1.95, [0, 0.233, 0.277]),
}
VIEWS = {"full": CAR_VIEWS, "empty": CAR_VIEWS, "module": MODULE_VIEWS, "platform": FIELD_VIEWS}


def load_model():
    try:
        with ZipFile(PACKAGE) as z:
            info = json.loads(z.read("manifest.json"))
            files = {n: z.read(n) for n in z.namelist() if n.endswith(".msh")}
            model = mj.MjModel.from_xml_string(z.read("model.xml").decode(), files)
    except (BadZipFile, KeyError) as exc:
        raise ValueError("原车总装模型包不完整，请重新生成。") from exc
    return model, info


class OrbitView(ImageView):
    def home(self):
        self.focus_target = None
        mj.mjv_defaultFreeCamera(self.model, self.camera)
        self.views = CAR_VIEWS
        self.preset("全景")

    def preset(self, name):
        self.name = name
        cam = self.camera
        cam.azimuth, cam.elevation, self.zoom, cam.lookat[:] = self.views[name]
        self.update_distance()

    def update_distance(self):
        aspect = self.width() / max(1, self.height())
        self.camera.distance = self.zoom * max(1, aspect * 0.75, 1.03 / max(0.1, aspect))
        self.changed.emit()

    def wheelEvent(self, event):
        self.zoom = float(np.clip(self.zoom * np.exp(-0.001 * event.angleDelta().y()), 0.16, 3))
        self.update_distance()
        event.accept()

    def mouseDoubleClickEvent(self, event):
        self.preset(self.name)


class ReferenceWindow(QDialog):
    def __init__(self, parent=None, clip=CLIP):
        super().__init__(parent)
        self.setWindowTitle("27 总装 · 三维外观对照")
        self.setObjectName("root")
        self.setStyleSheet(STYLES + "QDialog#root {background:#0e141c;}")
        self.resize(1310, 810)
        self.setMinimumSize(945, 575)
        self.model, self.info = load_model()
        self.data = mj.MjData(self.model)
        mj.mj_forward(self.model, self.data)
        self.opts = mj.MjvOption()
        self.renderer = mj.Renderer(self.model, width=1440, height=1080)
        self.redraw = QTimer(self, singleShot=True)
        self.redraw.timeout.connect(self.render)
        self.movie = cv2.VideoCapture(str(clip)) if clip.is_file() else None
        self.player = QTimer(self)
        self.player.timeout.connect(self.advance)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(16, 12, 16, 16)
        outer.setSpacing(12)
        header = row(outer)
        header.addWidget(Logo())
        header.addWidget(label("27 总装", "title"))
        header.addWidget(label("SolidWorks   /   三维外观对照", "muted"))
        header.addStretch()
        header.addWidget(label("静态模型", "small", TEAL))
        if self.movie and self.movie.isOpened():
            self.show_clip = button("视频对照", self.toggle_clip, "slim")
            self.show_clip.setCheckable(True)
            self.show_clip.setChecked(True)
            header.addWidget(self.show_clip)
        header.addWidget(button("返回练习" if parent else "关闭", self.reject))
        panels = row(outer, 12)
        outer.setStretchFactor(panels, 1)
        left, layout = panel()
        panels.addWidget(left, 7)
        scenes = row(layout, 6)
        self.scenes = {}
        for key, text in SCENES.items():
            b = button(text, lambda checked=False, k=key: self.choose_scene(k), "slim")
            b.setCheckable(True)
            self.scenes[key] = b
            scenes.addWidget(b)
        scenes.addStretch()
        self.caption = label("", "small", TEAL)
        scenes.addWidget(self.caption)
        tabs = row(layout, 6)
        self.arm_toggle = button(
            "仿真双臂", self.update_arms, "slim", "切换 CAD 自带双臂和仿真中的预备姿态"
        )
        self.arm_toggle.setCheckable(True)
        tabs.addWidget(self.arm_toggle)
        tabs.addStretch()
        self.view = OrbitView(self.model)
        self.tabs = {}
        for name in CAR_VIEWS:
            b = button(name, lambda checked=False, n=name: self.select(n), "slim")
            b.setCheckable(True)
            self.tabs[name] = b
            tabs.addWidget(b)
        layout.addWidget(self.view, 1)
        self.view.changed.connect(lambda: self.redraw.start(0))
        bottom = row(layout)
        self.source = label("", "mono")
        bottom.addWidget(self.source)
        bottom.addStretch()
        bottom.addWidget(label("拖动旋转    ·    滚轮缩放    ·    双击复位", "muted"))
        if self.movie and self.movie.isOpened():
            self.add_clip(panels)
        self.choose_scene("full")
        self.finished.connect(self.release)

    def add_clip(self, panels):
        right, layout = panel()
        self.video_panel = right
        panels.addWidget(right, 4)
        head = row(layout)
        head.addWidget(label("实拍视频", "headline"))
        head.addWidget(label("本地回放  ·  静音", "muted"))
        head.addStretch()
        self.full = button("完整画面", self.show_video_frame, "slim")
        self.full.setCheckable(True)
        head.addWidget(self.full)
        self.film = ImageView()
        layout.addWidget(self.film, 1)
        controls = row(layout)
        self.play = button("重播", self.toggle, "slim")
        controls.addWidget(self.play)
        self.seek = QSlider(Qt.Orientation.Horizontal)
        self.seek.setRange(0, max(0, int(self.movie.get(cv2.CAP_PROP_FRAME_COUNT)) - 1))
        self.seek.setToolTip("拖动浏览，选中进度条后按左右方向键逐帧查看")
        self.fps = self.movie.get(cv2.CAP_PROP_FPS) or 30
        self.player.setInterval(round(1000 / self.fps))
        self.seek.valueChanged.connect(self.show_video_frame)
        self.seek.sliderPressed.connect(self.stop)
        controls.addWidget(self.seek, 1)
        self.clock = label("", "mono", TEAL)
        controls.addWidget(self.clock)
        self.seek.setValue(self.seek.maximum())
        if not self.seek.maximum():
            self.show_video_frame()

    def toggle_clip(self, checked):
        if not checked:
            self.stop()
        self.video_panel.setVisible(checked)

    def show_video_frame(self):
        frame = self.seek.value()
        if int(self.movie.get(cv2.CAP_PROP_POS_FRAMES)) != frame:
            self.movie.set(cv2.CAP_PROP_POS_FRAMES, frame)
        ok, bgr = self.movie.read()
        if not ok:
            self.stop()
            self.clock.setText("无法读取")
            return
        if not self.full.isChecked():
            h, w = bgr.shape[:2]
            bgr = bgr[h // 4 : 27 * h // 32, w // 18 : 5 * w // 6]
        self.film.show_frame(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        self.clock.setText(f"{frame/self.fps:.2f} s")
        if frame == self.seek.maximum():
            self.stop()
        elif not self.player.isActive():
            self.play.setText("播放")

    def stop(self):
        self.player.stop()
        self.play.setText("重播" if self.seek.value() == self.seek.maximum() else "播放")

    def toggle(self):
        if self.player.isActive():
            self.stop()
            return
        if self.seek.value() == self.seek.maximum():
            self.seek.setValue(0)
        self.play.setText("暂停")
        self.player.start()

    def advance(self):
        self.seek.setValue(self.seek.value() + 1)

    def choose_scene(self, key):
        # Preserve the camera between the two vehicle configurations for a direct comparison.
        preserve_camera = self.view.views is VIEWS[key]
        self.scene = key
        self.view.views = VIEWS[key]
        for name, tab in self.scenes.items():
            tab.setChecked(name == key)
        self.arm_toggle.setVisible(key != "module")
        if key == "platform":
            self.source.setText("空车 + 移动端  /  field.stl")
        else:
            self.source.setText(self.info[key]["source"])
        if not preserve_camera:
            self.select("全景")
        self.update_arms()

    def update_arms(self):
        key = self.scene
        new = self.arm_toggle.isChecked() and key != "module"
        if key == "module":
            visible = ["module"]
        else:
            vehicle = "empty" if key == "platform" else key
            visible = [vehicle, "preview_arms" if new else vehicle + "_arms"]
            if key == "platform":
                visible.extend(["field", "on_table"])
        if key == "platform":
            caption = "空车与移动端  ·  静态摆放"
        else:
            caption = f"{self.info[key]['instances']} 个可见实例"
        if new:
            caption = "仿真双臂  ·  预备姿态"
        self.caption.setText(caption)
        # Only change visibility in the independent reference model. The underlying
        # CAD meshes and the exercise model are never edited on a view change.
        ids = [self.model.body(name).id for name in visible]
        owners = self.model.geom_bodyid
        self.model.geom_group[:] = np.where(owners == 0, 2, np.where(np.isin(owners, ids), 0, 5))
        self.opts.geomgroup[:] = [1, 0, 0, 0, 0, 0]
        self.redraw.start(0)

    def select(self, name):
        for k, tab in self.tabs.items():
            tab.setChecked(k == name)
        self.view.preset(name)

    def render(self):
        self.redraw.stop()
        self.opts.geomgroup[2] = self.scene in ("full", "empty") and self.view.name in (
            "全景",
            "正面",
        )
        self.renderer.update_scene(self.data, camera=self.view.camera, scene_option=self.opts)
        self.renderer.scene.flags[mj.mjtRndFlag.mjRND_HAZE] = 0
        self.view.show_frame(self.renderer.render())

    def release(self):
        self.redraw.stop()
        self.player.stop()
        if self.movie:
            self.movie.release()
        self.renderer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", type=Path)
    parser.add_argument("--scene", choices=SCENES, default="full")
    parser.add_argument("--view", choices=[*CAR_VIEWS, "整车", "前部近景"], default="全景")
    parser.add_argument("--new-arms", action="store_true")
    args = parser.parse_args()
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    if sys.platform == "darwin":
        app.setFont(QFont("PingFang SC", 13))
    win = ReferenceWindow()
    win.choose_scene(args.scene)
    if args.new_arms:
        win.arm_toggle.click()
    win.select({"整车": "全景", "前部近景": "近景"}.get(args.view, args.view))
    win.show()
    if args.preview:
        app.processEvents()
        win.render()
        args.preview.parent.mkdir(parents=True, exist_ok=True)
        if not win.grab().save(str(args.preview)):
            raise OSError(args.preview)
        win.close()
    else:
        app.exec()


if __name__ == "__main__":
    main()
