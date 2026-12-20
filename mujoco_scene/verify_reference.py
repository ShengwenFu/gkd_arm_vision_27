"""Check the static CAD display, optional local movie, and return to the exercise."""

import argparse
import hashlib
from pathlib import Path

import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from reference_app import CLIP, HERE, ReferenceWindow


EXPECTED = {"full": (455, 6437454), "empty": (426, 6277456), "module": (25, 156578)}


def check_cad(w, folder):
    from cad_extract import Display, component_models, leaves, ROT
    from build_reference import MODULE_AXES, REVISIONS

    model = w.model
    for key, info in ((k, w.info[k]) for k in EXPECTED):
        filename, digest, _ = REVISIONS[key]
        raw = (folder / filename).read_bytes()
        assert (
            filename == info["source"]
            and hashlib.sha256(raw).hexdigest() == digest == info["sha256"]
        )
        display = Display(raw, filename)
        parts = list(leaves(component_models(raw)))
        axes = MODULE_AXES if key == "module" else ROT
        indices = {}
        for name in [key] + ([] if key == "module" else [key + "_arms"]):
            indices[name] = iter(np.flatnonzero(model.geom_bodyid == model.body(name).id))
        vertices = 0
        for route, _, _, pose, _ in parts:
            owner = key + "_arms" if route.startswith("机械臂-") else key
            i = next(indices[owner])
            mesh = model.geom_dataid[i]
            start = model.mesh_vertadr[mesh]
            v = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
            points, faces = display.section(route)
            actual = v @ w.data.geom_xmat[i].reshape(3, 3).T + w.data.geom_xpos[i]
            expected = (
                points @ (axes @ pose[:3, :3]).T * 0.001 + axes @ pose[:3, 3] + info["translation"]
            )
            np.testing.assert_allclose(actual, expected, atol=1e-6, rtol=0)
            start = model.mesh_faceadr[mesh]
            np.testing.assert_array_equal(
                model.mesh_face[start : start + model.mesh_facenum[mesh]], faces
            )
            vertices += len(v)
        assert all(next(items, None) is None for items in indices.values())
        print(
            filename,
            len(parts),
            "instances,",
            vertices,
            "vertices and all triangle indices matched.",
        )


def check_view(w):
    model = w.model
    assert model.njnt == model.nu == model.neq == model.nmocap == 0
    assert not (model.geom_contype.any() or model.geom_conaffinity.any())
    for key, (instances, triangles) in EXPECTED.items():
        mask = np.isin(
            model.geom_bodyid,
            [model.body(key).id] + ([] if key == "module" else [model.body(key + "_arms").id]),
        )
        assert mask.sum() == w.info[key]["instances"] == instances
        assert (
            model.mesh_facenum[model.geom_dataid[mask]].sum()
            == w.info[key]["triangles"]
            == triangles
        )
    w.tabs["近景"].click()
    w.view.camera.azimuth = 51.5
    w.scenes["empty"].click()
    assert w.view.name == "近景" and w.view.camera.azimuth == 51.5
    for key, scene in w.scenes.items():
        scene.click()
        assert w.scene == key and w.arm_toggle.isVisible() == (key != "module")
        if key == "platform":
            count = EXPECTED["empty"][0] + 25 + model.body("field").geomnum[0]
        else:
            count = EXPECTED[key][0]
        for name, tab in w.tabs.items():
            tab.click()
            w.render()
            assert w.view.name == name and not w.view.image.isNull()
            floor = int(key in ("full", "empty") and name in ("全景", "正面"))
            assert w.renderer.scene.ngeom == count + floor, (
                key,
                name,
                w.renderer.scene.ngeom,
                count,
            )
        if key != "module":
            w.arm_toggle.click()
            w.render()
            assert w.renderer.scene.ngeom == count - 168 + 42
            w.arm_toggle.click()
            w.render()
            assert w.renderer.scene.ngeom == count
    w.scenes["full"].click()
    w.tabs["全景"].click()
    if CLIP.is_file():
        assert w.seek.value() == w.seek.maximum() == 218
        assert not w.film.image.isNull() and w.clock.text() == "7.27 s"
        w.play.click()
        assert w.player.isActive() and w.seek.value() == 0
        for _ in range(218):
            w.advance()
            assert w.clock.text() != "无法读取"
        assert not w.player.isActive() and w.seek.value() == 218
        w.seek.setValue(61)
        assert w.clock.text() == "2.03 s"
        w.full.click()
        assert w.film.image.width() == 720 and w.film.image.height() == 1280
        QTest.keyClick(w.seek, Qt.Key.Key_Right)
        assert w.seek.value() == 62 and w.clock.text() == "2.07 s"
        w.play.click()
        w.show_clip.click()
        assert not w.video_panel.isVisible() and not w.player.isActive()
        w.show_clip.click()
        assert w.video_panel.isVisible() and w.seek.value() == 62
        print("Video replay, seeking, single-step and framing passed.")
    print("Three CAD files, field scene, 16 views and separate arm layers passed.")


def check_return(app):
    from assembly_app import AssemblyWindow

    parent = AssemblyWindow()
    parent.show()
    app.processEvents()
    parent.pause()
    before = parent.task.d.qpos.copy()
    time = parent.task.d.time
    checks = []

    def inspect():
        dialog = app.activeModalWidget()
        checks.append(isinstance(dialog, ReferenceWindow) and not parent.timer.isActive())
        dialog.reject()

    try:
        for _ in range(2):
            QTimer.singleShot(0, inspect)
            parent.reference_button.click()
            assert checks.pop() and parent.timer.isActive()
            assert parent.task.paused and time == parent.task.d.time
            np.testing.assert_array_equal(before, parent.task.d.qpos)
            parent.invalidate()
            parent.refresh()
            app.processEvents()
        print("Opening and closing the viewer twice preserved the exercise state.")
    finally:
        parent.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assembly", action="store_true")
    parser.add_argument("--cad", nargs="?", const=HERE / "private_reference/2026-12-18", type=Path)
    args = parser.parse_args()
    app = QApplication([])
    app.setStyle("Fusion")
    for path in [CLIP, Path("missing_video.mp4")]:
        win = ReferenceWindow(clip=path)
        try:
            win.show()
            app.processEvents()
            if path == CLIP:
                check_view(win)
                if args.cad:
                    check_cad(win, args.cad)
            else:
                assert win.movie is None and not win.view.image.isNull()
        finally:
            win.close()
            del win
    if args.assembly:
        check_return(app)
