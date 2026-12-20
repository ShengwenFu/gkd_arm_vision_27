"""Run real image and physics checks. Optionally exercise Qt and record the visual assembly."""

import argparse
import csv
import subprocess
import xml.etree.ElementTree as ET
from itertools import product
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from assembly_scene import STEPS
from assembly_app import POSITIONS
from carrier_scene import (
    CONE_BASE, DEPTH, FITTED, GRIPS, HOME, MARKERS, MODULE_CAMERA_GEOMS, PITCH, POLES, STROKE,
    pitch_matrix,
)
from arm_scene import ArmScene, scene_options
from heavy_backend import NativeAssembly, assembly_task, assembly_vision
from simulation import CAMERA, ROOT, SIDES, TAGS, transform

OUT = ROOT / "preview/assembly"


def world_vertices(game, geom):
    mesh = geom.dataid[0]
    first = game.model.mesh_vertadr[mesh]
    vertices = game.model.mesh_vert[first : first + game.model.mesh_vertnum[mesh]]
    frame = game.data.geom(geom.id)
    return vertices @ frame.xmat.reshape(3, 3).T + frame.xpos


def check_camera_mount(game, task):
    model, d = game.model, game.data
    mount = model.body("camera_mount").id
    assert model.body("camera_mount").parentid[0] == model.body("base").id
    assert model.body("head_camera_cad").parentid[0] == mount
    assert model.geom("camera_proxy").bodyid[0] == model.camera(CAMERA).bodyid[0] == mount
    moved = [model.geom(f"camera_cad_{i:02d}") for i in MODULE_CAMERA_GEOMS]
    assert len(moved) == 5 and all(g.bodyid[0] == model.body("head_camera_cad").id for g in moved)
    assert sum(model.mesh_facenum[g.dataid[0]] for g in moved) == 156578 - 154118

    # The foot must sit flush on the actual 75 mm cover in the empty vehicle mesh.
    (plate,) = np.flatnonzero(model.geom_dataid == model.mesh("cad_200").id)
    foot = d.geom("head_foot")
    vertices = (world_vertices(game, model.geom(int(plate))) - foot.xpos) @ foot.xmat.reshape(3, 3)
    np.testing.assert_allclose(vertices.min(0), [-0.0375, -0.0375, -0.005], atol=1e-6)
    np.testing.assert_allclose(vertices.max(0), [0.0375, 0.0375, -0.002], atol=1e-6)
    optical = transform(d.site("optical_cv"))
    camera = transform(d.camera(CAMERA))
    np.testing.assert_allclose(camera @ np.diag([1, -1, -1, 1]), optical, atol=1e-10)
    np.testing.assert_allclose(
        optical[:3, 3] - d.body("camera_mount").xpos, 0.0025 * optical[:3, 2], atol=1e-9
    )
    assert optical[2, 2] < 0 and optical[2, 3] > foot.xpos[2]
    assert task.place((50, -16, 9))
    np.testing.assert_allclose(transform(d.camera(CAMERA)), camera, atol=1e-10)
    carrier = transform(d.body("carrier"))
    bar = world_vertices(game, model.geom("module_cad_11"))
    top = (bar - carrier[:3, 3]) @ carrier[:3, 2]
    for tag, x, marker in zip(TAGS, (-0.049, 0.049), MARKERS, strict=True):
        name = f"tag_cover_{tag}"
        cover = np.linalg.inv(carrier) @ transform(d.geom(name))
        np.testing.assert_allclose(cover[:3, :3], np.eye(3), atol=1e-9)
        half = model.geom(name).size[2]
        np.testing.assert_allclose(cover[:3, 3], [x, 0, top.max() + half], atol=1e-6)
        np.testing.assert_allclose(marker, [x, 0, top.max() + 2 * half + 0.00002], atol=1e-6)
    task.reset()
    print("Head plate, fixed camera, optical axes and both moving tag covers matched.")


def check_interfaces(game):
    model = game.model
    parts = [
        model.geom(f"module_cad_{i:02d}")
        for i in range(25)
        if i not in MODULE_CAMERA_GEOMS
    ]
    assert len(parts) == 20
    assert all(g.bodyid[0] == model.body("carrier").id for g in parts)
    assert sum(model.mesh_facenum[g.dataid[0]] for g in parts) == 154118
    with ZipFile(ROOT / "assets/vehicle_27_dec18.zip") as package:
        ref = ET.fromstring(package.read("model.xml"))
    cones = ref.findall("worldbody/body[@name='full']/geom[@mesh='cad_017']")
    assert len(cones) == 2
    installed = sorted([np.fromstring(g.get("pos"), sep=" ") for g in cones], key=lambda p: p[0])
    np.testing.assert_allclose(np.linalg.norm(GRIPS[1] - GRIPS[0]), 0.340)
    for i, side in enumerate(SIDES):
        # Compare with the actual hollow CAD guide mesh in the renderer.
        g = model.geom(f"module_cad_{18 - i:02d}")
        xyz = world_vertices(game, g)
        rim = game.data.site(side + "_mouth").xpos
        np.testing.assert_allclose(xyz[:, 2].max(), rim[2], atol=1e-6)
        np.testing.assert_allclose((xyz[:, :2].min(0) + xyz[:, :2].max(0)) / 2, rim[:2], atol=1e-5)
        local = [GRIPS[i, 0], 0, CONE_BASE]
        np.testing.assert_allclose(FITTED + pitch_matrix(PITCH) @ local, installed[i], atol=1e-8)
        pad = game.data.site(side + "_pad").xpos
        for j in range(POLES):
            offset = game.data.geom(f"{side}_coil_{j}").xpos - pad
            assert np.linalg.norm(offset[:2]) < 0.0125 and -0.002 < offset[2] < 0
    print("CAD mesh, guide mouths, magnetic arrays and installed pose matched.")


def check_marker_coverage(task, vision):
    """Exercise oblique corners and placements close to the edge of the sensor."""
    options = scene_options()
    poses = product(
        (-50, -48, -45, -25, 0, 25, 45, 48, 50),
        (-16, -12, -2, 6, 14),
        (-9, -7, -5, -3, 0, 3, 5, 7, 9),
    )
    base_inv = np.linalg.inv(transform(task.d.body("base")))
    errors = []
    for pose in poses:
        assert task.place(pose)
        tags = vision.detect(vision.render(options=options))
        try:
            pos, yaw = task.measure(tags)
        except ValueError as exc:
            raise AssertionError((pose, str(exc))) from exc
        truth = base_inv @ transform(task.d.body("carrier"))
        err = np.linalg.norm(pos - truth[:3, 3]) * 1000
        angle = abs(np.rad2deg(yaw) - pose[2])
        assert err < 0.75 and angle < 0.45, (pose, err, angle)
        errors.append((err, angle))
    task.reset()
    print("RGB localizations, max error (mm, deg)", len(errors), np.max(errors, axis=0))


def check_placements(game, task, vision):
    d = task.d
    opts = scene_options()
    rows = []

    def rescan():
        return vision.detect(vision.render(options=opts))

    corners = [(x, y, a) for x in (-50, 50) for y in (-16, 14) for a in (-9, 9)]
    for pose in (*POSITIONS, (0, 10, 0), (0, -5, 0), (8, 0, 0), (0, 0, 4), (0, 0, -5), *corners):
        print("Assembly pose", pose, flush=True)
        task.reset(pose)
        task.advance(150)
        assert d.ncon and not d.eq_active.any()
        assert np.isclose(d.body("carrier").xpos[2], HOME[2], atol=0.0001)
        rgb = vision.render(options=opts)
        tags = vision.detect(rgb)
        assert task.start(tags, rescan=rescan), (pose, task.error)
        # Compare with truth only after estimation and planning have finished.
        truth = np.linalg.inv(transform(d.body("base"))) @ transform(d.body("carrier"))
        pos, yaw = task.estimate
        err = np.linalg.norm(truth[:3, 3] - pos) * 1000
        angle = abs(np.rad2deg(yaw - np.arctan2(truth[1, 0], truth[0, 0])))
        assert err < 0.75 and angle < 0.45, (pose, err, angle)
        last = d.body("carrier").xpos.copy()
        observed = {}
        peak = np.zeros(2)
        for i in range(1900):
            task.advance(5)
            now = d.body("carrier").xpos
            peak = np.maximum(peak, task.pull)
            if task.pull.any():
                assert task.stage == 2 and np.all(task.insertion[0][task.pull > 0] > 0)
                np.testing.assert_allclose(np.sum(d.xfrc_applied[:, :3], axis=0), 0, atol=1e-10)
            if task.receiver.ctrl[0] < -0.0001:
                assert d.eq_active[task.seat] and task.insertion[0].max() < -0.008
            assert np.linalg.norm(now - last) < 0.004, "discontinuous carrier position"
            last = now.copy()
            if task.stage not in observed:
                observed[task.stage] = d.eq_active.copy()
                assert d is game.data and not d.warning.number.any()
                if task.stage == 2:
                    assert task.checked and not d.eq_active.any()
                    assert task.insertion[0].max() < 0 and not task.pull.any()
                if task.stage == 3:
                    depth, lateral, cosine = task.insertion
                    assert (peak > 0).all() and np.all(abs(depth - DEPTH) < 0.0015)
                    assert lateral.max() < 0.0015 and cosine.min() > np.cos(np.deg2rad(3))
                if task.stage == 5:
                    lift = 1000 * (now[2] - HOME[2])
                    contacts = {
                        frozenset(game.model.geom(k).name for k in pair) for pair in d.contact.geom
                    }
                    pads = {frozenset((s + "_magnet_contact", s + "_pad_face")) for s in SIDES}
                    assert lift > 80 and contacts <= pads, (lift, contacts)
            if not task.running:
                break
        assert task.stage == 9 and not task.error, (pose, task.stage, task.error)
        assert set(observed) == set(range(1, 10))
        for stage, active in observed.items():
            assert active[task.holds].all() == (3 <= stage <= 7)
            assert bool(active[task.seat]) == (stage >= 7)
        gaps = task.log[2][2] * 1000
        pre_seat = task.log[6][3]
        assert max(gaps) < 2 and pre_seat[0] < 0.004 and pre_seat[1] < np.deg2rad(3)
        task.advance(500)
        assert not d.warning.number.any() and task.gaps.min() > 0.080
        assert task.seat_error[0] < 0.001 and task.seat_error[1] < np.deg2rad(1)
        assert task.fitted_error[0] < 0.001 and task.fitted_error[1] < np.deg2rad(1)
        assert abs(d.joint("receiver_slide").qpos[0] + STROKE) < 0.0005
        rows.append(
            [
                *pose,
                err,
                angle,
                *gaps,
                lift,
                pre_seat[0] * 1000,
                np.rad2deg(pre_seat[1]),
                task.log[-1][1],
                *(depth * 1000),
                *(lateral * 1000),
                *peak,
                task.fitted_error[0] * 1000,
                np.degrees(task.fitted_error[1]),
            ]
        )
    print(
        "Cases, max vision error (mm, deg), max gaps (mm), min lift (mm), duration (s):",
        len(rows),
        np.max(rows, axis=0)[3:7],
        np.min(rows, axis=0)[7],
        rows[0][10],
        "min depth (mm), max final offset (mm, deg)",
        np.min(np.array(rows)[:, 11:13]),
        np.max(np.array(rows)[:, -2:], axis=0),
        flush=True,
    )
    with (OUT / "trials.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "dx_mm",
                "dy_mm",
                "yaw_deg",
                "vision_mm",
                "vision_deg",
                "left_gap_mm",
                "right_gap_mm",
                "lift_mm",
                "before_seating_mm",
                "before_seating_deg",
                "time_s",
                "left_depth_mm",
                "right_depth_mm",
                "left_radial_mm",
                "right_radial_mm",
                "left_peak_pull_N",
                "right_peak_pull_N",
                "final_mm",
                "final_deg",
            ]
        )
        writer.writerows(np.round(rows, 6))


def check_failures(task, vision):
    task.reset()
    rgb = vision.render(options=scene_options())
    original = vision.detect(rgb)

    def rescan():
        return vision.detect(vision.render(options=scene_options()))

    for crop, visible in ((slice(0, 720), 1), (slice(720, None), 1), (slice(None), 0)):
        masked = rgb.copy()
        masked[:, crop] = 0
        tags = vision.detect(masked)
        assert len(tags) == visible and not task.start(tags, rescan=rescan)
        assert "标记" in task.error and not task.d.eq_active.any()

    # Invalid observations and an unreachable target both inhibit motion.
    corrupted = {i: dict(tag, reprojection_rms_px=2.0) for i, tag in original.items()}
    assert not task.start(corrupted, rescan=rescan) and "重投影" in task.error
    task.reset()
    task.follow(rescan)
    task.advance(100)
    assert task.arm.moving
    calibration = task.camera_in_base.copy()
    task.camera_in_base[1, 3] += 0.5
    task.advance(25)
    assert task.warning and not task.arm.moving and task.estimate is None
    task.camera_in_base[:] = calibration
    task.advance(50)
    assert task.arm.moving and not task.warning

    task.reset((9, 0, 0))
    assert task.start(original, rescan=lambda: {})
    task.advance(2500)
    assert task.stage == 1 and task.warning and not task.d.eq_active.any()
    task.rescan = rescan
    task.advance(600)
    assert task.stage == 2 and task.estimate[0][0] > 0.0085
    task.rescan = lambda: {}
    task.advance(100)
    assert task.stage == 1 and task.warning and not task.d.eq_active.any()
    assert not task.pull.any() and not task.d.xfrc_applied.any()
    task.rescan = rescan
    task.advance(3000)
    assert task.stage >= 5 and task.d.eq_active[task.holds].all(), task.error
    task.reset((2, 0, 0))
    assert task.start(original, rescan=rescan, lift_only=True)
    task.advance(4200)
    assert task.checked and task.paused and task.stage == 5 and task.estimate[0][0] > 0.0015
    for i in (0, 1):
        task.reset()
        task.poles[i, :] = False
        assert task.start(original, rescan=rescan)
        task.advance(2800)
        assert "电磁铁" in task.error and not task.d.eq_active.any()
        assert not task.d.xfrc_applied.any() and task.d.body("carrier").xpos[2] < HOME[2] + 0.001
    task.reset()
    task.poles[0, 0] = False
    assert task.start(original, rescan=rescan)
    task.advance(2800)
    assert "电磁铁" in task.error and not task.d.eq_active.any()
    # Move the carrier after the exposure. A stale frame must not latch across a gap.
    task.reset((9, 0, 0))
    assert not task.start(original)
    assert task.error and not task.d.eq_active.any()
    assert task.start(original, rescan=lambda: original)
    task.advance(2500)
    assert task.error and not task.d.eq_active.any() and not task.pull.any()
    if isinstance(task, NativeAssembly):
        assert "视觉帧" in task.error and task.stage == 1 and not task.arm.moving
        task.reset()
        assert not task.start(dict(original), rescan=rescan) and "视觉帧" in task.error
    task.reset()
    assert task.start(original, rescan=rescan)
    for _ in range(850):
        if not task.running or task.stage >= 7:
            break
        task.advance(10)
    assert task.stage == 7
    task.d.eq_active[task.seat] = False
    task.advance(400)
    assert task.error and task.d.eq_active[task.holds].all()
    task.reset()
    assert not task.d.eq_active.any() and task.stage == 0
    print("Rescan, offset correction, occlusion, stale frame, failed coils and seat loss passed.")


def check_ui(record):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QApplication
    from drive_app import DriveWindow

    app = QApplication([])
    app.setStyle("Fusion")
    drive = DriveWindow()
    drive.show()
    drive.timer.stop()
    drive.assembly_button.click()
    w = drive.assembly_window
    w.timer.stop()
    t = w.task
    app.processEvents()
    try:
        assert w.isVisible() and not drive.isVisible()
        w.views["head"].click()
        w.refresh()
        assert w.view_key == "head" and w.views["head"].isChecked()
        assert len(w.scan()[1]) == 2
        assert w.follow_button.isChecked() and t.tracking
        w.follow_button.click()
        assert not t.tracking and w.controls[0].slider.isEnabled()
        for i, side in enumerate(SIDES):
            w.views[side].click()
            w.fields[i].click()
            assert not t.poles[i].any() and t.poles[1 - i].all() and "断电" in w.fields[i].text()
            w.fields[i].click()
            assert t.poles.all()
        w.views["home"].click()
        for i in (0, 7):
            base = t.arm.target.copy()
            ctl = w.controls[i]
            ctl.slider.setValue(ctl.slider.value() + 50)
            assert np.count_nonzero(t.arm.target - base) == 1
            t.advance(1)
            assert 0 < np.degrees(t.arm.reference[i] - base[i]) < 0.091
            t.advance(450)
            assert abs(t.arm.actual[i] - t.arm.target[i]) < np.deg2rad(0.02)
            ctl.number.setValue(999)
            assert abs(t.arm.target[i] - t.arm.limits[i, 1]) < 1e-7
            w.hold_button.click()
            np.testing.assert_allclose(t.arm.target, t.arm.actual)
            w.ready_button.click()
            t.advance(450)
        w.change_button.click()
        assert w.pose == 1
        w.lift_button.click()
        t.advance(4800)
        w.refresh()
        assert t.stage == 5 and t.paused and t.d.eq_active[t.holds].all()
        assert t.checked and "复核帧" in w.camera_title.text()
        assert not w.fields[0].isEnabled() and "吸合" in w.fields[1].text()
        assert not w.controls[0].slider.isEnabled()
        before = t.d.qpos.copy()
        t.advance(1000)
        np.testing.assert_equal(t.d.qpos, before)
        w.live.click()
        w.refresh()
        assert w.live.isChecked() and "实时" in w.camera_title.text()
        w.live.click()
        w.start_button.click()
        assert not t.paused
        QTest.keyClick(w, Qt.Key.Key_Space)
        assert t.paused
        QTest.keyClick(w, Qt.Key.Key_Space)
        assert not t.paused
        t.advance(5000)
        w.refresh()
        assert t.stage == 9 and t.d.eq_active[t.seat] and w.controls[7].slider.isEnabled()
        w.pose = 0
        w.reset()
        if record:
            video(app, w)
        else:
            check_follow(w)
        print("Drive switch, joints, limits, pause after lift, live image and handoff passed.")
    finally:
        w.close()
        assert drive.isVisible() and drive.timer.isActive()
        drive.close()


def check_follow(w, frame=None):
    """Move only the free body. The controller must acquire, follow, stop and relock."""
    from PySide6.QtCore import QPoint, Qt
    from PySide6.QtTest import QTest

    t = w.task
    if not w.follow_button.isChecked():
        w.follow_button.click()
    w.set_view("home")
    w.reset()

    def advance(count, name=None):
        for i in range(count):
            w.advance(25)
            if frame is not None:
                frame(name if i == count - 1 else None)
        w.refresh()
        assert not t.error and not t.d.warning.number.any()

    def drag(x, y, shift=False):
        start = w.view.rect().center()
        button = Qt.MouseButton.LeftButton
        modifier = Qt.KeyboardModifier.ShiftModifier if shift else Qt.KeyboardModifier.NoModifier
        QTest.mousePress(w.view, button, modifier, start)
        assert t.dragging
        for i in range(1, 13):
            end = start + QPoint(round(x * i / 12), round(y * i / 12))
            QTest.mouseMove(w.view, end)
            advance(1)
        QTest.mouseRelease(w.view, button, modifier, end)
        assert not t.dragging

    advance(30, "window")
    assert t.frames == 30 and t.settled and not w.controls[0].slider.isEnabled()
    assert t.insertion[1].max() < 0.0015
    w.pause_button.click()
    before = t.d.qpos.copy()
    w.advance(100)
    assert t.frames == 30 and not t.place((20, 0, 0))
    np.testing.assert_equal(before, t.d.qpos)
    w.pause_button.click()
    if frame is not None:
        w.set_view("L")
        frame("array", 18)
    w.set_view("pickup")
    advance(4, "sockets")
    w.demo_button.click()
    rows = []
    for i in range(160):
        advance(1, {40: "follow_right", 120: "follow_left"}.get(i))
        assert t.stage == 0 and t.tracking and not t.warning and not t.d.eq_active.any()
        depth, radial, _ = t.insertion
        assert depth.max() < -0.025 and radial.max() < 0.008, (i, depth, radial)
        rows.append([(i + 1) / 20, *t.placement, *(-1000 * depth), *(1000 * radial)])
    w.demo_button.click()
    with (OUT / "follow.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "time_s",
                "x_mm",
                "y_mm",
                "yaw_deg",
                "left_above_mm",
                "right_above_mm",
                "left_radial_mm",
                "right_radial_mm",
            ]
        )
        writer.writerows(np.round(rows, 6))
    errors = np.array(rows)[:, -2:]
    print(
        "8 s moving, 160 RGB samples, lateral mean and max (mm)",
        errors.mean(axis=0),
        errors.max(axis=0),
        flush=True,
    )
    advance(15)
    assert t.settled and t.insertion[1].max() < 0.0015
    # An identical arm command while the part moves behind the mask demonstrates
    # that neither the mouse nor the simulator's carrier pose drives the IK.
    w.mask.click()
    advance(3)
    assert t.warning and not w.start_button.isEnabled()
    held = t.arm.target.copy()
    drag(46, 6)
    advance(9, "lost")
    assert t.insertion[1].min() > 0.025 and t.estimate is None and not t.d.eq_active.any()
    np.testing.assert_equal(t.arm.target, held)
    w.mask.click()
    advance(1)
    np.testing.assert_equal(t.arm.target, held)
    advance(19, "recovered")
    assert t.settled and t.insertion[1].max() < 0.0015
    assert abs(t.placement[0]) > 20 and abs(t.placement[1]) > 1
    old = t.placement.copy()
    drag(86, 0, shift=True)
    assert abs(t.placement[2] - old[2]) >= 7
    np.testing.assert_allclose(t.placement[:2], old[:2])
    advance(20, "follow")
    assert t.settled and t.insertion[1].max() < 0.0015
    w.start_button.click()
    assert t.stage == 1
    # Interrupt approach again. Even a stationary grab must inhibit descent.
    drag(-26, -10)
    assert t.stage == 1 and not t.d.eq_active.any()
    seen = set()
    for _ in range(340):
        stage = t.stage
        if stage not in seen:
            seen.add(stage)
            if stage in (3, 5, 7):
                assert not t.place((10, 0, 0))
            if stage in (4, 6, 8):
                w.set_view({4: "home", 6: "dock", 8: "home"}[stage])
            name = {3: "aligned", 5: "lift", 7: "handoff"}.get(stage)
        else:
            name = None
        advance(1, name)
        if not t.running:
            break
    assert t.stage == len(STEPS) - 1 and seen == set(range(1, 9)), (t.stage, t.error)
    assert t.d.eq_active[t.seat] and not t.d.eq_active[t.holds].any()
    if frame is not None:
        frame("installed", 28)
    print(
        "Drag, yaw, pause, masked movement, relock, mid-approach movement and installation passed."
    )


def video(app, w):
    from PySide6.QtGui import QImage

    # Record the real Qt dashboard while the MuJoCo plant runs at 25 steps per frame.
    w.resize(1350, 850)
    app.processEvents()
    w.refresh()
    command = [
        "ffmpeg",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgba",
        "-s",
        "1350x850",
        "-r",
        "20",
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-crf",
        "16",
        "-preset",
        "veryfast",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(OUT / "assembly.mp4"),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as video_out:

        def frame(name=None, repeats=1):
            w.refresh()
            app.processEvents()
            image = (
                w.grab().toImage().scaled(1350, 850).convertToFormat(QImage.Format.Format_RGBA8888)
            )
            if name:
                assert image.save(str(OUT / (name + ".png")))
            for _ in range(repeats):
                video_out.stdin.write(image.constBits())

        check_follow(w, frame)
        video_out.stdin.close()
        assert video_out.wait() == 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ui", action="store_true")
    parser.add_argument("--follow", action="store_true", help="只验证独立双臂跟随窗口")
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--out", type=Path, default=OUT, help="验证结果目录")
    args = parser.parse_args()
    OUT = args.out
    OUT.mkdir(parents=True, exist_ok=True)
    if args.follow:
        from PySide6.QtWidgets import QApplication
        from PySide6.QtGui import QFont
        from assembly_app import AssemblyWindow

        app = QApplication([])
        app.setStyle("Fusion")
        app.setFont(QFont("PingFang SC", 13))
        w = AssemblyWindow()
        w.show()
        w.timer.stop()
        app.processEvents()
        try:
            if args.record:
                video(app, w)
            else:
                check_follow(w)
        finally:
            w.close()
        raise SystemExit(0)
    game = ArmScene()
    with assembly_vision(game) as vision:
        task = assembly_task(vision)
        print("Assembly engine:", type(vision).__name__, type(task).__name__, flush=True)
        check_interfaces(game)
        check_camera_mount(game, task)
        check_marker_coverage(task, vision)
        check_placements(game, task, vision)
        check_failures(task, vision)
    if args.ui or args.record:
        check_ui(args.record)
