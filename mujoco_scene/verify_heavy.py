"""Verify the compiled GKD Heavy library against the driving scene and optional Qt controls."""

import argparse
import math
from pathlib import Path

import cv2
import mujoco as mj
import numpy as np

from drive_field import HALF_SIZE, SPAWN, WALL_HEIGHT, follow_elevation, read_field
from heavy_drive import HeavyScene, WHEELS
from simulation import transform


def place(scene, xy):
    scene.reset()
    scene.data.qpos[:2] = xy
    mj.mj_forward(scene.model, scene.data)
    assert scene.data.ncon == 0, xy


def check_field(scene):
    m, d = scene.model, scene.data
    np.testing.assert_allclose(d.qpos[:3], [*SPAWN, 0])
    assert not d.ncon
    # Compare the compiled visual meshes back in world coordinates with the STL.
    triangles = []
    for i in range(m.ngeom):
        if not m.geom(i).name.startswith("field_visual_"):
            continue
        assert not m.geom_contype[i] and not m.geom_conaffinity[i]
        mesh = m.mesh(m.geom_dataid[i])
        start = mesh.vertadr[0]
        local = m.mesh_vert[start : start + mesh.vertnum[0]]
        world = local @ d.geom(i).xmat.reshape(3, 3).T + d.geom(i).xpos
        faces = m.mesh_face[mesh.faceadr[0] : mesh.faceadr[0] + mesh.facenum[0]]
        triangles.append(world[faces])
    source = read_field()["vertices"]
    compiled = np.vstack(triangles).reshape(-1, 3)
    assert len(compiled) == 3 * len(source) == 3 * 4946
    np.testing.assert_allclose(compiled.min(0), [-6.3, -4.3, -0.1], atol=1e-6)
    np.testing.assert_allclose(compiled.max(0), [6.3, 4.3, 0.42], atol=1e-6)
    # Material grouping changes triangle order. Match faces within float32 precision.
    distance, indices = cv2.batchDistance(
        compiled.reshape(-1, 9).astype(np.float32),
        source.reshape(-1, 9).copy(),
        cv2.CV_32F,
        normType=cv2.NORM_L2,
        K=1,
    )
    assert distance.max() < 2e-6 and len(np.unique(indices)) == len(source)
    print(f"Field STL verified: {len(source)} triangles, 12.6 x 8.6 m, clear starting pose")
    camera = mj.MjvCamera()
    camera.azimuth, camera.elevation = 90, -29
    camera.lookat[:] = [0, -3.65, 0.275]
    assert follow_elevation(m, d, camera) < -60
    camera.lookat[:] = [0, 0, 0.275]
    assert follow_elevation(m, d, camera) == camera.elevation == -29

    # Start on a clear lane for each approach. A bridge test must first enter
    # the recess past the platform's outer edge, then stop at the beam itself.
    for sign in (-1, 1):
        toward = "D" if sign > 0 else "A"
        inward = "A" if sign > 0 else "D"
        endward = "S" if sign > 0 else "W"
        for xy, key, steps, obstacle, axis, expected_stop in (
            ((sign * 4.75, 0), toward, 1050, "wall_0", 0, 5.70),
            ((0, 0), "W" if sign > 0 else "S", 2600, "wall_1", 1, 3.70),
            ((sign * 4.75, 0), inward, 1050, "deck", 0, 3.79),
            ((0, 0), toward, 1100, "deck", 0, 1.21),
            ((sign * 4.75, -sign * 3.46), inward, 1600, "bridge", 0, 2.945),
            ((sign * 3.1, -sign * 3.46), endward, 600, "end", 1, -3.57),
            ((sign * 5.625, -sign * 2.5), endward, 1150, "corner", 1, -3.26),
        ):
            place(scene, xy)
            scene.input(key)
            scene.step(steps)
            hits = {m.geom(int(g)).name for c in d.contact for g in c.geom}
            assert f"{obstacle}_{sign}" in hits, (xy, key, hits, d.qpos[:3])
            assert abs(sign * d.qpos[axis] - expected_stop) < 0.065, d.qpos[:3]
            assert abs(d.qvel[axis]) < 0.005 and not d.warning.number.any(), (xy, key, d.qvel[:3])
    print("Both sides passed wall, platform, opening, overhead beam and corner tests")

    # Drive from the actual spawn around the high deck and across the centre emblem.
    scene.reset()
    for key, steps in (("W", 2550), ("A", 2375), ("S", 1050)):
        scene.input(key)
        for _ in range(steps // 25):
            scene.step(25)
            assert not d.ncon and not d.warning.number.any(), (key, d.qpos[:3])
        scene.input("")
        scene.step(500)
    np.testing.assert_allclose(d.qpos[:2], [0, 0], atol=0.02)
    scene.reset()
    print("Spawn to centre via the open lane passed")


def check_motion(scene):
    m, d = scene.model, scene.data
    assert m.opt.timestep == scene.dt == 0.002
    start = d.qpos.copy()
    # The start pad is near two walls. Keep the full one-second motion tests in the centre.
    place(scene, (0, 0))
    base = d.body("base")
    rigid = {name: transform(d.body(name)) for name in ("L_base", "R_base", "camera_mount")}
    for name in rigid:
        assert m.body_parentid[m.body(name).id] == m.body("base").id
    for i, name in enumerate(WHEELS):
        np.testing.assert_allclose(d.body(name).xpos[:2], scene.layout.xy_m[i], atol=1e-6)
    for key, axis, sign in [
        ("W", 1, 1),
        ("S", 1, -1),
        ("A", 0, -1),
        ("D", 0, 1),
        ("Q", 2, 1),
        ("E", 2, -1),
    ]:
        place(scene, (0, 0))
        scene.input(key)
        scene.step(500)
        assert 0.85 < sign * d.qpos[axis] < 1.05, (key, d.qpos[:3])
        assert max(abs(np.delete(d.qpos[:3], axis))) < 0.01, (key, d.qpos[:3])
        assert not d.ncon and not d.warning.number.any()
        # Continuous turns load the wheel joints slightly even at constant angular speed.
        np.testing.assert_allclose(
            d.qvel[scene.wheel_dofs],
            scene.command.wheel_rad_s,
            atol=0.001,
            rtol=0.005 if axis == 2 else 0,
        )
        np.testing.assert_allclose(
            d.actuator_velocity[scene.rolling], d.actuator_velocity[scene.traction], atol=0.005
        )
        np.testing.assert_array_equal(d.ctrl[scene.rolling], scene.effort_n)
        for name, local in rigid.items():
            np.testing.assert_allclose(transform(d.body(name)), transform(base) @ local, atol=1e-8)
        scene.input("")
        scene.step(500)
        np.testing.assert_allclose(d.qvel[:3], 0, atol=0.001)
    print("Six directions, wheel feedback, camera, both arm mounts and braking passed")

    place(scene, (0, 0))
    scene.input("R")
    scene.input("")
    scene.step(785)
    scene.input(None)
    scene.step(500)
    assert not scene.command.spin and abs(d.qpos[2] - math.pi / 2) < 0.003
    scene.input("W")
    scene.step(500)
    assert d.qpos[0] < -0.85 and abs(d.qpos[1]) < 0.02
    scene.reset()
    scene.input("W")
    scene.step(4200)
    assert 3.6 < d.qpos[1] < 3.9 and d.ncon > 0 and abs(d.qvel[1]) < 0.005
    assert any(m.geom(int(g)).name == "wall_1_1" for c in d.contact for g in c.geom)
    assert not d.warning.number.any()
    scene.reset()
    np.testing.assert_array_equal(d.qpos, start)
    assert d.time == 0 and not d.ncon and not d.ctrl[scene.traction].any()
    print("Heading-relative motion, wall collision and reset passed")


def check_controller(scene, csv_path):
    m, d = scene.model, scene.data
    drives = scene.rolling + scene.traction
    assert np.all(m.actuator_biastype[drives] == mj.mjtBias.mjBIAS_NONE)
    # Inject motion without a command. The first C++ output should oppose it at just that wheel.
    scene.reset()
    d.qvel[scene.wheel_dofs[1]] = 0.25 / scene.layout.radius_m
    scene.step()
    np.testing.assert_allclose(scene.feedback_mps, [0, 0.25, 0, 0], atol=1e-8)
    assert scene.effort_n[1] < 0 and np.count_nonzero(scene.effort_n) == 1
    scene.input(None)
    assert not scene.effort_n.any() and not d.ctrl[drives].any()

    # A batch of N physics steps must observe N new feedback samples, even with no key events.
    place(scene, (0, 0))
    scene.input("WDQ")
    scene.step(150)
    reference = np.r_[d.qpos, d.qvel, scene.effort_n]
    place(scene, (0, 0))
    scene.input("WDQ")
    for _ in range(150):
        scene.step()
    np.testing.assert_allclose(np.r_[d.qpos, d.qvel, scene.effort_n], reference, atol=1e-9)

    # Same scene, key and sim clock. Changing only the C++ gains must change motion.
    half = HeavyScene(pid=(scene.gains.kp / 2, scene.gains.ki, scene.gains.kd))
    zero = HeavyScene(pid=(0, 0, 0))
    curves = []
    n = round(1 / scene.dt)
    for run in (scene, half, zero):
        place(run, (0, 0))
        run.input("W")
        target = run.command.forward_mps
        speed = [0.0]
        for i in range(2 * n):
            if i == n:
                run.input("")
            run.step()
            assert not run.data.ncon and not run.data.warning.number.any()
            speed.append(run.data.qvel[1])
        curves.append(np.array(speed))
    nominal, slower, off = curves
    assert nominal[n // 10] > slower[n // 10] > 0
    np.testing.assert_allclose(off, 0, atol=1e-9)
    np.testing.assert_allclose(zero.data.qpos[:3], 0, atol=1e-9)
    assert not zero.effort_n.any()
    for run, curve in ((scene, nominal), (half, slower)):
        t95 = np.flatnonzero(curve >= 0.95 * target)[0] * scene.dt
        stop = np.flatnonzero(abs(curve[n:]) < 0.05)[0] * scene.dt
        print(
            f"GKD Kp={run.gains.kp:g} | v(100 ms)={curve[n//10]:.4f} m/s | "
            f"95% in {t95*1000:.0f} ms | stop in {stop*1000:.0f} ms"
        )
    print("Zero gains: no motion. Wheel perturbation and batched feedback passed.")
    if csv_path:
        csv_path.parent.mkdir(exist_ok=True, parents=True)
        np.savetxt(
            csv_path,
            np.column_stack([np.arange(2 * n + 1) * scene.dt, *curves]),
            delimiter=",",
            fmt="%.9f",
            comments="",
            header="time_s,default_mps,half_kp_mps,zero_pid_mps",
        )
    scene.reset()


def check_window():
    from PySide6.QtCore import QEvent, Qt
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QApplication
    from drive_app import DriveWindow

    app = QApplication([])
    win = DriveWindow()
    win.timer.stop()
    try:
        win.show()
        app.processEvents()
        scene = win.scene
        QTest.keyPress(win, Qt.Key.Key_W)
        scene.step(250)
        assert scene.data.qpos[1] - SPAWN[1] > 0.35
        win.refresh()
        assert len(win.readouts) == 17
        assert (
            abs(float(win.readouts[6].text()) - scene.feedback_mps[0] / scene.layout.radius_m)
            < 0.006
        )
        assert abs(float(win.readouts[7].text()) - scene.effort_n[0]) < 0.051
        QTest.keyRelease(win, Qt.Key.Key_W)
        assert scene.command.forward_mps == 0
        QTest.keyClick(win, Qt.Key.Key_R)
        assert scene.command.spin
        QTest.keyClick(win, Qt.Key.Key_Space)
        assert not scene.command.spin and not win.held
        QTest.keyPress(win, Qt.Key.Key_D)
        QTest.keyClick(win, Qt.Key.Key_R)
        app.sendEvent(win, QEvent(QEvent.Type.WindowDeactivate))
        assert not win.held and not scene.command.spin and not scene.data.ctrl[scene.traction].any()
        for width, height in ((920, 660), (1180, 742), (1550, 720)):
            win.resize(width, height)
            app.processEvents()
            QTest.keyClick(win, Qt.Key.Key_C)
            win.refresh()
            assert win.overhead and not win.view.image.isNull()
            cam = win.view.camera
            np.testing.assert_allclose(cam.lookat, [0, 0, 0])
            assert cam.elevation == -90 and cam.azimuth == 90
            # Project the top of the enclosure into the widget after ImageView's crop.
            aspect = win.view.width() / win.view.height()
            h = (cam.distance - WALL_HEIGHT) * math.tan(
                math.radians(scene.model.vis.global_.fovy / 2)
            )
            w = h * win.renderer.width / win.renderer.height
            assert min(w, h * aspect) > HALF_SIZE[0]
            assert min(h, w / aspect) > HALF_SIZE[1]
            QTest.keyClick(win, Qt.Key.Key_C)
            win.refresh()
            assert not win.overhead
            np.testing.assert_allclose(win.view.camera.lookat[:2], scene.data.qpos[:2])
        win.reset()
        assert not scene.data.time and not win.held
        np.testing.assert_allclose(scene.data.qpos[:3], [*SPAWN, 0])
        print("Qt keyboard input, spin cancel, focus loss, view switching and reset passed")
    finally:
        win.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ui", action="store_true")
    parser.add_argument("--csv", type=Path, help="保存三组 PID 的速度响应")
    args = parser.parse_args()
    scene = HeavyScene()
    check_field(scene)
    check_motion(scene)
    check_controller(scene, args.csv)
    if args.ui:
        check_window()
