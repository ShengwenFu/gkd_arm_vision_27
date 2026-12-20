"""Offline checks for the supplied CAD, motion, RGB pose estimates, and capture format."""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np
from PIL import Image

from simulation import (
    BOARD_DEFAULT,
    CAMERA,
    ROOT,
    SIDES,
    TAGS,
    Bench,
    Vision,
    error_metrics,
)


def check_tool(bench, side):
    """Trace visible meshes independently of the invisible physics proxies."""
    m, d = bench.model, bench.data
    tip = d.site(side + "_tcp")
    axis, _, normal = tip.xmat.reshape(3, 3).T
    contact = d.geom(side + "_magnet_contact")
    np.testing.assert_allclose(contact.xmat.reshape(3, 3)[:, 2], normal, atol=1e-8)
    np.testing.assert_allclose(contact.xpos + 0.01 * normal, tip.xpos, atol=1e-8)
    np.testing.assert_allclose(
        m.geom(side + "_magnet_contact").size[:2], [0.0125, 0.010], atol=1e-8
    )
    hit = np.zeros(1, dtype=np.int32)
    group = np.array([0, 0, 1, 0, 0, 0], dtype=np.uint8)
    for offset, depth in [(0.0, 0.010), (0.017, 0.011), (-0.017, 0.011)]:
        origin = tip.xpos + 0.010 * normal + offset * axis
        distance = mj.mj_ray(m, d, origin, -normal, group, 1, -1, hit)
        np.testing.assert_allclose(distance, depth, atol=2e-6)
        if offset:
            assert m.geom_dataid[hit[0]] == m.mesh("wrist_graphite").id
        else:
            assert hit[0] == m.geom(side + "_magnet").id


def check_alignment(bench, meta):
    """Compare both mounted arms with unsimplified saved CAD bounds at the CAD key."""
    m, d = bench.model, bench.data
    worst = 0.0
    for side in SIDES:
        mount = d.body(side + "_base").xpos
        for name, bounds in meta["arm"]["cad_bounds_relative_to_mount"].items():
            mesh = m.mesh(name)
            link = name.split("_")[0]
            body = m.body(side + "_" + ("base" if link == "fixed" else link))
            ids = np.flatnonzero((m.geom_bodyid == body.id) & (m.geom_dataid == mesh.id))
            assert len(ids) == 1, (side, name, ids)
            geom = d.geom(int(ids[0]))
            start = m.mesh_vertadr[mesh.id]
            v = m.mesh_vert[start : start + m.mesh_vertnum[mesh.id]]
            pts = v @ geom.xmat.reshape(3, 3).T + geom.xpos - mount
            measured = np.stack([pts.min(0), pts.max(0)])
            worst = max(worst, float(np.abs(measured - bounds).max()))
            np.testing.assert_allclose(
                measured, bounds, atol=0.0001, rtol=0, err_msg=f"{side} {name}"
            )
    print(f"CAD group bounding boxes, largest coordinate difference {worst * 1000:.4f} mm")


def check_arms(bench):
    m, d = bench.model, bench.data
    cad = json.loads((ROOT / "assets" / "geometry.json").read_text())
    assert cad["visible_top_level"] == 60 and not cad["unmeshed"]
    assert cad["visible_occurrences"] == {"base": 197, "exterior": 99, "L": 92, "R": 92}
    inventory = cad["arm"]["occurrences"]
    labels = [name for parts in inventory.values() for name in parts]
    assert len(labels) == len(set(labels)) == 92
    assert len(cad["arm"]["hidden"]) == 6 and not set(labels).intersection(cad["arm"]["hidden"])
    assert "4310 减速电机1.1-1" in inventory["fore"]
    assert {"电磁铁固定-3", "末端轴承座-2", "末端板-1"} <= set(inventory["wrist"])
    assert cad["magnet"]["added_per_arm"] == 1 and cad["magnet"]["mount_inferred"]
    np.testing.assert_allclose(cad["tube_bbox_mm"]["upper"], [50, 50, 150])
    np.testing.assert_allclose(cad["tube_bbox_mm"]["fore"], [40, 40, 185])
    assert (m.nq, m.nv, m.nu) == (15, 14, 8)
    names = [f"{side}_J{j}" for side in SIDES for j in range(1, 5)]
    assert [m.joint(j).name for j in range(m.njnt)] == names + ["badge_free"]
    assert [m.actuator(j).name for j in range(m.nu)] == names
    for label in ("cad", "inspect", "ready"):
        bench.reset(label)
        if label == "cad":
            check_alignment(bench, cad)
        assert d.ncon == 0 and np.allclose(bench.arm_qpos, d.ctrl)
        limits = m.jnt_range[bench.arm_joints]
        assert (limits[:, 0] <= bench.arm_qpos).all() and (bench.arm_qpos <= limits[:, 1]).all()
        for side in SIDES:
            check_tool(bench, side)
            if label == "cad":
                relative = d.site(side + "_tcp").xpos - d.body(side + "_base").xpos
                np.testing.assert_allclose(relative, cad["cad_tcp_relative_to_mount"], atol=1e-8)
    for side, other in [("L", "R"), ("R", "L")]:
        bench.reset()
        original = bench.frames()["T_world_tcp"]
        i = m.actuator(side + "_J4").id
        bench.set_joint(i, 46)
        bench.step(600)
        assert abs(np.degrees(d.qpos[i]) - 46) < 0.1
        moved = bench.frames()["T_world_tcp"]
        np.testing.assert_allclose(moved[other], original[other], atol=1e-8)
        np.testing.assert_allclose(
            np.linalg.norm(moved[side][:3, 3] - original[side][:3, 3]),
            2 * 0.1125 * np.sin(np.radians(15)),
            atol=0.0003,
        )
        check_tool(bench, side)
    bench.reset("cad")
    for goal in ("inspect", "cad"):
        bench.move_to(goal)
        while bench.queue:
            bench.step()
            assert not d.ncon, (goal, d.time, d.ncon)
        np.testing.assert_allclose(bench.arm_qpos, m.key(goal).ctrl, atol=np.radians(0.1))
    bench.reset()
    print(
        "Verified 92 CAD instances + 1 magnet per arm, both J4s, tool faces, and preset transitions"
    )


def check_badge(bench, vision):
    m, d, badge = bench.model, bench.data, bench.badge
    assert m.joint("badge_free").type[0] == mj.mjtJoint.mjJNT_FREE
    for pose in ("cad", "ready", "inspect"):
        bench.reset(pose)
        assert badge.powered and badge.attached and not badge.held
        assert badge.gap < 1e-8 and not badge.lift() and not badge.place()
        np.testing.assert_allclose(d.qpos, m.key(pose).qpos)

    bench.reset()
    original = bench.arm_qpos
    default_boards = d.mocap_pos[bench.boards].copy()
    for power_first in (False, True):
        badge.set_power(False)
        bench.step(150)
        assert not badge.attached and badge.phase == "resting" and d.ncon > 0
        assert set(d.contact.geom.flatten()) == {m.geom("badge_pad").id, m.geom("badge_foot").id}
        assert badge.lift() and not badge.lift() and not badge.place()
        bench.step(160)
        assert badge.phase == "lifting" and 0.020 < badge.gap < 0.080
        bench.step(250)
        assert badge.phase == "held" and abs(badge.gap - 0.105) < 0.001 and not d.ncon
        if power_first:
            badge.set_power(True)
            bench.step(300)
            assert badge.held and not badge.attached and badge.gap > 0.1
        assert badge.place() and not badge.place()
        bench.step(355)
        assert not badge.attached and not badge.held and badge.joint.qvel[2] < 0
        bench.step(250)
        assert badge.attached == power_first and badge.seated
        if not power_first:
            badge.set_power(True)
            bench.step(100)
        assert badge.attached and badge.gap < 0.0002 and not d.ncon
        assert not d.warning.number.any()
    np.testing.assert_allclose(bench.arm_qpos, original, atol=1e-7)
    np.testing.assert_allclose(d.mocap_pos[bench.boards], default_boards)
    # An unheld token away from the pad must not jump back on power-up either.
    badge.set_power(False)
    badge.joint.qpos[2] += 0.055
    badge.set_power(True)
    bench.step(10)
    assert not badge.attached and badge.gap > 0.05

    # Reset only the token during a lift. Keep joint targets, boards and time.
    bench.reset()
    bench.set_boards(20, 165, 620)
    bench.move_to("inspect")
    badge.set_power(False)
    assert badge.lift()
    bench.step(130)
    assert badge.phase == "lifting"
    state = (bench.arm_qpos, d.ctrl.copy(), d.mocap_pos[bench.boards].copy(), d.time)
    with TemporaryDirectory() as tmp:
        payload = json.loads((vision.capture(Path(tmp)) / "frame.json").read_text())
        assert payload["badge"] == badge.snapshot()
        for name in ("T_world_badge", "T_world_badge_dock"):
            np.testing.assert_allclose(payload["ground_truth"][name], bench.frames()[name])
        np.testing.assert_allclose(payload["qpos_rad"], bench.arm_qpos)
        np.testing.assert_allclose(payload["qvel_rad_s"], bench.arm_qvel)
    badge.reset()
    assert badge.attached and not badge.held and badge.motion is None
    assert d.time == state[3] and bench.queue
    np.testing.assert_array_equal(bench.arm_qpos, state[0])
    np.testing.assert_array_equal(d.ctrl, state[1])
    np.testing.assert_array_equal(d.mocap_pos[bench.boards], state[2])
    bench.reset()
    print("Badge lift, release, contact, both power sequences, no remote latch, capture and reset passed")


def check_motion(bench, vision, previews):
    m, d = bench.model, bench.data
    check_arms(bench)
    assert m.body("static_exterior").geomnum[0] > 0
    options = mj.MjvOption()
    full = vision.render("overview")
    options.geomgroup[1] = 0
    hidden = vision.render("overview", options)
    assert np.count_nonzero(np.any(full != hidden, axis=2)) > 2000, "Exterior layer invisible"
    np.testing.assert_array_equal(vision.render("overview"), full)
    print("Verified static exterior toggle, 480 visible CAD instances + 2 standalone magnets")
    bench.demonstrate()
    frames = 0
    lag = 0.0
    settled = 0.0
    visited = []
    while bench.queue:
        pose = bench.queue[0][0]
        remaining = len(bench.queue)
        bench.step()
        frames += 1
        assert frames < 15000, "Demo timeout"
        assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
        assert d.ncon == 0, (d.time, d.ncon)
        assert np.all(np.abs(d.actuator_force) <= m.actuator_forcerange[:, 1] + 1e-7)
        lag = max(lag, float(np.degrees(np.abs(d.ctrl - bench.arm_qpos).max())))
        if len(bench.queue) == remaining:
            continue
        visited.append(pose)
        err = float(np.degrees(np.abs(bench.arm_qpos - m.key(pose).ctrl).max()))
        assert err < 0.1, err
        settled = max(settled, err)
        rgb = vision.render()
        seen = set(vision.detect(rgb))
        if pose == "inspect":
            assert not seen, seen
            for s, i in zip(SIDES, TAGS):
                delta = d.site(f"tag_{i}").xpos - d.site(s + "_tcp").xpos
                np.testing.assert_allclose(delta, [0, 0.046, 0], atol=0.0005)
            if previews:
                Image.fromarray(rgb).save(previews / "occluded.png")
        else:
            assert seen == set(TAGS), seen
    assert visited == ["ready", "inspect", "ready", "cad", "ready"]
    assert lag < 8 and not d.warning.number.any()
    print(
        f"Demo {frames} steps, {d.time:.3f} s, no contacts, peak tracking lag {lag:.3f} deg, max settled error {settled:.4f} deg"
    )
    bench.reset()
    bench.set_joint(0, -11)
    bench.step(500)
    assert abs(np.degrees(d.qpos[0]) + 11) < 0.1
    bench.reset()


def arm_previews(bench, vision, previews):
    """Use only the external camera for the close-ups. Keep optical images uncropped."""
    view = mj.MjvCamera()
    mj.mjv_defaultFreeCamera(bench.model, view)
    view.lookat[:] = [0, 0.268, 0.528]
    view.distance, view.azimuth, view.elevation = 0.825, -72, -15
    overview = vision.render(view)
    Image.fromarray(overview[105:-105]).save(previews / "arms.png")
    options = mj.MjvOption()
    options.geomgroup[0] = 0
    details = []
    for side, azimuth in [("L", -40), ("R", -140)]:
        tip = bench.data.site(side + "_tcp").xpos
        hub = bench.data.body(side + "_wrist").xpos
        view.lookat[:] = 0.54 * tip + 0.46 * hub
        view.distance, view.azimuth, view.elevation = 0.238, azimuth, 43
        image = vision.render(view, options)
        details.append(image[198:865, 195:-195].copy())
    strip = np.full((details[0].shape[0], 8, 3), [25, 34, 46], dtype=np.uint8)
    Image.fromarray(np.hstack((details[0], strip, details[1]))).save(previews / "wrists.png")


def check_camera(bench, vision, previews):
    d = bench.data
    errors = []
    for config in (BOARD_DEFAULT, (20, 165, 620), (-24, 160, 660), (0, 150, 730), (-14, 205, 692)):
        bench.set_boards(*config)
        frames = bench.frames()
        rgb = vision.render()
        assert rgb.shape == (1080, 1440, 3)
        cam = d.cam(CAMERA)
        T_wc = frames["T_world_camera"]
        np.testing.assert_allclose(T_wc[:3, 3], cam.xpos, atol=1e-9)
        np.testing.assert_allclose(
            T_wc[:3, :3], cam.xmat.reshape(3, 3) @ np.diag([1, -1, -1]), atol=1e-8
        )
        poses = vision.detect(rgb)
        assert set(poses) == set(TAGS), (config, poses.keys())
        for s, tag in zip(SIDES, TAGS):
            np.testing.assert_allclose(
                frames["T_world_base"][s] @ frames["T_base_camera"][s], T_wc, atol=1e-9
            )
            T_ct = frames["T_camera_tag"][tag]
            target_world = (T_wc @ T_ct)[:3, 3] * 1000
            shift, span, y = config
            np.testing.assert_allclose(
                target_world, [shift + (-0.5 if s == "L" else 0.5) * span, y - 4.2, 326], atol=0.001
            )
            item = poses[tag]
            e = error_metrics(item["T_camera_tag"], T_ct)
            errors.append(e["position_mm"])
            assert e["position_mm"] < 2.0 and e["rotation_deg"] < 3.0, e
            assert item["reprojection_rms_px"] < 1.0
            if config == BOARD_DEFAULT:
                print(
                    f"ID {tag} | position {e['position_mm']:.3f} mm | angle {e['rotation_deg']:.3f} deg | reprojection {item['reprojection_rms_px']:.3f} px"
                )
        if config == BOARD_DEFAULT and previews:
            Image.fromarray(rgb).save(previews / "camera.png")
            Image.fromarray(vision.render("overview")).save(previews / "overview.png")
            arm_previews(bench, vision, previews)
    print(
        f"{len(errors)} pose estimates over 5 layouts, mean {np.mean(errors):.3f} mm, max {max(errors):.3f} mm"
    )
    bench.set_boards(-60, 270, 560)
    assert set(vision.detect(vision.render())) == {27}
    with TemporaryDirectory() as tmp:
        snapshot = vision.capture(Path(tmp))
        payload = json.loads((snapshot / "frame.json").read_text())
        np.testing.assert_array_equal(np.asarray(Image.open(snapshot / "rgb.png")), vision.render())
        assert set(payload["detections"]) == {"27"}
        assert set(payload["ground_truth"]["T_camera_tag"]) == {"17", "27"}
        np.testing.assert_allclose(payload["qpos_rad"], bench.arm_qpos)
        np.testing.assert_allclose(payload["qvel_rad_s"], bench.arm_qvel)
        assert payload["joints"] == [bench.model.joint(i).name for i in range(8)]
        for side in SIDES:
            np.testing.assert_allclose(
                payload["ground_truth"]["T_world_tcp"][side], bench.frames()["T_world_tcp"][side]
            )
        np.testing.assert_allclose(payload["camera"]["K"], vision.K)
        np.testing.assert_allclose(payload["ground_truth"]["T_world_camera"], T_wc)
    print("Partial visibility and synchronized PNG/JSON capture passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--previews", action="store_true", help="Refresh example renders in preview/"
    )
    previews = ROOT / "preview" if parser.parse_args().previews else None
    if previews:
        previews.mkdir(exist_ok=True)
    bench = Bench()
    print(f"MuJoCo scene | {bench.model.nmesh} meshes | {bench.model.nu} actuators")
    with Vision(bench) as vision:
        check_badge(bench, vision)
        check_motion(bench, vision, previews)
        check_camera(bench, vision, previews)


if __name__ == "__main__":
    main()
