"""Exercise the loaded GKD Heavy game, including its real-time to free-body hand-off."""

import argparse
import csv
from pathlib import Path
import time

import mujoco as mj
import numpy as np

from heavy_game import HeavyGame, Stage, SIGNS
from fusion_build import BUILD


def check_trip(game, output):
    st = game.stairs
    m = game.model
    assert m.nq == 325 and m.nu == 16 and m.neq == 100
    assert m.opt.timestep == 0.00005 and m.nsensor == 3
    assert abs(st.frame[12] - 19.763) < 1e-9
    assert abs(mj.mj_getTotalmass(m) - st.frame[12]) < 1e-8
    assert abs(game.flat.model.body_mass.sum() - st.frame[12]) < 1e-8
    assert "badge" not in {m.body(i).name for i in range(m.nbody)}
    assert "chassis_proxy" not in {m.geom(i).name for i in range(m.ngeom)}
    np.testing.assert_allclose(m.geom("step").pos - m.geom("step").size, [1.5, 0.1, 0], atol=1e-8)
    np.testing.assert_allclose(m.geom("step").pos + m.geom("step").size, [3.5, 1, 0.2])
    for side in ["left", "right"]:
        assert all(m.body(f"belt_{side}_{j}").id > 0 for j in range(48))
    game.request()
    for _ in range(1200):
        game.drive(15)
        if game.active or not game.route:
            break
    assert game.active, game.status
    game.pause()
    assert game.paused and game.future is None
    np.testing.assert_allclose(game.flat.data.qpos[:3], [*game.start, -np.pi / 2], atol=0.00011)
    np.testing.assert_allclose(game.flat.data.qpos[game.flat_q] * SIGNS, game.wheel_phase)
    print("GKD route and hand-off passed at", game.flat.data.time, flush=True)
    # Step synchronously for a deterministic telemetry log independent of GUI rendering speed.
    st.reset()
    t0 = time.perf_counter()
    last = None
    stages = []
    samples = []
    cam = game.data.camera("hik_cs016")
    axle = game.data.body("chassis")
    relative = None
    while st.frame[0] < 20:
        f = st.frame
        st.sync()
        assert np.isfinite(f).all() and f[8] < 0.002 and f[11] == 0
        assert abs(np.linalg.norm(st.sensors[-4:]) - 1) < 1e-6
        local = axle.xmat.reshape(3, 3).T @ (cam.xpos - axle.xpos)
        if relative is None:
            relative = local.copy()
        np.testing.assert_allclose(local, relative, atol=1e-8)
        if last != st.stage:
            last = st.stage
            stages.append(last)
            print(f"{f[0]:8.5f}  {last.name:12}  front {f[4]:.5f}   rear {f[5]:.5f}", flush=True)
        if samples:
            assert np.linalg.norm(st.qpos[:3] - samples[-1][28:31]) < 0.04
        samples.append(f.copy())
        assert st.stage != Stage.FAILED
        if st.done:
            break
        if st.stage == Stage.COMPLETE:
            np.testing.assert_allclose(f[4:6], [0.2762, 0.2762], atol=0.002)
            before = np.r_[st.qpos, st.qvel]
            st.descend()
            np.testing.assert_array_equal(before, np.r_[st.qpos, st.qvel])
        else:
            st.advance(400)
    elapsed = time.perf_counter() - t0
    assert stages == list(Stage)[1:-1], stages
    assert st.done and f[9] and f[10] and not f[11]
    assert abs(st.qvel[0]) < 0.05 and abs(st.qvel[2]) < 0.05
    assert game.data.site("F_right").xpos[0] + 0.0762 < 1.5
    np.testing.assert_allclose(f[4:6], 0.0762, atol=0.002)
    rows = np.array(samples)
    assert np.max(abs(rows[:, 16:20])) > 10 and np.max(abs(rows[:, 24:28])) > 1
    assert abs(f[14] - np.ceil(f[0] / 0.002)) <= 1
    assert np.max(abs(rows[:, 6:8])) > 0.35 and np.min(rows[:, 6:8]) < -0.05
    assert np.ptp(rows[:, 28 + m.nq - 8 : 28 + m.nq], axis=0).max() > 0.005
    force = rows[:, -m.nu :]
    for i in range(8):
        assert np.max(abs(force[:, i])) <= m.actuator_forcerange[i, 1] + 1e-8
    # Check measured effort at the C++ motor interface, including saturation.
    for i, name in enumerate(
        ("front_spin_left", "front_spin_right", "rear_spin_left", "rear_spin_right")
    ):
        np.testing.assert_allclose(
            force[:, m.actuator(name).id],
            np.clip(rows[:, 24 + i] * 0.0762 * SIGNS[i], -3, 3),
            atol=1e-7,
        )
    output.mkdir(exist_ok=True, parents=True)
    np.save(BUILD / "trip.npy", rows)
    with (output / "trip.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "time_s",
                "stage",
                "pitch_rad",
                "roll_rad",
                "front_z_m",
                "rear_z_m",
                "belt_left_mps",
                "belt_right_mps",
                "max_closure_m",
                "rear_first",
                "reverse_supported",
                "rail_hit",
                "mass_kg",
                "landed_s",
                "pid_ticks",
                "belt_contact_n",
            ]
            + [
                f"{unit}_{wheel}"
                for unit in ["target_rad_s", "feedback_mps", "effort_N"]
                for wheel in ["FL", "FR", "RL", "RR"]
            ]
            + ["x_m", "y_m", "z_m"]
        )
        for row in rows:
            writer.writerow([row[0], Stage(row[1]).name, *row[2:31]])
    print(
        f"{elapsed:.1f} s wall for {f[0]:.5f} s physics, "
        f"{f[14]:.0f} GKD ticks, closure {1000*f[8]:.4f} mm"
    )
    game.latest = st.frame.copy()
    game.receive()
    assert not game.active and not game.paused
    np.testing.assert_allclose(game.data.qpos[:2], st.qpos[:2], atol=1e-7)
    np.testing.assert_allclose(
        game.data.qpos[game.wheel_q], st.qpos[game.wheel_q] + game.wheel_phase
    )
    np.testing.assert_allclose(game.data.qpos[2:7], st.qpos[2:7], atol=1e-8)
    game.request()
    assert game.route, "Can repeat the trial from the landing point"
    game.pause()
    x = game.flat.data.qpos[0]
    game.flat.input("S")
    game.drive(300)
    assert game.flat.data.qpos[0] < x - 0.35
    game.reset()
    np.testing.assert_allclose(st.qpos, st.initial[28 : 28 + m.nq])
    print("Manual driving resumed from landing. Reset passed.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(__file__).parent / "preview" / "game")
    args = parser.parse_args()
    game = HeavyGame()
    try:
        check_trip(game, args.output)
    finally:
        game.close()
