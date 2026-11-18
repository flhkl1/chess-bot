"""board_geometry: exact recovery without noise, single-view fallback, corner-cycle resolution, JSON round trip, rigid_fit."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / "src" / "robot")]
import board_geometry as G  # noqa: E402
import board_geometry_sim as S  # noqa: E402


@pytest.mark.parametrize("sq", [30.9, 45.0, 50.0, 57.0])
def test_noise_free_exact(sq):
    from run_geometry_mc import rig
    rng = np.random.default_rng(1)
    ov, dg = rig(sq)
    p = S.random_board(rng, sq, spread=(30, 20), thick=15.0)
    r = S.evaluate(p, [ov, dg], [ov, dg], rng, 0.0, z_prior=10.0)
    assert r["corner_err"].max() < 0.02 and abs(r["sq_err"]) < 0.005 and abs(r["z_err"]) < 0.02
    r1 = S.evaluate(p, [dg], [dg], rng, 0.0, z_prior=15.0)  # single view, right plane
    assert r1["corner_err"].max() < 0.02 and r1["model"].method == "single_view"
    # wrong plane height shifts a single-view fit, but not the two-view one
    r2 = S.evaluate(p, [ov], [ov], rng, 0.0, z_prior=20.0)
    assert r2["corner_err"].max() > 1.0


def test_resolve_corner_cycle():
    from run_geometry_mc import rig
    rng = np.random.default_rng(2)
    ov, dg = rig(45.0)
    p = S.random_board(rng, 45.0, spread=(10, 10), thick=15.0)
    X = G.corners_from_params(p)
    uv_o, uv_d = ov.project(X), dg.project(X)
    shifts, margin = G.resolve_corner_order([(ov, uv_o), (dg, np.roll(uv_d, 2, axis=0))])
    assert shifts[1] == 2 and margin[1] > 5


def test_json_and_square_centers(tmp_path):
    from run_geometry_mc import rig
    ov, dg = rig(30.9)
    p = np.array([116, 238, 15, np.radians(20), 0, 0, 8 * 30.9])
    m = G.fit_board([(ov, ov.project(G.corners_from_params(p))), (dg, dg.project(G.corners_from_params(p)))])
    m.save(tmp_path / "b.json")
    m2 = G.load_board_model(tmp_path / "b.json")
    c = m2.square_center("a1")
    assert np.allclose(c, G.corners_from_params(p)[0] + .5 * 30.9 * (np.array(m2.files_dir) + np.array(m2.ranks_dir)), atol=0.05)
    assert np.allclose(m2.square_center("h8"), 0.5 * (m2.square_center("a1") + m2.square_center("h8")) * 2 - m2.square_center("a1"))
    assert abs(m2.square_center("e4", z_above=10)[2] - m2.square_center("e4")[2] - 10) < 1e-6
    assert abs(np.degrees(p[3]) - m2.yaw_deg) < 0.01


def test_rigid_fit_and_pnp():
    rng = np.random.default_rng(0)
    A = rng.uniform(-100, 100, (6, 3))
    R = G._rot(0.4, 0, 0)
    B = A @ R.T + [10, 20, 5]
    T = G.rigid_fit(A, B)
    assert np.allclose(T[:3, :3], R, atol=1e-9) and np.allclose(T[:3, 3], [10, 20, 5], atol=1e-6)
    cam = S.overhead_cam()
    P = np.c_[rng.uniform(0, 230, 12), rng.uniform(120, 320, 12), np.zeros(12)]
    T2, rms = G.camera_pose_from_points(cam.K, cam.dist, P, cam.project(P))
    assert rms < 0.05 and np.allclose(T2, cam.T_rc, atol=1e-2)
