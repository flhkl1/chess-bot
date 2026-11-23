"""BoardSurface: flat parity with Layout (regression gate for the nov21 team27 board), analytic shapes, fit round-trip."""
import numpy as np
import pytest

from ik_chess.geometry import Layout
from ik_chess.surface import BoardSurface, fit_surface, ridge_surface, rollup_surface

TEAM27 = Layout(square=0.02725, border=0.015, hinge_gap=0.0021, board_thick=0.01352, center=(0.01, 0.2), yaw_deg=3.0)
SQS = [f + r for f in "abcdefgh" for r in "12345678"]


@pytest.mark.parametrize("L", [Layout(), TEAM27, Layout(square=0.057, board_thick=0.02)])
def test_flat_parity_with_layout(L):
    S = BoardSurface.from_layout(L)
    assert S.is_flat
    for sq in SQS:
        assert np.allclose(S.square_xy(sq), L.square_xy(sq), atol=1e-12)
        assert np.isclose(S.square_xyz(sq)[2], L.board_top, atol=1e-12)
        assert np.allclose(S.square_normal(sq), [0, 0, 1])
        assert S.square_sigma_z(sq) == 0.0


def test_ridge_height_and_normal():
    S = ridge_surface(TEAM27, kink_deg=2.0)
    far, near = S.square_xyz("e8"), S.square_xyz("e1")
    assert far[2] > TEAM27.board_top and near[2] > TEAM27.board_top
    assert np.isclose(S.height(np.array(TEAM27.center)), TEAM27.board_top, atol=1e-9)    # the fold line itself
    assert np.isclose(S.square_tilt_deg("e8"), 2.0, atol=0.05)


def test_normal_matches_finite_difference():
    S = rollup_surface(TEAM27, seed=1)
    for sq in ("a1", "d4", "h8", "c6"):
        p, e = S.square_xy(sq), 1e-6
        gx = (S.height(p + [e, 0]) - S.height(p - [e, 0])) / (2 * e)
        gy = (S.height(p + [0, e]) - S.height(p - [0, e])) / (2 * e)
        n = np.array([-gx, -gy, 1.0]); n /= np.linalg.norm(n)
        assert np.allclose(S.square_normal(sq), n, atol=1e-6)


def test_fit_round_trip_and_json():
    T = rollup_surface(TEAM27, seed=2)
    rng = np.random.default_rng(0)
    xy = TEAM27.center + rng.uniform(-0.12, 0.12, (400, 2))
    P = np.c_[xy, T.height(xy)]
    F = fit_surface(BoardSurface.from_layout(TEAM27), P)
    assert np.abs(F.height(xy) - T.height(xy)).max() < 5e-5
    assert F.sigma_z(xy[0]) >= 0
    G = BoardSurface.from_dict(F.to_dict())
    assert G == F and hash(G) == hash(F)


def test_reader_frame_matches_scene_frame():
    from ik_chess.surface import ReaderSurface  # noqa: F401
    S = rollup_surface(TEAM27, seed=3)
    R = S.to_reader_frame()
    for sq in ("a1", "e4", "h8", "d5", "c6"):
        f, r = ord(sq[0]) - 97, int(sq[1]) - 1
        c = np.array([[f + 0.5, r + 0.5]])
        assert np.isclose(R.z(c)[0] * TEAM27.square, S.residual(S.square_xy(sq)), atol=1e-9)
        n = R.normal(c)[0]
        assert np.isclose(np.linalg.norm(n), 1.0) and n[2] > 0.9
        assert np.isclose(abs(n[2]), S.square_normal(sq)[2], atol=1e-9)
    assert np.all(R.z(np.array([[0.5, 0.5], [4.5, 4.5]])) == R.z(np.array([[0.5, 0.5], [4.5, 4.5]])))     # deterministic
    assert BoardSurface.from_layout(TEAM27).to_reader_frame().z(np.array([[3.0, 3.0]]))[0] == 0.0
