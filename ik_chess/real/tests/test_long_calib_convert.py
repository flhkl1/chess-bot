"""Offline converters for the long follower's first session (#407). SYNTHETIC traces of the dataset format only: nothing here is real data, and no output of these tests may be used on the arm."""
import json
from pathlib import Path

import numpy as np
import pytest

from real import paths

pytest.importorskip("arm", reason="Kripner's repo (third_party/vla-chess) not available")
from real import long_calib_convert as C  # noqa: E402
from real.driver import Units  # noqa: E402
from real.tests.test_units_long import _long, _stock  # noqa: E402

ARM_RAISE_MM = 5.5
ARM = C.ARM


@pytest.fixture(scope="module")
def kin():
    return C._kin()


def _synthetic_board_base(centre_xy_robot=(10.0, 328.0), yaw_deg=0.0, sq=57.0, z_kin=-5.0):
    """A board_base.json in the format of long_probe.board_from_corners (kin frame, mm), built from a board whose a1 is at the robot's left-near corner (white robot: rank 1 nearest)."""
    # robot frame (x right, y forward) -> kin frame (x forward, y left): kin = (y_r, -x_r)
    f_r = np.array([np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))])       # files a->h in the robot frame
    r_r = np.array([-f_r[1], f_r[0]])
    c_r = np.array(centre_xy_robot, float)
    a1_r = c_r - 4 * sq * f_r - 4 * sq * r_r
    to_k = lambda v: np.array([v[1], -v[0]])      # noqa: E731
    o = np.array([*to_k(a1_r), z_kin])
    ex = np.array([*to_k(f_r), 0.0])
    ey = np.array([*to_k(r_r), 0.0])
    return dict(origin_mm=o.tolist(), ex=ex.tolist(), ey=ey.tolist(), ez=[0.0, 0.0, 1.0], sq_mm=sq, size_mm=[8 * sq, 8 * sq], residual_mm=0.0), c_r


def test_kin_to_robot_matches_the_runners_own_twin():
    """The frame mapping the converters rely on, against ik_chess/real's Twin.tcp_of (the frame the planner and the safety layer use)."""
    from real.config import Config
    from real.tests.test_boardlayout import make_model
    from real.twin import Twin
    kin = C._kin()
    cfg = Config(arm="ext:140,150", clock=False, robot_color="white", workspace_xy_m=(-0.35, 0.35, 0.0, 0.70))
    tw = Twin(cfg, make_model("white", cx=0, cy=328, yaw_files=0.0, sq=57.0, z=12.0))
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = np.array([rng.uniform(-.5, .5), rng.uniform(-.5, .5), rng.uniform(.3, 1.4), rng.uniform(-1, 1), 0.0])
        assert np.abs(tw.tcp_of(q) - C.kin_to_robot(kin.fk(q), tw.L.arm_raise)).max() < 1e-6


def test_board_model_from_touch_puts_every_square_where_the_synthetic_board_is():
    bb, c_r = _synthetic_board_base(yaw_deg=3.0)
    m = C.board_model_from_touch(bb, ARM_RAISE_MM)
    from board_geometry import load_board_model
    bm = load_board_model(m)
    assert np.allclose(bm.center_mm[:2], c_r, atol=1e-6)
    assert abs(bm.square_mm - 57.0) < 1e-9 and abs(bm.yaw_deg - 3.0) < 1e-6
    f = np.array([np.cos(np.radians(3.0)), np.sin(np.radians(3.0))])
    r = np.array([-f[1], f[0]])
    for sq_name, (i, j) in {"a1": (0, 0), "e4": (4, 3), "h8": (7, 7), "a8": (0, 7)}.items():
        want = c_r + (i - 3.5) * 57.0 * f + (j - 3.5) * 57.0 * r
        assert np.allclose(bm.square_center(sq_name)[:2], want, atol=1e-6), sq_name
    from real.boardlayout import check_orientation, layout_from_board_model
    check_orientation(bm, "white")                       # rank 1 nearest the arm: a white robot
    with pytest.raises(ValueError):
        check_orientation(bm, "black")
    L = layout_from_board_model(bm, "white", {}, "ext:140,150")
    assert np.allclose(L.square_xy("e4") * 1000, bm.square_center("e4")[:2], atol=0.1)


def test_mirrored_corner_order_is_refused():
    bb, _ = _synthetic_board_base()
    bb = dict(bb, ey=[-v for v in bb["ey"]])
    with pytest.raises(ValueError, match="mirrored"):
        C.board_model_from_touch(bb, ARM_RAISE_MM)


def _synthetic_poses(kin, units_true, n=9, seed=1):
    """n held poses spread over the workspace (follower degrees) and the tip positions the TRUE arm (with the true residual) puts them at."""
    rng = np.random.default_rng(seed)
    base = Units(_long(), _stock())
    S, T = [], []
    for _ in range(n):
        q = np.array([rng.uniform(-0.35, 0.35), rng.uniform(-0.6, 0.1), rng.uniform(0.7, 1.5), rng.uniform(-0.6, 0.6), 0.0, 0.3])
        s = [base.to_lerobot(q)[f"{m}.pos"] for m in ARM]
        S.append(s)
        T.append(C.kin_to_robot(kin.fk(C.model_q(units_true, s)), ARM_RAISE_MM / 1000.0) * 1000.0)
    return np.array(S), np.array(T)


def test_residual_fit_recovers_a_known_offset_from_noise_free_poses(kin):
    true = {"shoulder_lift": 3.0, "elbow_flex": -2.0, "wrist_flex": 2.5}
    S, T = _synthetic_poses(kin, Units(_long(), _stock(), true))
    f = C.fit_residual(S, T, _long(), ARM_RAISE_MM, arm=kin)
    got = f["joint_residual_deg"]
    assert all(abs(got[k] - v) < 0.1 for k, v in true.items()), got
    assert f["rms_after_mm"] < 0.5 and f["rms_before_mm"] > 5


def test_residual_fit_with_half_millimetre_noise_stays_within_a_degree_and_loo_is_small(kin):
    true = {"shoulder_lift": -2.0, "elbow_flex": 1.5, "wrist_flex": -1.0}
    S, T = _synthetic_poses(kin, Units(_long(), _stock(), true), n=10, seed=2)
    T = T + np.random.default_rng(5).normal(0, 0.5, T.shape)
    f = C.fit_residual(S, T, _long(), ARM_RAISE_MM, arm=kin)
    assert all(abs(f["joint_residual_deg"][k] - v) < 1.0 for k, v in true.items()), f
    assert max(f["loo_mm"]) < 5.0, f["loo_mm"]


def test_targets_from_spec_uses_the_board_surface_plus_the_hover_height():
    bb, c_r = _synthetic_board_base()
    m = C.board_model_from_touch(bb, ARM_RAISE_MM)
    stills = {"stills": [dict(episode=1, still=k, state_deg=[0.0, 1.0, 2.0, 3.0, 4.0, 0.0]) for k in range(5)]}
    spec = {f"1:{k}": dict(square=sq, height_mm=20) for k, sq in enumerate(["a1", "h1", "h8", "a8", "e4"])}
    S, T = C.targets_from_spec(spec, stills, m)
    assert S.shape == (5, 5) and np.allclose(T[:, 2], m["top_surface_z_mm"] + 20)
    from board_geometry import load_board_model
    assert np.allclose(T[4, :2], load_board_model(m).square_center("e4")[:2], atol=1e-6)
    with pytest.raises(SystemExit):
        C.targets_from_spec({"1:0": dict(square="e4")}, stills, m)         # fewer than 4 poses
