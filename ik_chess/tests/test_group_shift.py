"""#450: the perception error shared by a group of pieces (boardscan.camera_shift_mm, GroupShiftScan) and the study's carry repair."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))
from ik_chess.boardscan import GroupShiftScan, NoiseScan, camera_shift_mm  # noqa: E402

R_DOWN = np.array([[1.0, 0, 0], [0, 1, 0], [0, 0, 1]])        # camera looking straight down: x right, y up, looks along -z
EYE = np.array([0.1, 0.25, 0.8])
PTS = np.array([[0.0, 0.2], [0.1, 0.25], [0.25, 0.4]])


def test_no_pose_error_no_shift():
    assert np.allclose(camera_shift_mm(R_DOWN, EYE, np.zeros(3), np.zeros(3), PTS, 0.0), 0.0, atol=1e-9)


def test_translation_error_is_common_to_every_piece():
    s = camera_shift_mm(R_DOWN, EYE, np.zeros(3), np.array([0.002, -0.003, 0.0]), PTS, 0.0)
    assert np.allclose(s, [[2.0, -3.0]] * 3, atol=1e-6), s


def test_rotation_error_scales_with_range_and_is_nearly_common_to_neighbours():
    dr = np.radians([0.0, 0.3, 0.0])                        # 0.3 deg about y
    s = camera_shift_mm(R_DOWN, EYE, dr, np.zeros(3), PTS, 0.0)
    assert 3.5 < np.linalg.norm(s[1]) < 5.0, s              # about 0.8 m x 0.0052 rad = 4.2 mm
    near = camera_shift_mm(R_DOWN, EYE, dr, np.zeros(3), np.array([[0.1, 0.25], [0.1 + 0.057, 0.25]]), 0.0)
    assert np.linalg.norm(near[0] - near[1]) < 0.15 * np.linalg.norm(near[0]), "neighbours one square apart must share the shift"


@pytest.fixture(scope="module")
def world():
    import chess
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    L = layout_for(0.057, "long", border=0.025, piece_set="fide_c02")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.10)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    pl = Player(w, [mo], "wrist")
    pl.reset(chess.Board())
    return w


def test_literal_group_shift_moves_every_piece_by_the_same_vector(world):
    w = world
    base = NoiseScan(w, seed=1, scale_mm=1e-4, knight_mm=1e-4).scan()
    est = GroupShiftScan(w, seed=1, shift_mm=(-2.5, 8.7), scale_mm=1e-4, knight_mm=1e-4).scan()
    n = 0
    for sq, e in est.items():
        if sq.startswith("_"):
            continue
        assert e["dx_mm"] - base[sq]["dx_mm"] == pytest.approx(-2.5, abs=0.01) and e["dy_mm"] - base[sq]["dy_mm"] == pytest.approx(8.7, abs=0.01)
        n += 1
    assert n >= 30


def test_group_restricts_the_shift(world):
    w = world
    sqs = [sq for sq in NoiseScan(w, seed=1).scan() if not sq.startswith("_")][:3]
    names = {k for k, v in w.where.items() if v[0] == "sq" and v[1] in sqs}
    s = GroupShiftScan(w, seed=1, shift_mm=(5.0, 0.0), group=sqs)
    s.scan()
    assert set(s.last_shift_mm) == names


@pytest.mark.xfail(strict=True, raises=AssertionError, reason="#526: spread 2.37 mm vs the 0.5 x mean = 2.30 mm limit since the #235 re-land (36ab9e9a); the limit is not relaxed")
def test_camera_driven_shift_is_persistent_and_common(world):
    w = world
    s = GroupShiftScan(w, seed=5, cam="fixed_typical", scale_mm=1e-4, knight_mm=1e-4)
    s.scan()
    a = np.array(list(s.last_shift_mm.values()))
    s.scan()
    b = np.array(list(s.last_shift_mm.values()))
    assert np.allclose(a, b), "the camera's pose error is drawn once: every scan carries the same shift"
    assert np.linalg.norm(a - a.mean(0), axis=1).max() < 0.5 * max(np.linalg.norm(a.mean(0)), 1.0), "pieces share the shift (spread across the board is small against the mean)"


def test_carry_repair_removes_the_common_shift(world):
    from group_shift_study import beliefs
    w = world
    rng = np.random.default_rng(0)
    scan = GroupShiftScan(w, seed=1, shift_mm=(-2.5, 8.7), scale_mm=1e-4, knight_mm=1e-4)
    names = [n for n in w.names if w.where[n][0] == "sq"]
    target, other = names[0], names[5]
    plain, _ = beliefs(w, scan, rng, False, target, look_sigma_mm=0.0)
    carried, delta = beliefs(w, scan, rng, True, target, look_sigma_mm=0.0)
    err = lambda per: np.linalg.norm((np.array(per[other][:2]) - w.pos(other)[:2]) * 1000)  # noqa: E731
    assert err(plain) == pytest.approx(np.hypot(2.5, 8.7), abs=0.05) and err(carried) < 0.05
    assert np.allclose(delta * 1000, [2.5, -8.7], atol=0.05)     # the look says: the belief was off by (-2.5, +8.7), so correct by the opposite
