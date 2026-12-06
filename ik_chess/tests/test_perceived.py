"""cb-rix3: the planner plans with what it PERCEIVES about the pieces, not with the physics' true poses.

Before this, motion.Clearance and Motion.obstacles read every neighbour's true pose (w.d.qpos / w.pos): the simulated planner was an oracle for neighbour clearance, and the 'assume the
squares' centres' planner (today's real runner) could not even be simulated. world.perceived = {piece: (x, y, sigma_m)} is the planner's belief; None keeps the old oracle behaviour."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.boardscan import NoiseScan, Percept, ScanPolicy  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Clearance, Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.fixture(scope="module")
def world():
    import chess
    from ik_chess.player import Player
    L = layout_for(0.057, "long", border=0.025, piece_set="fide_c02")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.10)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    pl = Player(w, [mo], "wrist")
    pl.reset(chess.Board())
    return w, mo, pl


def _gripper_over(w, mo, name, dx=0.0):
    """Joint angles that put the gripper at the piece's mid height, `dx` m beside it (IK from a board-side seed)."""
    p = w.pos(name).copy()
    tgt = np.array([p[0] + dx, p[1], w.L.board_top + 0.04])
    q, pe, te, ye = w.kin.solve(tgt, 0.0, 0.0, mo.ready_pose()[:5])
    assert pe < 2e-3, f"cannot reach {name}: {pe}"
    return np.append(q, 0.3)


def _reachable_pawn(w, mo):
    for n in sorted(x for x in w.names if x.split("_")[1] == "P" and w.where[x][0] == "sq"):
        p = w.pos(n)
        q, pe, te, ye = w.kin.solve(np.array([p[0], p[1], w.L.board_top + 0.04]), 0.0, 0.0, mo.ready_pose()[:5])
        if pe < 2e-3:
            return n, np.append(q, 0.3)
    raise AssertionError("no pawn the arm can reach")


def test_oracle_is_the_default(world):
    w, mo, _ = world
    assert w.perceived is None
    n = w.names[0]
    assert np.allclose(mo.perc_xy(n), w.pos(n)[:2]) and mo.perc_sigma(n) == 0.0


@pytest.mark.xfail(strict=True, raises=AssertionError, reason="#532: with the default wrist camera (#235) the pawn is no longer the nearest obstacle at this pose (clearance -6.2 mm to something else)")
def test_clearance_follows_the_perceived_position(world):
    """The same arm pose, the same physics: moving the BELIEF of the nearest piece away raises the planner's clearance; narrowing it with a sigma lowers it."""
    w, mo, _ = world
    n, q = _reachable_pawn(w, mo)
    clr = Clearance(w, 0)
    try:
        d_true = clr.min_dist(q)
        p = w.pos(n)[:2]
        w.perceived = {n: (p[0] + 0.03, p[1], 0.0)}                    # believed 30 mm away
        d_far = clr.min_dist(q)
        w.perceived = {n: (p[0], p[1], 0.0)}                           # believed exactly where it is
        d_same = clr.min_dist(q)
        w.perceived = {n: (p[0], p[1], 0.004)}                         # same place, 4 mm sigma (k = 2: 8 mm closer)
        d_sig = clr.min_dist(q)
        d_guard = clr.min_dist(q, inflate=False)                       # the executor's contact guard: best estimate only
    finally:
        w.perceived = None
    assert d_same == pytest.approx(d_true, abs=1e-6), "believing the true position must not change the clearance"
    assert d_far > d_true + 0.005, f"a piece believed 30 mm away must look clearer: {d_far} vs {d_true}"
    assert d_sig == pytest.approx(d_same - 0.008, abs=1e-3), f"k x sigma must narrow the clearance: {d_sig} vs {d_same}"
    assert d_guard == pytest.approx(d_same, abs=1e-6), "the contact guard must not carry the planning margin (a start pose k x sigma from a piece is not a contact)"


def test_obstacles_keep_their_tuple_and_use_the_belief(world):
    """carry.py / _corridor_ladder read obstacles() as (name, xy, r, h): same shape, believed xy, radius widened by k x sigma."""
    w, mo, _ = world
    n = next(x for x in w.names if w.where[x][0] == "sq")
    try:
        w.perceived = {n: (0.1, 0.2, 0.003)}
        w.perceived_k = 2.0
        row = [o for o in mo.obstacles() if o[0] == n][0]
        r0, h0 = mo.piece_dims(n)
    finally:
        w.perceived = None
    assert len(row) == 4 and np.allclose(row[1], [0.1, 0.2]) and row[2] == pytest.approx(r0 + 0.006) and row[3] == h0


def test_noise_scan_matches_the_measured_scan_error(world):
    """The scan error the evaluation draws is the measured one: median ~2.0 mm, p95 ~4.5 mm (issue #112); every estimate is a drop-in for ScanPolicy.select."""
    w, _, _ = world
    errs = []
    for seed in range(40):
        est = NoiseScan(w, seed=seed).scan()
        for sq, e in est.items():
            if sq.startswith("_") or e["letter"] == "N":
                continue
            true = (w.pos(e["name"])[:2] - w.L.square_xy(sq)) * 1000.0
            errs.append(np.hypot(e["dx_mm"] - true[0], e["dy_mm"] - true[1]))
    med, p95 = np.median(errs), np.percentile(errs, 95)
    assert 1.7 < med < 2.4 and 3.8 < p95 < 5.0, (med, p95)
    est = NoiseScan(w, seed=1).scan()
    pol = ScanPolicy(square_mm=57.0)
    for sq, e in pol.select(est):
        assert e["magnitude_mm"] > pol.thresh_mm and e["letter"] != "N"


def test_percept_modes(world):
    w, mo, pl = world
    try:
        Percept("centres").refresh(pl)
        n = next(x for x in w.names if w.where[x][0] == "sq")
        assert np.allclose(mo.perc_xy(n), w.L.square_xy(w.where[n][1])) and mo.perc_sigma(n) == 0.0
        Percept("scan", NoiseScan(w, seed=2)).refresh(pl)
        assert np.linalg.norm(mo.perc_xy(n) - w.pos(n)[:2]) < 0.02 and mo.perc_sigma(n) > 0.0
        with pytest.raises(ValueError):
            Percept("scan")
    finally:
        w.perceived = None


def test_a_jadoube_first_policy_checks_at_the_first_own_turn():
    """cb-rix3, smoke finding: the j'adoube-first planner never acted in the one-move rank-8 cases because ScanPolicy.due returned None at ply 0, so its 0/4 was 'no j'adoube happened', not a result."""
    assert ScanPolicy(every_n_plies=1).due(0, None) is None                          # a fresh set-up: unchanged default
    pol = ScanPolicy(every_n_plies=1, check_first_turn=True)
    assert pol.due(0, None) == "first_turn" and pol.due(1, None) == "periodic"
