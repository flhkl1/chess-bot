"""#322: every way home from a LOW pose (grasp height, among the pieces) starts straight up (Skills._lift_straight_up, called by go_home).

go_home's direct joint path from the grasp pose swept the open pad sideways through the pawn it had just let go of: with the camera box steering the heading (#235) the e2 pawn was toppled (tilt 99 deg) and the
FIDE 7.4 path paused the retry (`paused_7.4`). Fixed in go_home itself, so every caller is covered: recover after a failed attempt (piece in the jaws, or a failed place), the restore of a displaced piece, a refused retreat, the end of a run.
Run from ik_chess/: python -m pytest tests/test_recover_retreat.py -q   (one world: 1.5 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def test_the_first_move_after_a_failed_attempts_drop_is_vertical_and_the_retry_continues():
    L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k, log=None) for k in range(2)]
    pl = Player(w, mos, "oracle")
    b = chess.Board()
    pl.reset(b)
    state = {"fails": 0, "after_drop": []}
    for mo in mos:
        orig_pick, orig_go = mo.pick, mo._go

        def pick(name, c_xy, _o=orig_pick):
            _o(name, c_xy)
            if state["fails"] < 1:
                state["fails"] += 1
                raise Fail("forced", "scripted failure right after the grasp (piece in the jaws)")

        def go(qs6, defer=False, _m=mo, _o=orig_go):
            if state["fails"] == 1 and not state["after_drop"] and _m.held is None:      # the first path after the drop
                state["after_drop"] = [np.asarray(_m.kin.fk(np.asarray(q, float)[:5])[0], float) for q in qs6]
            return _o(qs6, defer)
        mo.pick, mo._go = pick, go
    r, nre = pl.play_with_retries(b, chess.Move.from_uci("e2e4"), 3)
    pts = np.array(state["after_drop"])
    assert len(pts) > 5, "no path was commanded after the drop"
    rise = pts[:, 2] - pts[0, 2]
    lateral = np.linalg.norm(pts[:, :2] - pts[0, :2], axis=1)
    n30 = int(np.argmax(rise >= 0.030)) if (rise >= 0.030).any() else len(pts) - 1
    assert lateral[: n30 + 1].max() < 0.004, f"the arm moved {1000 * lateral[: n30 + 1].max():.1f} mm sideways while rising 30 mm from the grasp: not a straight retreat up the column"
    assert r.ok and nre == 1 and not pl.paused and pl.n74 == 0, (r.phase, r.why, nre, pl.paused, pl.n74)


def _world():
    L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    return w, mo


def _first_path_of_go_home(mo, released=None):
    paths, queued = [], []
    orig = mo._go

    def go(qs6, defer=False):
        paths.append([np.asarray(mo.kin.fk(np.asarray(q, float)[:5])[0], float) for q in qs6])
        queued.append(len(mo._pq))
        return orig(qs6, defer)
    mo._go = go
    mo.go_home(released=released)
    _first_path_of_go_home.queued = queued
    return np.array(paths[0])


def test_go_home_from_the_grasp_pose_first_goes_straight_up():
    """Any caller: the pawn is grasped, the jaws are opened (a refused or aborted attempt), go_home: the first path is the vertical lift, 30 mm up with under 4 mm sideways."""
    w, mo = _world()
    name = w.piece_for_square("e2")
    mo.pick(name, w.pos(name)[:2].copy())
    mo._open(mo.grasp_plan["g_open"])
    mo.held, mo.rel = None, None
    pts = _first_path_of_go_home(mo, released=name)
    rise = pts[:, 2] - pts[0, 2]
    lateral = np.linalg.norm(pts[:, :2] - pts[0, :2], axis=1)
    n30 = int(np.argmax(rise >= 0.030)) if (rise >= 0.030).any() else len(pts) - 1
    assert rise[n30] >= 0.030 and lateral[: n30 + 1].max() < 0.004, (rise[n30], lateral[: n30 + 1].max())


def test_the_normal_end_of_a_move_is_unchanged_the_queued_retreat_merges_with_the_way_home():
    """After a place the retreat is queued (deferred) and merges with go_home into ONE trajectory: no extra lift, no stop."""
    w, mo = _world()
    name = w.piece_for_square("e2")
    mo.pick(name, w.pos(name)[:2].copy())
    mo.place(w.L.square_xy("e4"), where=("sq", "e4"))
    assert mo._pq, "a retreat is queued after the place"
    n_queued = len(mo._pq)
    _first_path_of_go_home(mo)
    assert _first_path_of_go_home.queued[0] == n_queued, "the first path commanded joined the queued retreat (one trajectory), nothing was flushed or lifted before it"


# ---- the exact rule of the straight-up lift (no simulator): only the piece just let go of is exempt from the margin, only while the arm moves away from it -----------------------------
from ik_chess.motion import PREF_CLEAR, Skills as _Skills  # noqa: E402


class _Rule(_Skills):
    """Skills without a world: `others` / `released` are the per-sample distances (m) the rule reads."""
    densify = staticmethod(lambda qs, step=0.03: qs)

    def __init__(self, others, released, min_clear=0.0006):
        self._others, self._rel, self.min_clear = others, released, min_clear

    def _dist_others(self, q, released):
        return self._others[int(q[0])] if released else min(self._others[int(q[0])], self._rel[int(q[0])])      # with nothing released nothing is exempt: the released piece counts like any other

    def _dist_released(self, q, released):
        return self._rel[int(q[0])]


def _path(n):
    return [np.array([i, 0, 0, 0, 0, 0.3], float) for i in range(n)]


def test_the_released_piece_may_start_inside_the_margin_if_the_arm_moves_away_from_it():
    r = _Rule(others=[0.05] * 5, released=[-0.0007, 0.001, 0.004, 0.008, 0.02])
    assert r._straight_up_ok(_path(5), "w_P_3")


def test_a_retreat_toward_the_released_piece_is_rejected():
    r = _Rule(others=[0.05] * 5, released=[0.004, 0.003, 0.002, 0.001, 0.0004])
    assert not r._straight_up_ok(_path(5), "w_P_3")
    r2 = _Rule(others=[0.05] * 5, released=[-0.0007, 0.001, 0.0005, 0.004, 0.02])          # moves away, then back toward it while still under PREF_CLEAR
    assert not r2._straight_up_ok(_path(5), "w_P_3")


def test_any_other_piece_or_solid_keeps_the_full_margin():
    r = _Rule(others=[0.05, 0.05, 0.0004, 0.05, 0.05], released=[-0.0007, 0.001, 0.004, 0.008, 0.02])          # one sample 0.4 mm from another piece (min_clear 0.6 mm)
    assert not r._straight_up_ok(_path(5), "w_P_3")


def test_nothing_is_exempt_without_a_released_piece_and_after_pref_clear_the_released_piece_is_free():
    r = _Rule(others=[0.05] * 5, released=[-0.0007, 0.001, 0.004, 0.008, 0.02])
    assert not r._straight_up_ok(_path(5), None), "no released piece named: the first sample at -0.7 mm fails the margin like any other"
    far = _Rule(others=[0.05] * 4, released=[0.006, 0.0055, 0.006, 0.0052])          # already past PREF_CLEAR: small dips do not matter
    assert far._straight_up_ok(_path(4), "w_P_3") and 0.006 > PREF_CLEAR
