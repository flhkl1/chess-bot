"""EXECUTED four-corner hop gate for the fixed-station layout (#345, PR #315). A claim that "the arm reaches the whole B-wood board from the station (dx -170 mm)" is valid only if this passes:
for each corner, in a NEW world (no carried state), a pawn on the corner is picked, placed 2 ranks inward, checked (after the arm has gone home) upright and within 5 mm (the bound tests/test_rail_planner.py uses), re-picked and
put back on the corner (upright, within 5 mm), with go_home after each hop as Player does. The kinematic heat maps and the planner's acceptance were too optimistic at the far corners (#345),
so this runs the servo dynamics and contacts.
The corners that currently fail are STRICT xfails naming #345 (a feature that is not fixed yet: they must flip to pass when the layout or planner is fixed, and then the xfail is removed).
Run from ik_chess/ through dibs: python -m pytest tests/test_station_corner_hops.py -q   (a world is about 0.7 GB; each case takes 1-4 minutes)."""
import copy
import gc
import importlib.util as u
from pathlib import Path

import chess
import numpy as np
import pytest

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))          # rail_bwood imports simul_layouts from scripts/ (#357)
SP = u.spec_from_file_location("reach_bwood", Path(__file__).resolve().parents[1] / "scripts" / "reach_bwood.py")
RB = u.module_from_spec(SP)
SP.loader.exec_module(RB)
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

DX = -0.170
ERR_MAX_MM, TILT_MAX_DEG = 5.0, 3.0
END8 = ("a1", "b1", "g1", "h1", "a8", "b8", "g8", "h8")


def inward(sq):
    return sq[0] + str(int(sq[1]) + 2 if int(sq[1]) <= 4 else int(sq[1]) - 2)          # 2 ranks toward the board middle
# board index -> corners known to fail from the station at dx -170 (executed, #345); filled from the executed sweeps, never to be loosened to make a case pass
KNOWN_FAIL = {0: ("a8",), 4: ("h8",)}          # probes 7158 / 7163 (commit 1ecd289b): board 0 a8 (652 mm from the pan axis) and board 4 h8 (628 mm) are refused UNREACHABLE_FROM_STATION; every other corner clean


def _hop(w, L, mo, name, to):
    mo.gh_bump = 0.0; mo.focus = None; mo._kind = "move"; mo.est_xy = None; mo._placed = None; mo._reach = {}          # what Motion.__init__ gives: each move starts clean (#330/#344: a pick leaves gh_bump at the bump it used)
    mo.pick(name, np.asarray(w.pos(name)[:2], float))
    mo.place(np.asarray(L.square_xy(to), float), where=("sq", to))
    mo.srv.wait(0.5)
    err = float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(to))) * 1000)
    tilt = float(w.tilt_deg(name))
    mo.go_home()
    return err, tilt, float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(to))) * 1000), float(w.tilt_deg(name))


def run_corner(bi, corner, dy_mm=0.0, final=False):
    """dy_mm > 0: the board's playing area moves AWAY from the rail, < 0 toward it (the arm and rail stay). final: the user's layout (55 mm board in row 1 #0, row 2 #0 trimmed 15 mm)."""
    J = copy.deepcopy(RB.J)
    if final:
        RB.apply_final(J)          # on a COPY: the module's layout stays the as-built one for the other tests
    L, bd = RB.rb.build(J, bi)
    if dy_mm:
        x, y, th = L.robots[0]
        L = L.with_(robots=((x, y + (dy_mm if bd["row"] == 1 else -dy_mm) / 1000.0, th),))
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    try:
        b = chess.Board(None)
        b.set_piece_at(chess.parse_square(corner), chess.Piece(chess.PAWN, chess.WHITE))
        w.setup(b); w.reset_arms(); w.set_rail(0, DX)
        mo = Skills(w, 0, log=None)
        mo.station_dx = DX
        mo.clear_search = True
        name = next(n for n, v in w.where.items() if v == ("sq", corner))
        out = []
        for to in (inward(corner), corner):
            try:
                out.append((to,) + _hop(w, L, mo, name, to))
            except Fail as e:
                out.append((to, "FAIL", e.phase, str(e)[:160]))
                break
        return out
    finally:
        del w
        gc.collect()


def clean(rec):
    return len(rec) == 5 and rec[3] < ERR_MAX_MM and rec[4] < TILT_MAX_DEG          # the resting state after go_home (the tilt before it is the pawn leaning on the open jaw, transient)


def _params():
    ps = []
    for bi in (0, 4):
        for c in ("a1", "h1", "h8", "a8"):
            marks = [pytest.mark.xfail(strict=True, reason=f"#345: far corner {c} of board {bi} is not clean from the station at dx -170 mm, dy 0")] if c in KNOWN_FAIL.get(bi, ()) else []
            ps.append(pytest.param(bi, c, id=f"board{bi}-{c}", marks=marks))
    return ps


@pytest.mark.parametrize("bi,corner", _params())
def test_corner_hop_out_and_back_is_upright_and_within_5_mm(bi, corner):
    recs = run_corner(bi, corner)
    assert len(recs) == 2 and all(clean(r) for r in recs), recs


# ---- the dy -15 layout (#345 window): the 8 end squares of ranks 1 and 8 on boards 0 (the 55 mm stand-in) and 4, the board 15 mm toward the rail. XFAIL_DY15 lists squares that are really unfixed.
XFAIL_DY15 = {}


def _params_dy15():
    return [pytest.param(bi, c, id=f"board{bi}-{c}", marks=([pytest.mark.xfail(strict=True, reason=f"#345: {c} of board {bi} is not clean at dy -15")] if c in XFAIL_DY15.get(bi, ()) else []))
            for bi in (0, 4) for c in END8]


@pytest.mark.parametrize("bi,corner", _params_dy15())
def test_end_squares_at_dy_minus_15_are_upright_and_within_5_mm(bi, corner):
    recs = run_corner(bi, corner, dy_mm=-15.0, final=(bi == 0))
    assert len(recs) == 2 and all(clean(r) for r in recs), recs


# ---- sag feed-forward (IK_SAG_FF, #617 / #616): at the bottom of a grasp descent the tool tip must stand where the plan puts it.
def _grasp_tip_error_mm(corner):
    """Corner pawn, board 0 at dy -15: plan the grasp descent, drive the servo down it, settle 1 s, -> mm between the simulated tool tip and FK of the planned pose."""
    J = copy.deepcopy(RB.J)
    RB.apply_final(J)
    L, bd = RB.rb.build(J, 0)
    x, y, th = L.robots[0]
    L = L.with_(robots=((x, y - 0.015, th),))
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    try:
        b = chess.Board(None)
        b.set_piece_at(chess.parse_square(corner), chess.Piece(chess.PAWN, chess.WHITE))
        w.setup(b); w.reset_arms(); w.set_rail(0, DX)
        mo = Skills(w, 0, log=None)
        mo.station_dx = DX
        name = next(n for n, v in w.where.items() if v == ("sq", corner))
        plan = mo.plan_descent(name, np.asarray(L.square_xy(corner), float), mo.ready_pose()[:5], mo.z_top)
        assert plan is not None and not plan.get("blocked"), f"no grasp descent for {corner}"
        for q in (plan["qs"][0], plan["qs"][-1]):
            mo.srv.move(np.append(q, plan["g_open"]), speed=0.5)
        mo.srv.wait(1.0)
        tcp = np.array(w.d.site_xpos[mo.rb["site"]])
        return float(np.linalg.norm(tcp - np.asarray(mo.kin.fk(np.asarray(mo.srv.q_cmd)[:5])[0])) * 1000)
    finally:
        del w
        gc.collect()


@pytest.mark.parametrize("corner", ["a1", "b1", "e4", "a8", "h8"])
def test_sag_feed_forward_puts_the_tool_tip_on_the_planned_grasp_pose(corner, monkeypatch):
    """Measured 2026-12-15 (before): the simulated tip stood 2.5-8 mm off the planned grasp pose (a1 4.6, b1 3.8, e4 3.5, a8 8.0, h8 6.5 mm); the pawn then sat lower in the hand and the release flung it (corner hops a1/b1, #617)."""
    monkeypatch.delenv("IK_SAG_FF", raising=False)
    assert _grasp_tip_error_mm(corner) < 1.0


def test_sag_feed_forward_switch_off_restores_the_old_sag(monkeypatch):
    monkeypatch.setenv("IK_SAG_FF", "0")
    assert _grasp_tip_error_mm("a8") > 3.0          # the same pose without the feed-forward: the old, measured sag
