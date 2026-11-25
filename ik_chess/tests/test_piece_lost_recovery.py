"""PIECE_LOST correction (user decision 2026-11-24: "if it's wrong, it should correct for it"): a pawn that slips out of the jaws in transit is looked for where it fell, re-grasped from its measured
pose and the move finished; when it cannot be re-grasped the move is REPORTED (Fail 'lost'), not continued. IK_PIECE_LOST=log only warns; 0 is off. Long arm, polyhaven_staunton, flat board, d2d4
(passes without a fault: tests/test_surface_executed.py). The fault is injected by teleporting the pawn out of the jaws mid-lift. Run from ik_chess/ under dibs (a world is about 1.5 GB)."""
import gc
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

L0 = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
UCI = "d2d4"
XF309 = pytest.mark.xfail(strict=True, reason="#321 (needs #309): the jaw angle cannot tell a held neck-grip pawn from an empty gripper (measured -0.174 vs -0.175 rad), so the monitor never fires; recovery needs the shared GripWatch/piece_lost predicate (actuator force / Present_Load)")


def _rig(monkeypatch, mode, inject=True, fail_regrasp=False, seed=4):
    monkeypatch.setenv("IK_PIECE_LOST", mode)
    w = SimWorld(L0, seed=seed, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    logs = []
    mos = [Skills(w, k, log=lambda *a: logs.append(" ".join(str(x) for x in a))) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    pl.touch, pl.handled = {}, set()
    name = pl.sq2name[UCI[:2]]
    mo = mos[1]
    state = {"done": False}

    def drop(srv):
        if state["done"] or mo.held != name:
            return
        tcp = srv.d.site_xpos[mo.rb["site"]]
        if tcp[2] > L0.board_top + 0.075:                      # lifted clear of the board: let go of the pawn
            state["done"] = True
            w.put(name, tcp[:2] + np.array([0.010, 0.0]), 0.0)
    if inject:
        mo.srv.hooks.append(drop)
    if fail_regrasp:
        orig = mo._pick_once

        def failing(n, c_xy):
            if state["done"]:
                raise Fail("plan_grasp", "forced: the fallen piece cannot be reached")
            return orig(n, c_xy)
        mo._pick_once = failing
    return w, mo, pl, b, name, logs, state


def test_no_fault_no_alarm(monkeypatch):
    w, mo, pl, b, name, logs, state = _rig(monkeypatch, "correct", inject=False)
    r = pl.play(b, chess.Move.from_uci(UCI))
    assert r.ok, (r.phase, r.why)
    assert mo.piece_lost_events == [] and not any("PIECE_LOST" in l for l in logs), [l for l in logs if "PIECE_LOST" in l]
    del w, mo, pl; gc.collect()


@XF309
def test_a_pawn_lost_in_transit_is_found_re_grasped_and_the_move_finished(monkeypatch):
    w, mo, pl, b, name, logs, state = _rig(monkeypatch, "correct")
    r = pl.play(b, chess.Move.from_uci(UCI))
    assert state["done"], "the fault was never injected"
    assert any("PIECE_LOST (" in l for l in logs) and any("PIECE_LOST correction 1/2" in l for l in logs) and any("re-grasped" in l for l in logs), [l for l in logs if "PIECE_LOST" in l]
    assert r.ok, (r.phase, r.why)
    assert float(np.linalg.norm(w.pos(name)[:2] - L0.square_xy(UCI[2:]))) * 1000 < 5.0 and w.tilt_deg(name) < 5.0
    assert mo.held is None
    del w, mo, pl; gc.collect()


@XF309
def test_a_piece_that_cannot_be_re_grasped_is_reported_not_continued(monkeypatch):
    w, mo, pl, b, name, logs, state = _rig(monkeypatch, "correct", fail_regrasp=True)
    r = pl.play(b, chess.Move.from_uci(UCI))
    assert state["done"]
    assert not r.ok and "lost" in (str(r.phase) + str(r.why)), (r.ok, r.phase, r.why)
    assert any("PIECE_LOST correction failed" in l for l in logs), [l for l in logs if "PIECE_LOST" in l]
    assert mo.held is None                                          # nothing is left in the jaws
    assert float(np.linalg.norm(w.pos(name)[:2] - L0.square_xy(UCI[2:]))) * 1000 > 20.0, "the move must not be faked as done"
    del w, mo, pl; gc.collect()


@XF309
def test_log_mode_only_warns(monkeypatch):
    w, mo, pl, b, name, logs, state = _rig(monkeypatch, "log")
    try:
        pl.play(b, chess.Move.from_uci(UCI))
    except Exception:
        pass
    assert state["done"]
    assert mo.piece_lost_events and any("motion unchanged" in l for l in logs)
    assert not any("PIECE_LOST correction" in l for l in logs)
    del w, mo, pl; gc.collect()
