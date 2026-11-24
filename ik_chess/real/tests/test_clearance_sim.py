"""#232 on the team's stock rig: the clearance search raises the closest approach of real Ruy Lopez moves, measured planner-independently on every tick of the executed stream (real/clr_measure.py).

BEFORE (search off, this planner): a6 1.63 mm (ra8, descent), b5 3.50 mm (Pa2, place), Nf6 1.60 mm (Pe4, retreat). Never lowers a threshold: the plan must still be ok."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import pytest

ROOT = Path(__file__).resolve().parents[3]
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration")
BEFORE = "e4 e5 Nf3 Nc6 Bb5".split()            # then Black plays a6


def _plan(search):
    from real.boardlayout import load_model
    from real.clr_measure import measure
    from real.config import Config
    from real.session import DRY, Session
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
    s.twin.mo.clear_search = search
    b = chess.Board()
    for san in BEFORE:
        b.push_san(san)
    mv = b.parse_san("a6")
    plan = s.twin.plan_move(b, mv, s._sim_q.copy(), None)
    assert plan.ok, plan.why
    res, _ = measure(s.twin, plan, b, mv)
    return plan, res


def test_a6_is_planned_further_from_its_neighbours_with_the_search():
    p0, r0 = _plan(False)
    p1, r1 = _plan(True)
    assert not p0.clearance["alternatives"] and p1.clearance["alternatives"], "the search must log what it tried"
    assert r1["non_min_mm"] > r0["non_min_mm"] + 0.5, f"{r0['non_min_mm']:.2f} mm -> {r1['non_min_mm']:.2f} mm"
    assert r1["roll_max_deg"] <= 57.5 and r1["ticks_non_below_0p6"] == 0
    alt = p1.clearance["alternatives"][0]
    assert alt["nb_mm"] >= alt["tried"][0]["nb_mm"], "the plain plan is only replaced by a better one"
