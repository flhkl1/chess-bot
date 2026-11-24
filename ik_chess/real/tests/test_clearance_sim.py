"""#232 on the team's stock rig, measured planner-independently on every tick of the executed stream (real/clr_measure.py).

(1) No move is ever worse with the search than without it: overall closest approach not smaller, and no phase falling below min(its plain value, 5 mm). Game 1 O-O is the move where the unchecked
    search made the release 3.91 mm -> 0.74 mm; Ruy O-O and a6 are the other castle / grasp-limited moves.
(2) The search does raise a6 (1.63 mm without it, ra8 in the descent). Never lowers a threshold: the plan must still be ok."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import pytest

ROOT = Path(__file__).resolve().parents[3]
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration")
LINES = {"game1": "Nf3 g6 d4 Bg7 c4 Nf6 Nc3 O-O", "ruy": "e4 e5 Nf3 Nc6 Bb5 a6 Ba4 Nf6 O-O Be7 Re1 b5 Bb3 d6 c3 O-O"}


def _plan(game, san, search):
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
    for t in LINES[game].split():
        mv = b.parse_san(t)
        if t == san and b.turn == chess.BLACK:
            break
        b.push(mv)
    mv = b.parse_san(san)
    plan = s.twin.plan_move(b, mv, s._sim_q.copy(), None)
    assert plan.ok, plan.why
    res, _ = measure(s.twin, plan, b, mv)
    return plan, res


@pytest.mark.parametrize("game,san", [("game1", "O-O"), ("ruy", "O-O"), ("ruy", "a6")])
def test_the_search_never_makes_a_move_worse(game, san):
    p0, r0 = _plan(game, san, False)
    p1, r1 = _plan(game, san, True)
    assert r1["non_min_mm"] >= r0["non_min_mm"] - 0.05, f"{game} {san}: {r0['non_min_mm']:.2f} mm -> {r1['non_min_mm']:.2f} mm"
    for ph, v in r0["non_by_phase"].items():
        assert r1["non_by_phase"].get(ph, 50.0) >= min(v, 5.0) - 0.05, f"{game} {san}: the {ph} phase fell from {v:.2f} to {r1['non_by_phase'].get(ph):.2f} mm"
    assert r1["roll_max_deg"] <= 57.5 and r1["ticks_non_below_0p6"] == 0
    if p1.clearance.get("alternatives"):
        assert p1.clearance["verified"]["kept"] == "searched"


def test_a6_is_planned_further_from_its_neighbours_with_the_search():
    p0, r0 = _plan("ruy", "a6", False)
    p1, r1 = _plan("ruy", "a6", True)
    assert r1["non_min_mm"] > r0["non_min_mm"] + 0.5, f"{r0['non_min_mm']:.2f} mm -> {r1['non_min_mm']:.2f} mm"
    assert not p0.clearance["alternatives"] and p1.clearance["alternatives"], "the search must log what it tried"
