"""After Twin.plan_move the twin's world must be in the state at the END of the plan (the moved piece on its target square), whichever way the plan was chosen.

#250's never-worse check replans the move without the clearance search and measures both plans on the executed stream; the measurement puts every piece back where it stood before the move (`Twin._begin`), so after a
move whose search had alternatives (or whose plan failed) the twin world showed the move NOT done: `twin.w`, `player.sq2name` (camera_mock reads it) and any test that looks at the moved piece were wrong, and a
forced-heading sweep of the e7e5 rig read 'plan ok but the pawn never left e7' (a false verify hole: plan.ok was right). Ruy Lopez a6 on the stock rig is a move whose search has alternatives.
Run from ik_chess/: python -m pytest real/tests/test_twin_end_state.py -q   (one twin: 1 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import pytest

ROOT = Path(__file__).resolve().parents[3]
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration")


def test_the_twin_world_shows_the_move_done_after_a_plan_whose_search_had_alternatives():
    from real.boardlayout import load_model
    from real.config import Config
    from real.session import DRY, Session
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
    b = chess.Board()
    for san in "e4 e5 Nf3 Nc6 Bb5".split():
        b.push_san(san)
    mv = b.parse_san("a6")
    plan = s.twin.plan_move(b, mv, s._sim_q.copy(), None)
    assert plan.ok, plan.why
    assert plan.clearance["alternatives"], "the test needs a move whose clearance search had alternatives (Ruy a6 did on the 22-move replays)"
    w = s.twin.w
    occ = w.truth_squares()
    assert occ.get("a6") is not None and occ.get("a7") is None, f"the twin world still shows the pawn on a7: a6 {occ.get('a6')}, a7 {occ.get('a7')}"
    assert s.twin.player.sq2name.get("a6") == occ["a6"]
