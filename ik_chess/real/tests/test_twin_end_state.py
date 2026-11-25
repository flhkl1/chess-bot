"""After Twin.plan_move the twin's world must be in the state at the END of the plan (the moved piece on its target square), whichever way the plan was chosen.

#250's never-worse check replans the move without the clearance search and measures both plans on the executed stream; the measurement puts every piece back where it stood before the move (`Twin._begin`), so after a
move whose search had alternatives (or whose plan failed) the twin world showed the move NOT done: `twin.w`, `player.sq2name` (camera_mock reads it) and any test that looks at the moved piece were wrong, and a
forced-heading sweep of the e7e5 rig read 'plan ok but the pawn never left e7' (a false verify hole: plan.ok was right). The test forces the search to run (PREF_CLEAR raised) on e7-e5 of the stock rig.
Run from ik_chess/: python -m pytest real/tests/test_twin_end_state.py -q   (one twin: 1 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import pytest

ROOT = Path(__file__).resolve().parents[3]
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration")


def test_the_twin_world_shows_the_move_done_after_a_plan_whose_search_had_alternatives(monkeypatch):
    from ik_chess import motion
    monkeypatch.setattr(motion, "PREF_CLEAR", 0.05)          # every grasp and put-down is then "under the target": the clearance search always runs and has alternatives (what Ruy a6 does in the 22-move replays)
    from real.boardlayout import load_model
    from real.config import Config
    from real.session import DRY, Session
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
    b = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")
    mv = chess.Move.from_uci("e7e5")
    plan = s.twin.plan_move(b, mv, s._sim_q.copy(), None)
    assert plan.ok, plan.why
    assert plan.clearance["alternatives"] or plan.clearance.get("rejected_alternatives"), "the test needs a plan whose clearance search had alternatives"
    w = s.twin.w
    occ = w.truth_squares()
    assert occ.get("e5") is not None and occ.get("e7") is None, f"the twin world still shows the pawn on e7: e5 {occ.get('e5')}, e7 {occ.get('e7')}"
    assert s.twin.player.sq2name.get("e5") == occ["e5"]
