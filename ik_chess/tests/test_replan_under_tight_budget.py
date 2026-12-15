"""#373/#307: a tight clearance-search evaluation budget must never cut the put-down re-plan of #338 short.

Real simulator. The clearance search is forced on for every plan (PREF_CLEAR raised above any clearance) and its work budget forced down to one evaluation, so every variant of every search stops at once
(`clear_alts` records "work budget ... used"). The first put-down is then forced 5 mm off (the released pawn is shifted in the world, once, while no heading is excluded). The re-plan must still try another
heading, play the move again and end within PLACE_TOL_MM. A change that lets the budget end the plain plan of a re-plan (or the whole re-plan) fails here: the plain plan of an attempt runs with no budget,
the budget only ends the variants that improve it.

Two paths: the simulator Player (`play_with_retries` -> `play_placed`) and the real-rig Twin (`plan_move` -> `_retry_for_placement`, needs the calibration files).
Run from ik_chess/: python -m pytest tests/test_replan_under_tight_budget.py -q   (builds worlds: 1.5 GB each, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "real"))
sys.path.insert(0, str(ROOT / "src"))


@pytest.fixture()
def tight_budget_and_forced_search(monkeypatch):
    from ik_chess import motion
    monkeypatch.setattr(motion, "CLEAR_SEARCH_MAX_EVALS", 1)          # the work budget of ONE clearance search: spent by its first evaluation
    monkeypatch.setattr(motion, "PREF_CLEAR", 10.0)                    # every plan "keeps less than PREF_CLEAR": the clearance search (and its budget) runs on every grasp and put-down
    return motion


def _force_first_put_down_off(monkeypatch, w, skills_cls, mm=5.0):
    """After the first put-down of the move (no heading excluded yet) shift the released piece `mm` along x in the world and let it rest. Returns the list of the exclusions seen at each put-down."""
    import mujoco
    calls = []
    real_place = skills_cls.place

    def forced(self, target_xy, *a, **k):
        r = real_place(self, target_xy, *a, **k)
        calls.append(tuple(self.avoid_place_yaws))
        if not self.avoid_place_yaws:
            w.d.qpos[w.qadr[self._placed]] += mm / 1000.0
            mujoco.mj_forward(w.m, w.d)
            for _ in range(int(0.3 / w.srv.dt)):
                w.srv.tick(w.srv.q_cmd)
        return r
    monkeypatch.setattr(skills_cls, "place", forced)
    return calls


def test_player_path_the_replan_survives_a_tight_budget(tight_budget_and_forced_search, monkeypatch):
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.placement import PLACE_TOL_MM
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    calls = _force_first_put_down_off(monkeypatch, w, Skills)
    pl = Player(w, mos, "oracle")
    b = chess.Board()
    pl.reset(b)
    r, _ = pl.play_with_retries(b, chess.Move.from_uci("e2e4"), placement_replan_predictive=True)
    stopped = [a for m in mos for a in m.clear_alts if any("work budget" in str(t.get("why", "")) for t in a["tried"])]
    assert stopped, "the tight budget never ended a clearance search: the test does not exercise the budget"
    assert len(calls) >= 2 and calls[0] == () and calls[1] != (), calls
    assert r.ok and r.err_mm <= PLACE_TOL_MM, (r.err_mm, calls)
    assert len(r.place_tries) >= 2 and r.place_tries[0]["err_mm"] > PLACE_TOL_MM, r.place_tries


needs_cal = pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration")


@needs_cal
def test_twin_path_the_replan_survives_a_tight_budget(tight_budget_and_forced_search, monkeypatch):
    from ik_chess.motion import Skills
    from ik_chess.placement import PLACE_TOL_MM
    from real.boardlayout import load_model
    from real.config import Config
    from real.session import DRY, Session
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
    calls = _force_first_put_down_off(monkeypatch, s.twin.w, Skills)
    b = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")
    plan = s.twin.plan_move(b, chess.Move.from_uci("e7e5"), s._sim_q.copy(), None)
    assert plan.ok, plan.why
    tries = (plan.clearance or {}).get("placement_tries")
    assert tries and len(tries) >= 2 and tries[0]["err_mm"] > PLACE_TOL_MM, (tries, calls)
    assert any(c != () for c in calls), calls          # the Twin plans each attempt twice (searched and plain, #232): the re-plan is a later call, with a heading excluded
    assert plan.result.err_mm <= PLACE_TOL_MM, plan.result.err_mm
