"""#373: the put-down re-plan of #338 runs on the simulator Player path (the one the sim games and the rail runs use), not only in the real-rig Twin, and both use ONE implementation.

Real simulator, long arm, e2-e4 from the start: the first put-down is forced 5 mm off (the released pawn is shifted in the world, once, while no heading is excluded), and play_with_retries must play the
move again with another heading and end within the tolerance. Before #373 the Player played it once and reported the 5 mm.
Run from ik_chess/: python -m pytest tests/test_player_placement_retry.py -q   (builds a world: 1.5 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "real"))


def test_the_twin_and_the_player_share_one_implementation():
    from ik_chess import placement, player
    from real import twin
    assert twin.replan_for_placement is placement.replan_for_placement
    assert "replan_for_placement" in open(player.__file__).read().split("def play_placed")[1].split("def play_with_retries")[0]
    assert twin.PLACE_TOL_MM == placement.PLACE_TOL_MM and twin.PLACE_TRIES == placement.PLACE_TRIES


def test_a_forced_5_mm_put_down_is_replanned_on_the_player_path():
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.placement import PLACE_TOL_MM
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    calls = []
    real_place = Skills.place

    def forced(self, target_xy, *a, **k):
        r = real_place(self, target_xy, *a, **k)
        calls.append(tuple(self.avoid_place_yaws))
        if not self.avoid_place_yaws:                          # the first attempt only: no heading excluded yet
            name = self._placed
            adr = w.qadr[name]
            w.d.qpos[adr] += 0.005                             # 5 mm along x, then let it rest
            import mujoco
            mujoco.mj_forward(w.m, w.d)
            for _ in range(int(0.3 / w.srv.dt)):
                w.srv.tick(w.srv.q_cmd)
        return r
    Skills.place = forced
    try:
        pl = Player(w, mos, "oracle")
        b = chess.Board()
        pl.reset(b)
        r, _ = pl.play_with_retries(b, chess.Move.from_uci("e2e4"), placement_replan_predictive=True)
    finally:
        Skills.place = real_place
    assert len(calls) >= 2 and calls[0] == () and calls[1] != (), calls
    assert r.ok and r.err_mm <= PLACE_TOL_MM, (r.err_mm, calls)
    assert len(r.place_tries) >= 2 and r.place_tries[0]["err_mm"] > PLACE_TOL_MM, r.place_tries
