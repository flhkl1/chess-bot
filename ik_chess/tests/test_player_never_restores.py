"""#88 / #374 follow-up: `Player.play_with_retries` with its DEFAULT arguments never restores or resets the simulator, even when a put-down misses by more than the 3 mm re-plan tolerance.

The put-down re-plan of #373 restores a checkpoint and replays the move (`Player.play_placed`): a prediction, not executed play, which a real arm cannot do. play_with_retries called it unconditionally from
#374 on, so a game whose put-down missed by more than 3 mm teleported the world back (#88). No gated move happened to miss. This test FORCES the miss (the released pawn is shifted 5 mm once, in the world) and
asserts that nothing restores or resets and that the 5 mm is reported as it happened.

Real simulator, long arm, e2-e4. Run from ik_chess/: python -m pytest tests/test_player_never_restores.py -q   (builds a world: 1.5 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import chess
import mujoco
import pytest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))


def _world():
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    return w, mos, Player(w, mos, "oracle")


def test_a_forced_5_mm_put_down_miss_is_reported_not_replayed_by_default(monkeypatch):
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    w, mos, pl = _world()
    puts = []
    real_place = Skills.place

    def forced(self, target_xy, *a, **k):
        r = real_place(self, target_xy, *a, **k)
        puts.append(tuple(self.avoid_place_yaws))
        w.d.qpos[w.qadr[self._placed]] += 0.005                 # the released pawn ends 5 mm off, every time
        mujoco.mj_forward(w.m, w.d)
        for _ in range(int(0.3 / w.srv.dt)):
            w.srv.tick(w.srv.q_cmd)
        return r
    monkeypatch.setattr(Skills, "place", forced)
    restores, resets = [], []

    def no_restore(self, c):
        restores.append(1)
        raise AssertionError("Player.restore during a game (#88)")

    def no_reset(*a, **k):
        resets.append(1)
        raise AssertionError("simulator state reset during a game (#88)")
    monkeypatch.setattr(Player, "restore", no_restore)
    monkeypatch.setattr(mujoco, "mj_resetData", no_reset)
    b = chess.Board()
    pl.reset(b)
    r, _ = pl.play_with_retries(b, chess.Move.from_uci("e2e4"))
    assert not restores and not resets, (restores, resets)
    assert puts == [()], f"the put-down was played more than once: {puts}"
    assert r.err_mm > 3.0, f"the miss was not reported as it happened: {r.err_mm} mm"
