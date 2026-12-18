"""#299: the low carry falls back to the normal carry when the executor refuses its path.

The low carry is chosen on the plan (tie rule), but the executor's torque guard can still refuse the SMOOTHED path of the merged lift-and-slide (the smoother cuts a corner next to a neighbour:
test_twin [shift_mm2], '...executed (smoothed) path is 2.7 mm from a piece where the waypoint path had 5.2 mm: refused', 3 % into the path). The refusal comes before the first tick, so nothing has
moved: the piece is carried the normal way instead, and the decision is recorded.

Real simulator, long arm, e2-e4 (a clear path: the low carry is the default). The first carry flush is made to raise the guard's Fail('torque'); without the fallback the move fails.
Run from ik_chess/: python -m pytest tests/test_low_carry_torque_fallback.py -q   (builds a world: 1.5 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import chess

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))


def test_a_refused_low_carry_is_carried_normally_instead(monkeypatch):
    from ik_chess import motion
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Fail, Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    assert motion.CARRY_CORRIDOR and motion.CARRY_SLIDE, "the low carry is the default"
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    zs = []
    for m in mos:
        m.srv.hooks.append(lambda s, m=m: zs.append(float(m.kin.fk(s.q()[:5])[0][2] - w.L.board_top)) if m.held is not None else None)
    import numpy as np
    state = {"refused": 0}
    real_flush = Skills.flush
    real_plan = Skills._carry_plan

    def carry_plan(self, target_xy):
        if state["refused"] and "q_at_fallback" not in state:          # the first carry plan after the refusal: the fallback's
            state["q_at_fallback"], state["t_at_fallback"] = w.d.qpos.copy(), float(w.d.time)
        return real_plan(self, target_xy)
    monkeypatch.setattr(Skills, "_carry_plan", carry_plan)

    def flush(self):
        if not state["refused"] and self.held is not None and self._kind == "carry" and getattr(self, "carry_kept_low", False) and self._pq:
            state["refused"] += 1
            state["q_at_refusal"], state["t_at_refusal"] = w.d.qpos.copy(), float(w.d.time)
            self._pq, self._pc = [], []
            raise Fail("torque", "executed (smoothed) path is 2.7 mm from a piece/clock/tray where the waypoint path had 5.2 mm: refused (scripted)")
        return real_flush(self)
    monkeypatch.setattr(Skills, "flush", flush)
    pl = Player(w, mos, "oracle")
    b = chess.Board()
    pl.reset(b)
    r = pl.play(b, chess.Move.from_uci("e2e4"))
    assert state["refused"] == 1, "the low carry was never chosen: the test does not exercise the fallback"
    assert r.ok, (r.phase, r.why)
    decisions = [d for m in mos for d in getattr(m, "carry_decisions", [])]
    assert any(d.get("reason") == "torque refused the low carry" for d in decisions), decisions
    assert [d["ticks_before_refusal"] for d in decisions if d.get("reason") == "torque refused the low carry"] == [0], decisions
    # the fallback starts from the state the refusal left: the simulator did not move and nothing was restored or reset (#88: never re-run from the start)
    assert np.array_equal(state["q_at_fallback"], state["q_at_refusal"]) and state["t_at_fallback"] == state["t_at_refusal"], "the world changed between the refusal and the fallback"
    assert 1000 * max(zs) > 90.0, f"the fallback carried the piece only {1000 * max(zs):.0f} mm high: not the normal carry"
