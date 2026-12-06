"""#432: a MuJoCo arena / stack overflow must never kill the run. (1) The world at soft jaw pads (mu 0.15) built with 398 contacts and MuJoCo's automatic arena aborted with
`mj_stackAlloc: out of memory ... ncon = 398` (job 10317): the arena is now sized explicitly (scene.ARENA_BYTES). (2) If MuJoCo ever aborts a step anyway, the move must come back as a FAILED
MoveResult (phase "sim_overflow", with the contact count), not as a process-killing exception.
Run from ik_chess/: python -m pytest tests/test_sim_overflow.py -q   (about 1 GB per world)"""
import sys
from pathlib import Path

import chess
import mujoco
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import Case  # noqa: E402
from simtest import runner as R  # noqa: E402
import test_matrix_smoke as T  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def test_the_world_builds_at_soft_jaw_pads_without_a_stack_overflow(monkeypatch):
    """The exact cell of job 10317 (long arm, 57 mm warAdmiral, g1f3, seed 11, jaw mu 0.15): the build itself raised mujoco.FatalError on main."""
    monkeypatch.setenv("IK_JAW_MU", "0.15")
    monkeypatch.setenv("IK_WRIST_HW", "1")
    arm, board, pset, near_gap, riser = T.CELLS["long-b57-warAdmiral"]
    sq, border, hinge, thick = T.BOARDS[board]
    fen, uci = T.MOVES["knight_f3"]
    case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=False))
    w, mo, pl, b = R.build(case)
    assert w.d.ncon >= 0                                                  # the build completed (scatter settled with every piece and both arms)


def test_the_scene_asks_mujoco_for_an_explicit_arena():
    from ik_chess import scene
    w = SimWorld(layout_for(0.040, "extended", two_robots=True), seed=1, arm="extended")
    assert w.m.narena == scene.ARENA_BYTES, w.m.narena            # the arena MuJoCo was given, not its automatic estimate


def test_a_mujoco_fatal_error_during_a_move_is_a_failed_move_not_a_crash(monkeypatch):
    L = layout_for(0.057, "long", two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.0)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=3))
    b = chess.Board()
    pl.reset(b)
    real_step, n = mujoco.mj_step, [0]

    def flaky(m, d, *a, **k):
        n[0] += 1
        if n[0] > 300:
            raise mujoco.FatalError("mj_stackAlloc: out of memory, stack overflow at mju_sqrMatTDSparseNumeric, line 919\n max = 289560, available = 112312, requested = 120192\n nefc = 1878, ncon = 398")
        return real_step(m, d, *a, **k)
    monkeypatch.setattr(mujoco, "mj_step", flaky)
    res = pl.play(b, chess.Move.from_uci("e2e4"), clock=False)
    assert not res.ok
    assert res.phase == "sim_overflow", (res.phase, res.why)
    assert "ncon" in res.why and "arena" in res.why, res.why
