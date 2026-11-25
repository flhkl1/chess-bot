"""#322: after a failed attempt the arm lets go and leaves the piece straight back UP the grasp column before it goes home.

go_home's direct joint path from the grasp pose swept the open pad sideways through the pawn it had just let go of: with the camera box steering the heading (#235) the e2 pawn was toppled (tilt 99 deg) and the
FIDE 7.4 path paused the retry (`paused_7.4`). The column is the one path out of a grasp known to be collision-free (put_down uses it too).
Run from ik_chess/: python -m pytest tests/test_recover_retreat.py -q   (one world: 1.5 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def test_the_first_move_after_a_failed_attempts_drop_is_vertical_and_the_retry_continues():
    L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k, log=None) for k in range(2)]
    pl = Player(w, mos, "oracle")
    b = chess.Board()
    pl.reset(b)
    state = {"fails": 0, "after_drop": []}
    for mo in mos:
        orig_pick, orig_go = mo.pick, mo._go

        def pick(name, c_xy, _o=orig_pick):
            _o(name, c_xy)
            if state["fails"] < 1:
                state["fails"] += 1
                raise Fail("forced", "scripted failure right after the grasp (piece in the jaws)")

        def go(qs6, defer=False, _m=mo, _o=orig_go):
            if state["fails"] == 1 and not state["after_drop"] and _m.held is None:      # the first path after the drop
                state["after_drop"] = [np.asarray(_m.kin.fk(np.asarray(q, float)[:5])[0], float) for q in qs6]
            return _o(qs6, defer)
        mo.pick, mo._go = pick, go
    r, nre = pl.play_with_retries(b, chess.Move.from_uci("e2e4"), 3)
    pts = np.array(state["after_drop"])
    assert len(pts) > 5, "no path was commanded after the drop"
    rise = pts[:, 2] - pts[0, 2]
    lateral = np.linalg.norm(pts[:, :2] - pts[0, :2], axis=1)
    n30 = int(np.argmax(rise >= 0.030)) if (rise >= 0.030).any() else len(pts) - 1
    assert lateral[: n30 + 1].max() < 0.004, f"the arm moved {1000 * lateral[: n30 + 1].max():.1f} mm sideways while rising 30 mm from the grasp: not a straight retreat up the column"
    assert r.ok and nre == 1 and not pl.paused and pl.n74 == 0, (r.phase, r.why, nre, pl.paused, pl.n74)
