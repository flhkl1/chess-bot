"""#362: after the release the retreat must not drag the pawn it just put down. Board 0 of the FINAL B-wood layout (55 mm stand-in board, 15 mm toward the rail), a6 -> a8 at dy -20 mm (the far reach where
the old retreat dragged the pawn 9.9 mm; the planner then lowered the commanded TCP 20 mm below the retreat's first waypoint, out of the queued retreat and back through the place pose).
The pawn is released, the arm is HELD for 1 s with the queued retreat suppressed, then go_home runs the retreat: the pawn must not move more than 1 mm during it, for the grasp tilts the planner can choose (0, +-15 deg).
Run from ik_chess/: python -m pytest tests/test_retreat_keeps_released_piece.py -q   (builds the 8-board world: 1 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import json
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]
_LAYOUT = ROOT / "hardware" / "simul_rail" / "layout_Bwood_lean.json"
if not _LAYOUT.exists():      # a tracked file: a missing one is a broken or sparse checkout, which must fail loudly (#382), never skip this module
    raise RuntimeError(f"{_LAYOUT} is missing: it is tracked in git, so this checkout is broken or sparse; add hardware/ to your sparse cone")
MAX_MOVE_MM = 1.0


def _final(J):
    for b in J["boards"]:
        if (b["row"], b["index"]) == (1, 0):
            b.update(square_mm=55, y_far=round(b["y_near"] - (8 * 55 + 2 * b["border_mm"]), 1), x_left=b["centre_x"] - 245, x_right=b["centre_x"] + 245)
        if (b["row"], b["index"]) == (2, 0):
            b.update(y_near=round(b["y_near"] - 15, 1), y_far=round(b["y_far"] - 15, 1))
    return J


@pytest.mark.parametrize("tilt", [None, 15.0, -15.0])
def test_the_retreat_does_not_drag_the_released_pawn(tilt):
    import rail_bwood
    from ik_chess.motion import Skills
    from ik_chess.world import SimWorld
    J = _final(json.loads((ROOT / "hardware/simul_rail/layout_Bwood_lean.json").read_text()))
    L, bd = rail_bwood.build(J, 0, None)
    x, y, th = L.robots[0]
    L = L.with_(robots=((x, y + (-0.020 if bd["row"] == 1 else 0.020), th),))
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    b = chess.Board(None)
    b.set_piece_at(chess.parse_square("a8"), chess.Piece(chess.PAWN, chess.WHITE))
    w.setup(b)
    w.reset_arms()
    w.set_rail(0, -0.170)
    mo = Skills(w, 0, log=None)
    mo.station_dx = -0.170
    mo.clear_search = True
    if tilt is not None:
        mo.tilts = (tilt,)
    name = next(n for n, v in w.where.items() if v == ("sq", "a8"))
    mo.pick(name, np.asarray(w.pos(name)[:2], float))
    mo.place(np.asarray(L.square_xy("a6"), float), where=("sq", "a6"))
    mo.go_home()
    mo.srv.wait(0.5)
    mo.pick(name, np.asarray(w.pos(name)[:2], float))
    mo.place(np.asarray(L.square_xy("a8"), float), where=("sq", "a8"))       # the retreat is queued (deferred)
    mo.srv.wait(1.0)                                                          # the arm is held, the retreat suppressed
    before = np.array(w.pos(name), float)
    mo.go_home()                                                              # the retreat runs now
    mo.srv.wait(0.3)
    moved = float(np.linalg.norm(np.array(w.pos(name), float)[:2] - before[:2]) * 1000)
    assert moved <= MAX_MOVE_MM, f"the retreat moved the released pawn {moved:.2f} mm (tilt {tilt})"
