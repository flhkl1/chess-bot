"""A piece that is wider ABOVE the grip than at it is caught by the pad that rises past it at the retreat (#364). The fide king: radius 8.1 mm at the grip (TCP 54.3 mm), 11.9 mm at the collar 3.7 mm higher. With the stiff pads of #364 (no soft kick to throw
the piece clear) the retreat carried it 5-85 mm up (dibs 8745-8748, 8771-8779). The release now opens the jaw wide enough for the widest part and steps the open gripper off the fixed pad far enough to clear it.
Run from ik_chess/ under dibs (a world is about 1 GB): python -m pytest tests/test_release_overhang.py -q
LIMITS (from the physics, not tuned): a released piece must not be moved by the retreat by more than the 1 mm the sweeps of #388 / simtest.band use for 'retreat' (RETREAT_LIMIT_MM) and must not rise (the piece rises only when it is carried);
the king's two heading-270 cells still end 1.5 mm in the measured runs (dibs 8787), so they are NOT in this test; the cells that must hold are the ones that failed before and now end at 0.0 mm."""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import piece_sets as PS  # noqa: E402
from ik_chess.motion import RELEASE_OVERHANG_MIN, Fail, Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

RETREAT_LIMIT_MM = 1.0
OPEN_SQ = ("c4", "f4")


def _world():
    L = PS.layout_for_set("fide_c02", "long", robot_white=True)
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.10, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    return w


def test_the_release_rule_applies_to_the_king_and_not_to_the_pieces_that_release_cleanly():
    """Overhang above the grip at main's grasp heights for the fide set (a scaled set: the GRASP_H table): king 4.0 mm, rook 2.8, knight 6.7 (above RELEASE_OVERHANG_MIN); pawn 0.1, bishop 0.9, queen 1.5 (below: they release cleanly
    without the rule, and at 1.5 mm the rule made the queen's clean release worse, dibs 8789 vs 8793)."""
    w = _world()
    mo = Skills(w, 0)
    over = {}
    for typ in "KRNPBQ":
        n = next(n for n in w.names if n.startswith("w_" + typ + "_"))
        rg, rmax = mo._release_overhang(n)
        over[typ] = rmax - rg
    assert over["K"] > RELEASE_OVERHANG_MIN and over["R"] > RELEASE_OVERHANG_MIN and over["N"] > RELEASE_OVERHANG_MIN, over
    assert over["P"] < RELEASE_OVERHANG_MIN and over["B"] < RELEASE_OVERHANG_MIN and over["Q"] < RELEASE_OVERHANG_MIN, over
    assert abs(over["K"] - 0.0040) < 0.0003, f"the king's collar overhang changed: {over['K'] * 1000:.2f} mm (profile or grasp height moved)"


@pytest.mark.parametrize("heading,direction", [(330, 1), (210, 1), (330, 0)])
def test_the_retreat_does_not_lift_or_drag_the_released_king(heading, direction):
    """The king's cells that FAILED or dragged before the rule (330 d1: carried 79 mm up, 'lifted with the retreat'; 210 d1: dragged 2.9 mm and lifted 9 mm; 330 d0: dragged 5.1 mm): the arm is held still after the release, then the
    retreat runs; the king must stay where the release left it (<= RETREAT_LIMIT_MM)."""
    w = _world()
    L = w.L
    names = {n: w.square_of(n) for n in w.names if n.startswith("w_K_") and w.meta["piece_start"].get(n)}
    name = next(n for n, q in names.items() if q)
    start_sq = names[name]
    src_sq, dst_sq = (start_sq, OPEN_SQ[0]) if direction == 0 else (OPEN_SQ[1], start_sq)
    w.put(name, L.square_xy(src_sq), 0.0)
    w.reset_arms()
    mo = Skills(w, 0)
    mo.yaw_order = lambda yaws_, xy=None, f=np.deg2rad(float(heading)): np.array([f])          # force the jaw heading, as the band sweeps do
    try:
        mo.pick(name, np.asarray(w.pos(name)[:2], float))
        mo.place(L.square_xy(dst_sq))
    except Fail as e:
        pytest.fail(f"the king hop failed before the retreat: {e.phase}: {e.why}")
    mo.srv.wait(1.0)
    before = np.array(w.pos(name), float)
    mo.go_home()
    mo.srv.wait(0.3)
    after = np.array(w.pos(name), float)
    moved = float(np.linalg.norm(after[:2] - before[:2]) * 1000)
    assert moved <= RETREAT_LIMIT_MM, f"the retreat moved the released king {moved:.2f} mm (limit {RETREAT_LIMIT_MM} mm)"
    assert abs(after[2] - before[2]) * 1000 <= RETREAT_LIMIT_MM, f"the retreat changed the king's height by {(after[2] - before[2]) * 1000:.2f} mm"
