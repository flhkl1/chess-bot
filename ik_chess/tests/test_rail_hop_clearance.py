"""#282: the carriage hop never parks the arm inside a piece of the next board.

Lean B-wood, board 2, Nh5 (f6h5) of the Immortal game: the carriage hops +75 mm so the pan axis is abreast of f6 with the arm held still (parked). At that stop the parked arm's wrist is -6 mm
inside a start piece of the NEIGHBOURING board (row 2, 100 mm from the base): every path out of that pose starts in collision, so the move died with `home: no collision-free path home->ready`.
The hop must check the arm (and the held piece) at the target stop and along the way, and take the nearest stop that is clear.
Run from ik_chess/: python -m pytest tests/test_rail_hop_clearance.py -q   (builds the 8-board world: 1.5 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import json
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]
pytestmark = pytest.mark.skipif(not (ROOT / "hardware" / "simul_rail" / "layout_Bwood_lean.json").exists(), reason="needs the lean B-wood layout")


@pytest.fixture()
def case():
    import games
    import rail_bwood
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    from real.wrist_housing import housing_geoms
    setup = json.loads((ROOT / "calib/ik_real.json").read_text())["setup"]
    WG = housing_geoms(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])
    J = json.loads((ROOT / "hardware/simul_rail/layout_Bwood_lean.json").read_text())
    fen, uci, san = games.position("immortal", 13)
    L, bd = rail_bwood.build(J, 2, None)
    b = chess.Board(fen)
    L = L.with_(robot_white=(bool(b.turn),), yaw_deg=(180.0 if bd["row"] == 1 else 0.0) + (180.0 if b.turn else 0.0), wrist_geoms=WG)
    Skills.RAIL_V, Skills.RAIL_A = 0.07, 0.4
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    w.setup(b)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    return dict(w=w, mo=mo, b=b, uci=uci, L=L, Player=Player)


def test_after_the_hop_the_parked_arm_is_clear_of_every_piece(case):
    mo, L = case["mo"], case["L"]
    q0 = mo.q_now().copy()
    assert mo.cl.min_dist(q0) > mo.min_clear, "the start pose itself is clear"
    mo.rail_to(L.square_xy("f6"))
    d, who = mo.cl.min_dist(mo.q_now(), None, None, detail=True)
    assert d >= mo.min_clear, f"parked arm {d * 1000:.2f} mm from {who} after the hop (carriage {mo.kin.rail_x:+.3f} m)"


def test_the_move_plans_and_never_reports_home_to_ready(case):
    w, b = case["w"], case["b"]
    from ik_chess.motion import Skills
    mo = Skills(w, 0, log=None)
    mo.at_home = True
    pl = case["Player"](w, mo, "oracle")
    pl.reset(b)
    r = pl.play(b, chess.Move.from_uci(case["uci"]))
    assert "home->ready" not in str(r.why), r.why
    assert r.ok, f"{r.phase}: {r.why}"
