"""#282: a rail layout's parking pose starts clear of the neighbouring boards' pieces.

Lean B-wood, board 2, Nh5 (f6h5) of the Immortal game: the imaging parking pose the world starts in has the arm's gripper 6.6 mm inside a start piece of the NEIGHBOURING board (row 2, 100 mm from
the base): every path out of that pose starts in collision, so the move died with `home: no collision-free path home->ready`. The world now starts the arm in the nearest pose that is clear by 5 mm.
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
_LAYOUT = ROOT / "hardware" / "simul_rail" / "layout_Bwood_lean.json"
if not _LAYOUT.exists():      # a tracked file: a missing one is a broken or sparse checkout, which must fail loudly (#382), never skip this module
    raise RuntimeError(f"{_LAYOUT} is missing: it is tracked in git, so this checkout is broken or sparse; add hardware/ to your sparse cone")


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


def test_the_parked_arm_starts_clear_of_every_piece_and_the_hop_keeps_it_so(case):
    mo, L = case["mo"], case["L"]
    q0 = mo.q_now().copy()
    assert mo.cl.min_dist(q0) >= 0.005, f"the start pose is {mo.cl.min_dist(q0, detail=True)[0] * 1000:.1f} mm from {mo.cl.min_dist(q0, detail=True)[1]}"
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
