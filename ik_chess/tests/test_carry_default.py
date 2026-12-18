"""#109: with the corridor carry and the slide ON (IK_CARRY_CORRIDOR=1 / IK_CARRY_SLIDE=1) the carry height follows the pieces actually on the carried piece's corridor, for BOTH the long and the stock arm.

  * a clear corridor: the piece glides a few mm above the board (e2-e4 from the start position never rises to the transport height);
  * a king on the corridor: the piece is lifted above it;
  * the defaults are still OFF: the scorecard shows the 5 mm neighbour gate violated by the low carry in some cells (PR #299), and no gate is loosened for it.
Run from ik_chess/: python -m pytest tests/test_carry_default.py -q   (builds worlds: 1.5 GB each, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import chess
import numpy as np
import pytest

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "real"))
sys.path.insert(0, str(ROOT / "src"))

GLIDE_MM = 60.0          # TCP above the board while the piece is held on a clear corridor: pawn grip height (28-36 mm) + the 5 mm glide + the entry height of the descent column, never the 110+ mm transport height
KING_MM = 63.0           # polyhaven_staunton king (absolute size, #146)


@pytest.fixture(autouse=True)
def _low_carry_on():
    """The tests below exercise the low carry: switch the module flags on for each test and restore them."""
    from ik_chess import motion
    old = (motion.CARRY_CORRIDOR, motion.CARRY_SLIDE)
    motion.CARRY_CORRIDOR, motion.CARRY_SLIDE = True, True
    yield
    motion.CARRY_CORRIDOR, motion.CARRY_SLIDE = old


def test_the_low_carry_is_the_default_and_the_environment_switches_it_off():
    """The user's rule (2026-11-24, switched on 2026-12-01, #299): carry low or slide when the path is clear, for the stock and the long arm. IK_CARRY_CORRIDOR=0 / IK_CARRY_SLIDE=0 switch it off."""
    code = "from ik_chess import motion; print(motion.CARRY_CORRIDOR, motion.CARRY_SLIDE)"
    env = {k: v for k, v in os.environ.items() if not k.startswith("IK_")}
    default = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=HERE, env=dict(env, PYTHONPATH=str(HERE))).stdout.split()
    off = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=HERE, env=dict(env, PYTHONPATH=str(HERE), IK_CARRY_CORRIDOR="0", IK_CARRY_SLIDE="0")).stdout.split()
    assert default == ["True", "True"], default
    assert off == ["False", "False"], off


def _long_carry(fen, uci):
    """Play `uci` on the long arm with the defaults; -> (highest TCP above the board while a piece is held, mm; the carry log entry; the result)."""
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    zs = []
    for m in mos:
        m.srv.hooks.append(lambda s, m=m: zs.append(float(m.kin.fk(s.q()[:5])[0][2] - w.L.board_top)) if m.held is not None else None)
    pl = Player(w, mos, "oracle")
    b = chess.Board(fen)
    pl.reset(b)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(uci))
    assert r.ok, (r.phase, r.why)
    log = [e for m in mos for e in m.carry_log if e["label"] == "carry"]
    return 1000 * max(zs), (log[0] if log else None), r


def test_long_arm_e2e4_glides_a_few_mm_above_the_board():
    top, log, r = _long_carry(chess.STARTING_FEN, "e2e4")
    assert log["corridor_piece"] is None, log
    assert top <= GLIDE_MM, f"the pawn was carried up to a TCP {top:.0f} mm above the board (a glide stays under {GLIDE_MM:.0f})"
    assert not r.knocked and r.min_clear_mm >= 0.6


BLACK_START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1"


def test_long_arm_g8f6_from_the_start_is_a_risky_move_and_is_carried_normally():
    """The user's rule (#299): the low carry is not for risky moves (a knight coming out from behind its pawns). g8-f6 is never tried low: no corridor entry in the carry log, and the knight travels
    at the normal transport height."""
    top, log, r = _long_carry(BLACK_START, "g8f6")
    assert log is None, log
    assert top > GLIDE_MM + 20.0, f"the knight was carried only {top:.0f} mm above the board"


def test_long_arm_king_in_the_corridor_lifts_above_it():
    top, log, r = _long_carry("4k3/8/8/8/8/8/8/1NK5 w - - 0 1", "b1d2")           # king c1 beside the knight's path
    assert log is None, log          # a king on the knight's path is a risky move (#299): never tried low, the normal carry (no corridor entry) clears it
    assert top >= KING_MM + 10.0, f"TCP {top:.0f} mm above the board: the knight does not clear the {KING_MM:.0f} mm king"
    top0, log0, _ = _long_carry("4k3/8/8/8/8/8/8/1N2K3 w - - 0 1", "b1d2")      # king e1: nothing on the corridor
    assert log0["corridor_piece"] is None and top0 < top - 15.0, (top0, top)


# ---- the stock rig (the team's twin: measured pieces, 27 mm board, black robot) -------------------------------------------------------------
needs_cal = pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration")


def _stock_carry(fen, uci):
    from real.boardlayout import load_model
    from real.config import Config
    from real.session import DRY, Session
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
    b = chess.Board(fen)
    plan = s.twin.plan_move(b, chess.Move.from_uci(uci), s._sim_q.copy(), None)
    assert plan.ok, plan.why
    z = [float(s.twin.tcp_of(q[:5])[2]) for q, k in zip(np.asarray(plan.traj), plan.kinds) if k == "carry"]
    board_top = float(s.twin.L.board_top)
    return 1000 * (max(z) - board_top), plan


@needs_cal
def test_stock_arm_e7e5_glides_a_few_mm_above_the_board():
    top, plan = _stock_carry("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "e7e5")
    assert top <= GLIDE_MM, f"the pawn was carried up to a TCP {top:.0f} mm above the board"


@needs_cal
def test_stock_arm_g8f6_from_the_start_is_carried_normally():
    top, plan = _stock_carry(BLACK_START, "g8f6")
    assert top > GLIDE_MM + 20.0, f"the knight was carried only {top:.0f} mm above the board"


@needs_cal
def test_stock_arm_king_in_the_corridor_lifts_above_it():
    top, plan = _stock_carry("1nk5/8/8/8/8/8/8/4K3 b - - 0 1", "b8d7")        # king c8 beside the knight's path
    top0, plan0 = _stock_carry("1n2k3/8/8/8/8/8/8/4K3 b - - 0 1", "b8d7")      # king e8: nothing on the corridor
    assert top > top0 + 15.0, (top0, top)


def test_the_slide_is_high_enough_for_the_stock_rigs_pawn_d7_d5():
    """SLIDE_H 5 mm lost the black d-pawn up in the jaws on the extended/stock rig's folding board (d7-d5, `release: b_P_4 toppled onto the board (tilt 104 deg)`, test_session game loop); 8 mm and 12 mm both plan it,
    10 mm is the default. The twin plans it with the default slide, and the slide is not lower than the 8 mm that worked."""
    from ik_chess import motion
    from real.config import Config
    from real.session import DRY, Session
    from real.safety import EStop
    from real.tests.test_boardlayout import make_model
    assert motion.SLIDE_H >= 0.008
    cfg = Config(arm="extended", clock=False, setup={"piece_profiles": "piece_profiles.json"})
    s = Session(cfg, make_model("black", cx=0, cy=242.4, yaw_files=180.0, z=23.5), DRY, out=lambda *a, **k: None, sleep=lambda x: None, estop=EStop(use_keyboard=False, use_signal=False))
    plan = s.twin.plan_move(chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1"), chess.Move.from_uci("d7d5"), s._sim_q.copy(), None)
    assert plan.ok, plan.why
