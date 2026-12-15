"""Simul layouts: every board needs a graveyard slot the carriage-fixed arm can reach, or a capture fails with 'no free graveyard slot' (issue #324; #315, #220, #202).
The simul layouts set tray_gap=0.6, which puts every tray slot 0.9-1.0 m from the pan axis. One structural check per board of layout R (8 boards, one row, arm faces the boards) and B-wood
(8 boards, two rows, arm along the rail) at the board's STATION (the carriage never moves during a move): at least one tray slot is reachable by `Skills.reachable`. Plus the failing capture itself
(departure case sw_reti_6, R board 0). Strict xfails naming #324: they go red when the layouts get a reachable graveyard. Run from ik_chess/ under dibs (a world is about 1 GB)."""
import gc
import importlib.util as u
import json
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))  # rail_bwood imports simul_layouts from scripts/; without this the file fails at collection when run alone (#572)
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

XF = pytest.mark.xfail(strict=True, reason="#324: the simul layouts set tray_gap=0.6, so no graveyard slot is within reach of the arm at its fixed station")
SPEC = u.spec_from_file_location("rail_bwood", ROOT / "ik_chess" / "scripts" / "rail_bwood.py")
RB = u.module_from_spec(SPEC)
SPEC.loader.exec_module(RB)
JB = json.loads((ROOT / "hardware" / "simul_rail" / "layout_Bwood_lean.json").read_text())
JR = json.loads((ROOT / "hardware" / "simul_rail" / "layout_R_one_row.json").read_text())


def r_layout(i):
    """Layout R board i at its stop (geometry of scripts/departure_sweep.py: robot 38.8 mm behind the pan axis facing +Y, board centre 0.488 m, tray_gap 0.6)."""
    sx = JR["carriage_stops"][i]["x"] / 1000.0
    L = layout_for(JR["boards"][i]["square_mm"] / 1000.0, "ext:140,150", border=0.025, robot_white=True, piece_set="fide_c02")
    return L.with_(center=(sx, 0.488), yaw_deg=180.0, robots=((sx, 0.160 - 0.0388, 0.0),), arm_raise=0.1033, board_thick=0.020, tray_gap=0.6)


def free_reachable_slots(L):
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    mo = Skills(w, 0, log=None)
    name = next(n for n in w.names if n.startswith("b_P"))
    n = sum(bool(mo.reachable(s[:2], name)) for s in L.tray_slots(0))
    del w, mo
    gc.collect()
    return n


@XF
@pytest.mark.parametrize("i", range(8))
def test_r_board_has_a_reachable_graveyard_slot_at_its_station(i):
    assert free_reachable_slots(r_layout(i)) >= 1


@XF
@pytest.mark.parametrize("i", range(8))
def test_bwood_board_has_a_reachable_graveyard_slot_at_its_station(i):
    L, bd = RB.build(JB, i)
    assert free_reachable_slots(L) >= 1


@XF
def test_a_capture_on_r_board_0_finds_a_graveyard_slot():
    """The demo agent's failing case: sw_reti_6 (Nxe4, c3e4), departure_cases_R.json."""
    fen = "rnbqkbnr/pp2pppp/2p5/8/3Pp3/2N5/PPP2PPP/R1BQKBNR w KQkq - 0 4"
    w = SimWorld(r_layout(0), seed=11, offset_frac=0.02, arm="ext:140,150", knight_tidy=True)
    b = chess.Board(fen)
    w.setup(b)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    r = pl.play(b, chess.Move.from_uci("c3e4"))
    assert r.ok, (r.phase, r.why)
