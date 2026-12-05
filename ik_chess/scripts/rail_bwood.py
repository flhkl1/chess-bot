"""B-wood executed moves with the rail-aware planner (#220), one board per process (all 8 boards of docs/SIMUL_RAIL.md 3f / layout_Bwood_lean.json).

    python scripts/rail_bwood.py LAYOUT.json BOARD_INDEX OUT.json --moves e2e4,g1f3,...

BOARD_INDEX 0..3 = row 1, 4..7 = row 2. The robot starts at the board's centre x on the seam (y = 0.6096), base yaw -92.5 deg, carriage axis = world x (rail_axis), all other boards (slabs, start pieces) and every clock are
static obstacles. Perception: oracle. NOT modelled: the wrist-housing geoms, the beams and the carriage plate (the carriage body only)."""
import argparse
import gc
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import chess  # noqa: E402
import os  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from simul_layouts import neighbour_statics  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

START = chess.STARTING_FEN
AFTER_E4_D5 = "rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2"
CASES = {
    "e2e4": (START, "e2e4"), "e4d5": (AFTER_E4_D5, "e4d5"), "a2a4": (START, "a2a4"), "h2h4": (START, "h2h4"), "d2d4": (START, "d2d4"), "g2g3": (START, "g2g3"),
    "b1c3": (START, "b1c3"), "g1f3": (START, "g1f3"), "e1g1": ("rnbqkbnr/pppppppp/8/8/8/5N2/PPPPPPPP/RNBQK2R w KQkq - 0 1", "e1g1"),
    "qb3": ("rnbqkbnr/pppppppp/8/8/8/8/PP2PPPP/RNBQKBNR w KQkq - 0 1", "d1b3"),
    "d1h5": ("rnbqkbnr/pppp1ppp/8/4p3/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2", "d1h5"), "c1g5": ("rnbqkbnr/pppp1ppp/8/4p3/3P4/8/PPP1PPPP/RNBQKBNR w KQkq - 0 2", "c1g5"),
    "a1a3": ("rnbqkbnr/pppppppp/8/8/8/P7/1PPPPPPP/RNBQKBNR w KQkq - 0 1", "a1a2"), "h7h5x": ("rnbqkbnr/ppppppp1/8/7p/6P1/8/PPPPPP1P/RNBQKBNR w KQkq - 0 2", "g4h5"),
}


BW_SETS = [["fide_c02", "dgt_plastic_95", "wood_war_admiral_44", "polyhaven_staunton"], ["fide_c02", "polyhaven_staunton", "dgt_plastic_95", "kripner"]]
mm = 0.001
STATION_DX_MM = -170.0      # B-wood default station: 170 mm toward -x of each board's centre (user decision 2026-11-25; docs/SIMUL_RAIL.md "B-wood stations")


def board_layout(J, bd, white=True):
    ps = BW_SETS[bd["row"] - 1][bd["index"]]
    cx, cy = bd["centre_x"] * mm, (bd["y_near"] + bd["y_far"]) / 2 * mm
    byaw = (180.0 if bd["row"] == 1 else 0.0) + (180.0 if white else 0.0)
    return ps, cx, cy, byaw


def build(J, bi, raise_mm=None, graveyard=False, arm="ext:140,150"):
    bds = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))
    bd = bds[bi]
    ps, cx, cy, byaw = board_layout(J, bd)
    theta = -92.5
    fwd = np.array([-np.sin(np.deg2rad(theta)), np.cos(np.deg2rad(theta))])
    seam = J["table"]["y1"] / 2 * mm
    sx = bd["centre_x"] * mm
    rx, ry = np.array([sx, seam]) - 0.0388 * fwd
    clk = next(c for c in J["clocks"] if c["board"] == f"row{bd['row']}_{bd['index']}")
    cyaw = -90.0 if bd["row"] == 1 else 90.0
    lo, hi = J["carriage_travel_x"][0] * mm - sx, J["carriage_travel_x"][1] * mm - sx
    L = layout_for(bd["square_mm"] * mm, arm, border=bd["border_mm"] * mm, robot_white=True, piece_set=ps)
    L = L.with_(hinge_gap=0.0, center=(cx, cy), yaw_deg=byaw, robots=((float(rx), float(ry), theta),), arm_raise=(raise_mm if raise_mm is not None else J["carriage"]["base_height_above_table_mm"]) * mm, board_thick=bd["thickness_mm"] * mm,
                tray_gap=0.6, clock_center=(clk["x"] * mm, clk["y"] * mm), clock_yaw_deg=cyaw, clock_size=(clk["size_mm"][1] * mm, clk["size_mm"][0] * mm, clk["size_mm"][2] * mm),
                button_dx=abs(clk["robot_button_xy"][1] - clk["y"]) * mm, button_protrude=0.005, rail_axis=(1.0, 0.0, float(lo), float(hi)), station_dx=STATION_DX_MM * mm)
    ex = []
    for o in bds:
        if o is bd:
            continue
        ps2, cx2, cy2, byaw2 = board_layout(J, o)
        L2 = layout_for(o["square_mm"] * mm, arm, border=o["border_mm"] * mm, robot_white=True, piece_set=ps2).with_(center=(cx2, cy2), yaw_deg=byaw2, board_thick=o["thickness_mm"] * mm)
        k2 = next(c for c in J["clocks"] if c["board"] == f"row{o['row']}_{o['index']}")
        ex += neighbour_statics(L2, (k2["x"] * mm, k2["y"] * mm, k2["size_mm"][0] * mm / 2, k2["size_mm"][1] * mm / 2, k2["size_mm"][2] * mm))
    if graveyard:           # CANDIDATE sliding graveyard (hardware/simul_rail/graveyard_slots_Bwood.json): captured pieces go to orderly table slots, the carriage slides to place them (user 2026-11-25)
        gj = json.loads((Path(__file__).resolve().parents[2] / "hardware" / "simul_rail" / "graveyard_slots_Bwood.json").read_text())["boards"][str(bi)]
        L = L.with_(graveyard_slots=tuple((x * mm, y * mm, xc * mm) for x, y, xc in gj["slots"]), graveyard_pads=tuple(tuple(v * mm for v in r) for r in gj["pads"]), human_keeps_captures=True)      # the opponent keeps the robot's pieces they capture (a single robot plays one colour); the slots hold only what the robot captured
    if os.environ.get("CHAIN_LOOP_MM"):
        # cable chain (docs/SIMUL_RAIL_BUILD.md page 6.2a, PR #463): lies flat in the gap between the beams at y = -20 mm from the beam line; its loop rises AHEAD of the plate (along +x, the arm's forward direction) to CHAIN_LOOP_MM above the deck
        # (72 = R28 centre-line, 88 = R28 inner radius); a bracket at the plate's front edge stands 16 mm above the plate. Carriage position: CHAIN_DX_MM (the station offset from the board centre, default -170); plate 300 mm long, centre 48 mm behind the pan axis.
        dxm = float(os.environ.get("CHAIN_DX_MM", str(STATION_DX_MM))) * mm
        xp = sx + dxm                                   # pan axis x (the carriage reference)
        yc = seam - 20.0 * mm
        xf = xp - 48.0 * mm + 150.0 * mm                # plate front edge
        h = float(os.environ["CHAIN_LOOP_MM"]) * mm
        loop_len = float(os.environ.get("CHAIN_LOOP_LEN_MM", "100")) * mm      # how far ahead of the plate edge the loop reaches (bend 2 x R28 + chain thickness, generous)
        ex.append(("box", xf + loop_len / 2, yc, 0.0, loop_len / 2, 12.0 * mm, h))                       # chain loop
        ex.append(("box", xf, yc, float(J["carriage"]["base_height_above_table_mm"]) * mm, 10.0 * mm, 15.0 * mm, 16.0 * mm))      # plate-front bracket, 16 mm above the plate top
    if os.environ.get("MAST") == "1":
        # camera mast riding the carriage, REVISED envelope (docs/SIMUL_RAIL_OPTION_C.md at 7a50a656; plate coordinates, origin = plate centre, +x forward, z above the deck): post 25 x 25 at x = -190, y = 0, z 62..700; cross arm x -200..-180, y -85..+85, z 700..720;
        # camera bars 20 x 20 along x at y = +-75, x -365..-200, z 700..720; cameras 30 x 30 x 25 at x = -365 and -215, y = +-75, z about 700; bracket x -215..-150, y +-40 (plate thickness, z 52..64). 9 boxes appended LAST (chain_check.py reads them as the last 9).
        dxm2 = float(os.environ.get("CHAIN_DX_MM", str(STATION_DX_MM))) * mm
        xc = sx + dxm2 - 48.0 * mm                       # plate centre
        ex.append(("box", xc - 190.0 * mm, seam, 62.0 * mm, 12.5 * mm, 12.5 * mm, 638.0 * mm))                  # post
        ex.append(("box", xc - 190.0 * mm, seam, 700.0 * mm, 10.0 * mm, 85.0 * mm, 20.0 * mm))                  # cross arm
        for cym in (75.0, -75.0):
            ex.append(("box", xc - 282.5 * mm, seam + cym * mm, 700.0 * mm, 82.5 * mm, 10.0 * mm, 20.0 * mm))      # camera bars
        for cxm in (-365.0, -215.0):
            for cym in (75.0, -75.0):
                ex.append(("box", xc + cxm * mm, seam + cym * mm, 687.5 * mm, 15.0 * mm, 15.0 * mm, 25.0 * mm))   # cameras
        ex.append(("box", xc - 182.5 * mm, seam, 52.0 * mm, 32.5 * mm, 40.0 * mm, 12.0 * mm))                   # bracket
    return L.with_(extra_statics=tuple(ex)), bd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout"); ap.add_argument("board", type=int); ap.add_argument("out"); ap.add_argument("--moves", default="e2e4,g1f3"); ap.add_argument("--raise-mm", type=float, default=None)
    a = ap.parse_args()
    J = json.loads(Path(a.layout).read_text())
    rows = []
    for name in a.moves.split(","):
        fen, uci = CASES[name]
        L, bd = build(J, a.board, a.raise_mm)
        w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
        b = chess.Board(fen)
        w.setup(b)
        w.reset_arms()
        mo = Skills(w, 0, log=None)
        pl = Player(w, mo, "oracle")
        pl.reset(b)
        t0 = time.time()
        try:
            r = pl.play(b, chess.Move.from_uci(uci))
            row = dict(move=name, board=a.board, row=bd["row"], index=bd["index"], ok=bool(r.ok), phase=r.phase, why=str(r.why)[:240], err_mm=float(r.err_mm), sim_s=round(float(r.sim_s), 1),
                       knocked=[str(k) for k in r.knocked], rail_x=float(w.rail_x(0)), wall_s=round(time.time() - t0))
        except Exception as e:      # noqa: BLE001
            row = dict(move=name, board=a.board, ok=False, phase="exception", why=repr(e)[:240], wall_s=round(time.time() - t0))
        rows.append(row)
        print(json.dumps(row), flush=True)
        if hasattr(mo, "close"):
            mo.close()
        del w, mo, pl
        gc.collect()
    Path(a.out).write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()