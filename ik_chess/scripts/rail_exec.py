"""EXECUTED-move check for the simul-rail build (docs/SIMUL_RAIL.md section 3d; issue #202). The planner clearance run (rail_clearance.py) checks IK and geometry only; this runs real moves through the dynamic sim with the
servo model (ik_chess Servo / Player.play: tracking monitor, torque limits, grip), at a chosen base height, for a sample of moves covering the ranks and files.
    python rail_exec.py OUT.json --raise-mm 103.3 --set fide_c02 --moves e2e4,... [--cases all|pawns|pieces]
Each case: (FEN, UCI). The robot plays WHITE (rank 1 and 2 nearest), long arm, real-size pieces, 57 mm squares, border 25 mm, gap 100 mm to the playing edge. Output per move: ok, phase, why, final error (mm), sim seconds, wall seconds,
the max tilt used, and the motion dict of the player. Run through dibs."""
import argparse
import json
import sys
import time
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "robot"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import matrix_check as MC  # noqa: E402
from ik_chess.geometry import PIECE_SETS, layout_for  # noqa: E402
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


PITCH, HALF = 0.576, 0.288                        # board pitch (70 mm gaps) and board centre to the bar between boards
CLOCK = (0.166, 0.114, 0.065)                      # DGT 3000: long (across the table), short (along the rail), height
BAR_W = 0.0413


def design_extras(L, ps, neighbours, bar_h, raise_m):
    """Layout of recommended build R around ONE stop: the design clock on the strut to the +x side, the strut bars, and the neighbour boards (slab, start-position pieces) and the left neighbour's clock."""
    import chess
    py = 0.0388
    L = L.with_(tray_gap=0.6, clock_center=(HALF, py + (0.250 + CLOCK[0] / 2 - 0.160)), clock_yaw_deg=90.0, clock_size=(CLOCK[0], CLOCK[1], CLOCK[2] + bar_h), button_dx=CLOCK[0] / 2 - 0.032)
    ex = []
    cen = np.asarray(L.center, float)
    typ_name = {chess.KING: "king", chess.QUEEN: "queen", chess.ROOK: "rook", chess.BISHOP: "bishop", chess.KNIGHT: "knight", chess.PAWN: "pawn"}
    offs = {"both": (-1, 1), "left": (-1,), "right": (1,), "none": ()}[neighbours]
    for k in offs:
        dx = k * PITCH
        ex.append(("box", cen[0] + dx, cen[1], 0.0, 0.253, 0.253, L.board_thick))
        for s_, pc in chess.Board().piece_map().items():
            typ = typ_name[pc.piece_type]
            c = np.asarray(L.square_xy(chess.square_name(s_)), float)
            ex.append(("cyl", c[0] + dx, c[1], L.board_thick, max(PIECE_SETS[ps][typ]["r"]) * L.piece_scale / 1000.0, 0.0, L.piece_height(typ)))
    if -1 in offs:
        ex.append(("box", -HALF, py + (0.250 + CLOCK[0] / 2 - 0.160), 0.0, CLOCK[1] / 2, CLOCK[0] / 2, CLOCK[2] + bar_h))     # the left neighbour's clock
    for xb in (-HALF, -HALF - PITCH, HALF + PITCH):
        ex.append(("box", xb, py + 0.221, 0.0, BAR_W / 2, 0.381, bar_h))                                                      # strut bars (y from -0.160 to +0.602 around the pan axis)
    return L.with_(extra_statics=tuple(ex))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("--raise-mm", type=float, default=103.3); ap.add_argument("--set", default="fide_c02"); ap.add_argument("--moves", default="e2e4,e4d5")
    ap.add_argument("--neighbours", default="none"); ap.add_argument("--bar-h", type=float, default=0.0206); ap.add_argument("--border", type=float, default=0.025); ap.add_argument("--gap", type=float, default=0.100)
    a = ap.parse_args()
    ps = MC.resolve_set(a.set)
    rows = []
    for name in a.moves.split(","):
        fen, uci = CASES[name]
        L = layout_for(0.057, "ext:140,150", near_gap=a.gap, border=a.border, piece_set=ps, robot_white=True).with_(hinge_gap=0.0, board_thick=0.020, arm_raise=a.raise_mm * 1e-3)
        if a.neighbours != "none" or a.neighbours == "none" and False:
            L = design_extras(L, ps, a.neighbours, a.bar_h, a.raise_mm * 1e-3)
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
            row = dict(move=name, uci=uci, raise_mm=a.raise_mm, neighbours=a.neighbours, ok=bool(r.ok), phase=r.phase, why=str(r.why)[:200], err_mm=float(r.err_mm), sim_s=round(float(r.sim_s), 1), wall_s=round(time.time() - t0),
                       knocked=[str(k) for k in r.knocked], max_tilt=float(max(mo.tilt_used)) if getattr(mo, "tilt_used", None) else None, motion={k: (v if isinstance(v, (int, float, str, bool)) else str(v)[:80]) for k, v in (r.motion or {}).items()})
        except Exception as e:      # noqa: BLE001
            row = dict(move=name, uci=uci, raise_mm=a.raise_mm, ok=False, phase="exception", why=repr(e)[:200], wall_s=round(time.time() - t0))
        rows.append(row)
        print(json.dumps(row), flush=True)
        if hasattr(mo, "close"):
            mo.close()                                              # unregister the hooks (the leak fixed by #218)
        del w, mo, pl
        import gc; gc.collect()                                     # sim-tests leak audit: ~300 MB per SimWorld without a collect
    Path(a.out).write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
