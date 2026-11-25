"""Reproduces the B-wood reach study (PR #315): reach (<= 15 deg approach tilt, pawn and king grasp heights) of the B-wood LEAN boards from the carriage STATION (carriage fixed during every move).
  python scripts/reach_bwood.py baseline            -> centre station, all 8 boards
  python scripts/reach_bwood.py options BOARD       -> (a) station offsets x (b) board distance shifts, (c) base yaw / height, for one board
The kinematic reach only (kin.solve with the check_reach seeds/tilts/yaws): pieces and the table are not obstacles here."""
import sys, json, gc, itertools, importlib.util as u, numpy as np, time
from pathlib import Path
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rail_bwood", ROOT + "/ik_chess/scripts/rail_bwood.py"); rb = u.module_from_spec(sp); sp.loader.exec_module(rb)
from ik_chess.world import SimWorld
from ik_chess.geometry import PIECE_SETS
from ik_chess.reach import SEEDS
J = json.load(open(ROOT + "/hardware/simul_rail/layout_Bwood_lean.json"))
SQS = [f + r for f in "abcdefgh" for r in "12345678"]

def tilt_needed(kin, L, xy, hh, tilts=(0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0)):
    need = 0.0
    for z in [L.board_top + h for h in hh]:
        got = None
        for t in tilts:
            for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
                for sd in SEEDS:
                    q, e, te, he = kin.solve([xy[0], xy[1], z], yaw, t, sd, iters=60)
                    if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                        got = abs(t); break
                if got is not None: break
            if got is not None: break
        need = max(need, 99.0 if got is None else got)
    return need

def button_reachable(w, L, dx=0.0):
    """Can the closed gripper press the robot's clock button from the station (vertical approach, <= 15 deg)? The press is part of every move."""
    kin = w.kins[0]
    b = np.asarray(L.button_xy(True), float) + np.array([-dx, 0.0])
    for t in (0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0):
        for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
            for sd in SEEDS:
                q, e, te, he = kin.solve([b[0], b[1], L.button_top - 0.003], yaw, t, sd, iters=60)
                if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                    return True
    return False


def button_reachable_xy(w, L, xy_m):
    """Can the closed gripper press a button at world xy (m, already shifted into the base's frame) from the station? (vertical approach, <= 15 deg)"""
    kin = w.kins[0]
    for t in (0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0):
        for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
            for sd in SEEDS:
                q, e, te, he = kin.solve([xy_m[0], xy_m[1], L.button_top - 0.003], yaw, t, sd, iters=60)
                if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                    return True
    return False


def reach(w, L, dx=0.0, dy=0.0):
    """Unreachable squares with the carriage dx along the rail from the board centre (targets shift by -dx along x) and the board dy further along world y."""
    kin = w.kins[0]
    hh = [L.piece_height("pawn"), 0.65 * L.piece_height("king")]
    bad = []
    for sq in SQS:
        xy = np.asarray(L.square_xy(sq), float) + np.array([-dx, dy])
        if tilt_needed(kin, L, xy, hh) > 15.0:
            bad.append(sq)
    return bad

def apply_final(J):
    """FINAL B-wood layout (user decision 2026-11-25, "no turntable"), applied IN PLACE: row 1 #0 holds a 55 mm board (stand-in for any board with <=57 mm squares, border 25) instead of the 60 mm one, and
    row 2 #0 (57 mm wood) has 15 mm trimmed off its rail-side border, so its playing area sits 15 mm nearer the rail. The sim board keeps a uniform 25 mm border, so its slab reaches 15 mm farther toward the
    rail than the real trimmed board (the beams are not modelled; harmless)."""
    for b in J["boards"]:
        if (b["row"], b["index"]) == (1, 0):
            b.update(square_mm=55, y_far=round(b["y_near"] - (8 * 55 + 2 * b["border_mm"]), 1), x_left=b["centre_x"] - 245, x_right=b["centre_x"] + 245)
        if (b["row"], b["index"]) == (2, 0):
            b.update(y_near=round(b["y_near"] - 15, 1), y_far=round(b["y_far"] - 15, 1))
    return J


def make(bi, raise_mm=None, theta=None):
    L, bd = rb.build(J, bi, raise_mm)
    if theta is not None:
        x, y, _ = L.robots[0]
        # keep the pan axis where it is: move the base origin with the yaw (pan axis is 38.8 mm ahead of the origin)
        fwd0 = np.array([-np.sin(np.deg2rad(-92.5)), np.cos(np.deg2rad(-92.5))]); pan = np.array([x, y]) + 0.0388 * fwd0
        fwd = np.array([-np.sin(np.deg2rad(theta)), np.cos(np.deg2rad(theta))]); o = pan - 0.0388 * fwd
        L = L.with_(robots=((float(o[0]), float(o[1]), float(theta)),))
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    return w, L, bd

def makeR(raise_mm=103.3):
    """Option (d): layout R, one row of 8 with the arm facing +Y across the rails, pan axis at the board centre (docs/simul_rail layout_R_one_row.json; geometry of scripts/departure_sweep.py)."""
    from ik_chess.geometry import layout_for
    L = layout_for(0.057, "ext:140,150", border=0.025, robot_white=True, piece_set="fide_c02")
    sx, sy = 0.3852, 0.160
    L = L.with_(center=(0.3852, 0.488), yaw_deg=180.0, robots=((sx, sy - 0.0388, 0.0),), arm_raise=raise_mm * 1e-3, board_thick=0.020, tray_gap=0.6)
    return SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0), L

def station_x_mm():
    """Station of each board = the carriage at the board's centre x (rail offset 0): {(row, index): centre_x in mm}."""
    return {(b['row'], b['index']): b['centre_x'] for b in sorted(J['boards'], key=lambda b: (b['row'], b['index']))}


def main():
    mode = sys.argv[1]
    if mode == "R":
        w, L = makeR()
        bad = reach(w, L)
        print("BWR", json.dumps(dict(option="d: one row (layout R), arm faces the boards", unreachable=bad, n=len(bad))), flush=True)
    elif mode == "baseline":
        for bi in range(8):
            t = time.time()
            w, L, bd = make(bi)
            bad = reach(w, L)
            print("BW", json.dumps(dict(board=bi, row=bd["row"], index=bd["index"], kind=bd["kind"], square_mm=bd["square_mm"], centre_x_mm=bd["centre_x"], unreachable=bad, n=len(bad), s=round(time.time() - t))), flush=True)
            del w; gc.collect()
    elif mode == "combo":
        # boards whose best station still leaves a corner square: add a small board shift (distance from the rail) and small base-yaw offsets
        bi = int(sys.argv[2])
        w, L, bd = make(bi)
        for dxm in (-190, -170, -150):
            for dym in (-30, -15, 15, 30):
                bad = reach(w, L, dx=dxm / 1000.0, dy=dym / 1000.0)
                print("BWCOMBO", json.dumps(dict(board=bi, station_dx_mm=dxm, board_dy_mm=dym, n=len(bad), unreachable=bad)), flush=True)
        del w; gc.collect()
        for dth in (-10.0, -5.0, 5.0, 10.0):
            w, L, bd = make(bi, theta=-92.5 + dth)
            bad = reach(w, L, dx=-0.17)
            print("BWCOMBO", json.dumps(dict(board=bi, station_dx_mm=-170, base_yaw_offset_deg=dth, n=len(bad), unreachable=bad)), flush=True)
            del w; gc.collect()
    elif mode == "facing":
        # turntable option: the arm turned to face its row (yaw -182.5 for row 1, -2.5 for row 2) at the board's dead-centre station
        for bi in [int(a) for a in sys.argv[2:]]:
            row_ = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))[bi]["row"]
            th = -182.5 if row_ == 1 else -2.5
            w, L, bd = make(bi, theta=th)
            bad = reach(w, L)
            print("BWFACE", json.dumps(dict(board=bi, row=row_, index=bd["index"], base_yaw=th, station_dx_mm=0, unreachable=bad, n=len(bad))), flush=True)
            del w; gc.collect()
    elif mode == "combo2":
        # board 0 keeps a8: larger board shifts away from the rail
        bi = int(sys.argv[2])
        w, L, bd = make(bi)
        for dxm in (-190, -170, -150):
            for dym in (45, 60, 75):
                bad = reach(w, L, dx=dxm / 1000.0, dy=dym / 1000.0)
                print("BWCOMBO", json.dumps(dict(board=bi, station_dx_mm=dxm, board_dy_mm=dym, n=len(bad), unreachable=bad)), flush=True)
    elif mode == "fine":
        bi = int(sys.argv[2])
        w, L, bd = make(bi)
        for dxm in range(-260, -90, 10):
            bad = reach(w, L, dx=dxm / 1000.0)
            print("BWFINE", json.dumps(dict(board=bi, station_dx_mm=dxm, station_x_mm=bd["centre_x"] + dxm, n=len(bad), unreachable=bad, button=button_reachable(w, L, dxm / 1000.0))), flush=True)
    else:
        bi = int(sys.argv[2])
        w, L, bd = make(bi)
        print("BWOPT", bi, "baseline", reach(w, L), flush=True)
        best = (99, None)
        for dx in [x * 0.04 for x in range(-5, 6)]:
            bad = reach(w, L, dx=dx)
            print("BWOPT a station_dx_mm", round(dx * 1000), len(bad), bad, flush=True)
            best = min(best, (len(bad), round(dx * 1000)))
        print("BWOPT a best", best, flush=True)
        for dy in (-0.09, -0.06, -0.03, 0.03, 0.06, 0.09):
            bad = reach(w, L, dx=0.0, dy=dy)
            print("BWOPT b board_dy_mm", round(dy * 1000), len(bad), bad, flush=True)
        del w; gc.collect()
        for raise_mm in (None, 20.0, 40.0, 60.0):
            w, L, bd = make(bi, raise_mm=(J["carriage"]["base_height_above_table_mm"] + raise_mm) if raise_mm else None)
            bad = reach(w, L)
            print("BWOPT c base_raise_mm", raise_mm or 0, len(bad), bad, flush=True)
            del w; gc.collect()
        for dth in (-90.0, -60.0, -30.0, 30.0, 60.0, 90.0):
            w, L, bd = make(bi, theta=-92.5 + dth)
            bad = reach(w, L)
            print("BWOPT c base_yaw_deg", -92.5 + dth, len(bad), bad, flush=True)
            del w; gc.collect()


if __name__ == "__main__":
    main()
