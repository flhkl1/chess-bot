"""#345 decision table, kinematic part (reach-only, NOT a claim; executed picks decide): for one rail board spot and a board offset dy, which carriage positions (station dx) reach each of the 64 squares within 15 deg of vertical,
at a given planner lift floor (LIFT_FLOOR_DEG: -7 = real arm with the current spring, -55 = the spring fix) and arm (ARM, default ext:140,150; the long150 preset is ext:150,150).
Per dy it prints (a) the dx values where ALL 64 squares are reachable from ONE station (station placement only), and (c) the fewest stations covering every square when the carriage may slide for the squares the
main station cannot reach (greedy interval cover: the main station = the best single dx, the extra stations and their shift from it). dy > 0 = board away from the rail (the table edge allows about +45 mm), dy < 0 = trimmed toward it.
Usage: python rail_exception_scan.py BOARD DY_LIST DX_LO DX_HI DX_STEP [--b0mm 57]      e.g. "4 -15,0,15,30,45 -300 100 20"   -> RX json line per dy"""
import sys, os, json, importlib.util as u
from pathlib import Path
import numpy as np
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess"); sys.path.insert(0, ROOT + "/ik_chess/scripts")
if os.environ.get("LIFT_FLOOR_DEG"):
    from ik_chess import scene as _scene
    _scene.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.world import SimWorld
bi = int(sys.argv[1]); DYS = [float(v) for v in sys.argv[2].split(",")]; dx_lo, dx_hi, dx_st = [float(v) for v in sys.argv[3:6]]
ARM = os.environ.get("ARM", "ext:140,150")
if "--b0mm" in sys.argv:
    mm = float(sys.argv[sys.argv.index("--b0mm") + 1])
    for b_ in R.J["boards"]:
        if (b_["row"], b_["index"]) == (1, 0):
            hw = 4 * mm + b_["border_mm"]; b_.update(square_mm=mm, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
L, bd = R.rb.build(R.J, bi, None, arm=ARM)
w = SimWorld(L, seed=7, arm=ARM, offset_frac=0.0)
kin = w.kins[0]
hh = [L.piece_height("pawn"), 0.65 * L.piece_height("king")]
SQ = [f + r for f in "abcdefgh" for r in "12345678"]
DXS = [dx_lo + i * dx_st for i in range(int(round((dx_hi - dx_lo) / dx_st)) + 1)]
for dy in DYS:
    dyw = (-dy if bd["row"] == 1 else dy) / 1000.0            # world y shift of the board for "away from the rail" = dy
    ok = {}                                                     # dx -> set of reachable squares
    for dx in DXS:
        s = set()
        for sq in SQ:
            xy = np.asarray(L.square_xy(sq), float) + np.array([-dx / 1000.0, dyw])
            if R.tilt_needed(kin, L, xy, hh) <= 15.0:
                s.add(sq)
        ok[dx] = s
    all_dx = [dx for dx in DXS if len(ok[dx]) == 64]
    best = max(DXS, key=lambda d: (len(ok[d]), -abs(d + 170.0)))
    covered = set(ok[best]); stations = [best]
    while len(covered) < 64:
        nxt = max(DXS, key=lambda d: (len(ok[d] - covered), -abs(d - best)))
        if not (ok[nxt] - covered):
            break
        stations.append(nxt); covered |= ok[nxt]
    print("RX", json.dumps(dict(board=bi, arm=ARM, lift_floor_deg=os.environ.get("LIFT_FLOOR_DEG", "-55"), dy_mm=dy, all64_single_station_dx=all_dx,
                                best_single_dx=best, best_single_reach=len(ok[best]), best_single_missing=sorted(set(SQ) - ok[best]),
                                stations_to_cover=stations, shifts_from_main=[round(s - best) for s in stations[1:]], uncovered=sorted(set(SQ) - covered))), flush=True)
