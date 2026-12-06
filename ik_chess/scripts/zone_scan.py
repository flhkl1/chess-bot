"""#429 step 2a: KINEMATIC placement zone of one board on the long arm (ext:140,150), single board, fixed arm: the (lateral x, near gap, yaw) set where all 64 squares are graspable within 15 deg of vertical
(the reach gate: pawn and king grasp heights, ik_chess/reach.py logic, one world per board, the board moved by editing the layout's centre and yaw). A map, NOT the claim: the executed picks of zone_exec.py decide.
Board conventions are the scorecard's (matrix_check.BOARDS; near gap and riser from #146; piece set 'measured').
Usage: python zone_scan.py BOARD X_LO X_HI X_STEP GAP_LO GAP_HI GAP_STEP YAW_LO YAW_HI YAW_STEP   (mm, mm, mm; deg)   -> ZS json line per placement (quick = 8 hardest squares, full = all 64 when quick passes)"""
import sys, os, json, importlib.util as u
from pathlib import Path
from types import SimpleNamespace
import numpy as np
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("mc", ROOT + "/ik_chess/scripts/matrix_check.py"); MC = u.module_from_spec(sp); sp.loader.exec_module(MC)
from ik_chess.geometry import layout_for
from ik_chess.reach import SEEDS
from ik_chess.world import SimWorld
RISER = {"b45": 40.0, "b50": 40.0, "b57": 60.0}
if os.environ.get("RISER_MM") is not None:
    RISER = {k: float(os.environ["RISER_MM"]) for k in ("team27", "b35", "b45", "b50", "b57", "b42_10", "b42_20", "b42_30")}        # e.g. 0 = the base flat on the table (Jack's rig)
if os.environ.get("LIFT_FLOOR_DEG"):
    import numpy as _np
    from ik_chess import scene as _scene
    _scene.LIFT_PLAN_LIMIT_LONG = float(_np.radians(float(os.environ["LIFT_FLOOR_DEG"])))        # planner shoulder-lift floor (planner frame): -55 = the sim default (fixed spring mount), -7 = Jack's real arm (DEC3.md)
NEAR ={"b42_10": 0.195, "b42_20": 0.195, "b42_30": 0.195, "team27": 0.230, "b35": 0.195, "b45": 0.150, "b50": 0.130, "b57": 0.100}
for _t in (10, 20, 30):          # 42 mm solid-wood board (#429), thickness unknown: b42_10 / b42_20 / b42_30 (mm); border ASSUMED 20 mm; base on the table unless RISER_MM says otherwise
    MC.BOARDS[f"b42_{_t}"] = dict(square=0.042, border=0.020, hinge=0.0, thick=_t / 1000.0)
    RISER.setdefault(f"b42_{_t}", 0.0)
bn = sys.argv[1]
x_lo, x_hi, x_st, g_lo, g_hi, g_st, y_lo, y_hi, y_st = [float(v) for v in sys.argv[2:11]]
b = MC.BOARDS[bn]
pset = MC.resolve_set("measured")


def layout(gap_m):
    L = layout_for(b["square"], "ext:140,150", border=b["border"], piece_set=pset, near_gap=gap_m, robot_white=True)
    return L.with_(hinge_gap=b["hinge"], board_thick=b["thick"], arm_raise=RISER.get(bn, 5.5) * 1e-3)


L0 = layout(NEAR[bn])
w = SimWorld(L0, seed=7, arm="ext:140,150", offset_frac=0.0)
kin = w.kins[0]
HARD = ["a8", "h8", "b8", "g8", "a1", "h1", "a7", "h7", "d1", "e1", "d8", "e8"]
ALL = [f + r for f in "abcdefgh" for r in "12345678"]


def need_tilt(L, sq, tilts=(0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0)):
    xy = L.square_xy(sq)
    hh = [L.piece_height("pawn"), 0.65 * L.piece_height("king")]
    need = 0.0
    for z in [L.top_at(xy) + h for h in hh]:
        got = None
        for t in tilts:
            for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
                for sd in SEEDS:
                    q, e, te, he = kin.solve([xy[0], xy[1], z], yaw, t, sd, iters=60)
                    if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                        got = abs(t); break
                if got is not None:
                    break
            if got is not None:
                break
        need = max(need, 99.0 if got is None else got)
    return need


def frange(a, c, s):
    n = int(round((c - a) / s)) if s else 0
    return [a + i * s for i in range(n + 1)]


for gap in frange(g_lo, g_hi, g_st):
    for x in frange(x_lo, x_hi, x_st):
        for yaw in frange(y_lo, y_hi, y_st):
            cy = 0.0388 + gap / 1000.0 + 4 * b["square"]
            L = L0.with_(center=(x / 1000.0, cy), yaw_deg=L0.yaw_deg + yaw)
            bad = [(sq, n) for sq in HARD if (n := need_tilt(L, sq)) > 15.0]
            row = dict(board=bn, x_mm=x, gap_mm=gap, yaw_deg=yaw, quick_ok=not bad)
            if bad:
                row["bad"] = bad[:4]
            else:
                bad = [(sq, n) for sq in ALL if sq not in HARD and (n := need_tilt(L, sq)) > 15.0]
                row["full_ok"] = not bad
                if bad:
                    row["bad"] = bad[:6]
            print("ZS", json.dumps(row), flush=True)
