"""Red-team: K5 (700 x 800 x 18 sheet + 4 desk-edge clamps), N-1 clamp loss, K4b plate on a LOOSE bench board, base-to-plate bolt chain,
clamp preload / friction.  python rt_sheet.py  -> results/antitip_redteam/rt_sheet.json"""
import json
from pathlib import Path
import numpy as np
from rt_model import *

OUT = Path(__file__).resolve().parents[4] / "results" / "antitip_redteam"
W = load()
R = {}


def run_support(name, X, Y, t, rho_area_kg, robot_xy, pads, extra=(), SFs=None, desk=None, fail=(), pad_cap=500.0):
    x0, x1, y0, y1 = (-X / 2, X / 2, -Y / 2, Y / 2) if desk is None else desk
    ed = rect_edges(x0, x1, y0, y1, -t)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    masses = [(0, 0, -t / 2, rho_area_kg)] + [(robot_xy[0], robot_xy[1], ZO, BASE_KG)] + list(extra)
    rest = restoring(masses, ed)
    lev = pad_levers(pads, ed) if pads else {e: np.zeros(0) for e in ed}
    rows = {}
    for k, (F, M) in W.items():
        SF = SETS[k][1] if SFs is None else SFs
        over = overturn(F, M, (robot_xy[0], robot_xy[1], ZO), {e: (P, a) for e, (P, a, n) in ed.items()})
        tipSF = {e: (rest[e] / over[e] if over[e] > 1e-9 else np.inf) for e in ed}
        req = required_pull({e: over[e] for e in ed}, rest, lev, SF, fail) if pads else {e: np.inf for e in ed}
        e = max(req, key=req.get)
        rows[k] = dict(SF=SF, free_tip_SF=min(tipSF.values()), req_pull_per_pad_N=req[e], req_edge=e, over_Nm={a: round(b, 1) for a, b in over.items()})
    return rows


def show(title, rows, cap=None):
    print("==", title)
    for k, r in rows.items():
        print(f"   {k:30s} free tipSF {r['free_tip_SF']:7.2f}  req pull/pad {r['req_pull_per_pad_N']:8.1f} N ({r['req_edge']})" + (f"  vs cap {cap:.0f}: {'OK' if r['req_pull_per_pad_N'] <= cap else 'FAIL'}" if cap else ""))


# ---- K5 as specified: sheet 0.70 x 0.80 x 0.018, ply 600 kg/m3, pan axis 52 mm from the rear edge, robot 100 mm off-centre, board 1.5 kg, pads 20 mm in from the front/rear edge at y = +-250
X, Y, t = 0.70, 0.80, 0.018
xr = -X / 2 + 0.052
sheet_kg = 600 * t * X * Y
board = [(xr + 0.113 + 0.228, -0.10, 0.02, 1.5)]
def pads(ends=("front", "rear"), ys=(-0.25, 0.25), inset=0.02):
    return [(sx * (X / 2 - inset), y) for sx, nm in ((1, "front"), (-1, "rear")) if nm in ends for y in ys]
P4 = pads()
R["K5_baseline"] = run_support("K5", X, Y, t, sheet_kg, (xr, -0.10), P4, board)
show("K5 as specified (4 pads) - reproduces the design agent's 'at most 106 N per clamp'", R["K5_baseline"], 500)
# ---- N-1: one clamp lost (slipped, forgotten, loosened); both pads of the far edge matter, so drop one rear pad / one front pad
for lab, idx in (("rear-left clamp missing", 2), ("front-left clamp missing", 0)):
    rows = run_support("K5 N-1", X, Y, t, sheet_kg, (xr, -0.10), P4, board, fail=(idx,))
    R["K5_N-1 " + lab] = rows
    show("K5 N-1: " + lab, rows, 500)
# ---- hand-tight clamp reality: required pull vs clamps with only 150 N (typical 100 mm hand-tight steel C-clamp 100-300 N)
# ---- no rear access (desk against a wall): front pads only
rows = run_support("K5 front only", X, Y, t, sheet_kg, (xr, -0.10), pads(("front",)), board)
R["K5_front_only"] = rows; show("K5 with NO rear access (wall): 2 front clamps only", rows, 500)
rows = run_support("K5 rear only", X, Y, t, sheet_kg, (xr, -0.10), pads(("rear",)), board)
R["K5_rear_only"] = rows; show("K5 with front clamps missing (rear only)", rows, 500)

# ---- K4b on a LOOSE bench board: 250 x 250 x 12 plate (0.45 kg) on a bench board of size B x B2 x 18 (plate centred on it, 45 mm pan offset as built)
print("== K4b plate bolted to a bench board that is NOT fixed (free tipping SF of plate+board, sets as design agent; SF 1 = lift-off)")
R["loose_bench"] = {}
for (bx, by) in ((0.30, 0.30), (0.60, 0.40), (0.60, 0.60), (0.80, 0.80), (1.2, 0.6)):
    kg = 600 * 0.018 * bx * by + 0.45
    xr_b = 0.125 - 0.045                      # pan axis 45 mm from the front edge of the plate; plate centred on the board
    rows = run_support("bench", bx, by, 0.030, kg, (xr_b, 0.0), [], ())
    R["loose_bench"][f"{bx}x{by}"] = {k: v["free_tip_SF"] for k, v in rows.items()}
    print(f"   board {bx*1e3:.0f} x {by*1e3:.0f} mm ({kg:.1f} kg): " + "  ".join(f"{k.split(' ')[0]} {k.split(' ',1)[1][:12]} {v['free_tip_SF']:.2f}" for k, v in rows.items()))

# ---- base-to-plate bolt chain: 2 x M5 through the base slots, 14 mm behind the pan axis, +-39.6 mm across; base footprint x -61..+26, y +-55 (drawing base_plate.svg)
print("== base-to-plate chain (2 x M5 at x=-14 mm, y=+-39.6 mm; footprint x -61..+26, y +-55 mm; arm weight inside the wrench; base 0.147 kg)")
bolts = [(-0.014, -0.0396), (-0.014, 0.0396)]
ed = rect_edges(-0.061, 0.026, -0.055, 0.055, 0.0)
rest_b = restoring([(0, 0, 0.03, BASE_KG)], ed)
lev_b = pad_levers(bolts, ed)
R["base_bolts"] = {}
for k, (F, M) in W.items():
    over = overturn(F, M, (0.0, 0.0, ZO), {e: (P, a) for e, (P, a, n) in ed.items()})
    out = {}
    for e in ed:
        need = max(0.0, over[e] - rest_b[e]); L = lev_b[e]
        if need == 0: out[e] = 0.0; continue
        sel = L > 0.5 * L.max(); out[e] = need / L[sel].sum() if sel.any() else np.inf
    e = max(out, key=out.get)
    R["base_bolts"][k] = dict(T_per_bolt_N=out[e], edge=e, over=over[e])
    print(f"   {k:30s} worst edge {e:6s} overturning {over[e]:5.1f} N.m -> tension per M5 bolt {out[e]:6.0f} N (SF 1: no safety factor applied)")
json.dump(R, open(OUT / "rt_sheet.json", "w"), indent=1, default=float)
