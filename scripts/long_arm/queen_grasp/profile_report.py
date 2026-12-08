"""Queen vs king (and the rest): the camera-measured 1 mm width profile (calib/piece_profiles.json instances), the 5 mm
radius samples the planner uses, the grasp band the chooser picks, the pad stand-off (rg_plan), and the centre of mass of a
uniform solid of revolution.  python scripts/long_arm/queen_grasp/profile_report.py"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess"))
from ik_chess.geometry import PIECE_SETS, register_piece_profiles  # noqa: E402
from ik_chess.grasp_height import choose_all, profile_samples  # noqa: E402
from ik_chess.pieces import radius_at  # noqa: E402

prof = json.loads((ROOT / "calib" / "piece_profiles.json").read_text())
pset = register_piece_profiles(ROOT / "calib" / "piece_profiles.json")
inst = {v["type"]: v for v in prof["instances"].values()}
CHOSEN = {"king": 37.5, "queen": 27.5, "rook": 20.0, "bishop": 22.5, "knight": 17.5, "pawn": 22.5}     # the rig's printed choice
out = {}
for t in ("queen", "king", "bishop", "rook", "pawn"):
    w = np.array([np.nan if x is None else x for x in inst[t]["width_mm"]], float)
    z = np.arange(1, len(w) + 1, dtype=float)                  # measure_pieces: widths[i] is at z = i + 1 mm
    r = w / 2.0
    a = np.pi * r ** 2
    com = float(np.nansum(a * z) / np.nansum(a))              # uniform solid of revolution, 1 mm slices
    vol = float(np.nansum(a))
    base_vol = float(np.nansum(a[z <= 10]))
    gh = CHOSEN[t]
    zs = np.arange(gh, inst[t]["height_mm"], 3.0)
    up = max(radius_at(t, zz / 1000.0, 1.0, pset) for zz in zs) * 1000.0
    rg = radius_at(t, gh / 1000.0, 1.0, pset) * 1000.0
    rg_plan = max(rg, up + 2.0)
    # contact span: heights within 0.3 mm (radius) of the widest point under a pad centred at gh, for a 4 / 8 / 12 mm pad
    spans = {}
    for e in (4, 8, 12):
        sel = (z >= gh - e / 2) & (z <= gh + e / 2)
        rr = r[sel]
        top = np.nanmax(rr)
        touch = z[sel][rr >= top - 0.3]
        spans[e] = dict(widest_mm=round(2 * top, 1), at_mm=touch.tolist())
    out[t] = dict(h_mm=inst[t]["height_mm"], com_uniform_mm=round(com, 1), base_share=round(base_vol / vol, 2), grasp_mm=gh,
                  grip_above_com_mm=round(gh - com, 1), r_grip_planner_mm=round(rg, 2), r_above_max_mm=round(up, 2), rg_plan_mm=round(rg_plan, 2),
                  moving_jaw_push_mm=round(rg_plan - rg + 2.8, 1), pad_contact=spans)
    print(f"\n{t}: h {inst[t]['height_mm']} mm, COM (uniform) {com:.1f} mm, grip {gh} mm ({gh - com:+.1f} over the COM)")
    print("  width (mm) by height: " + " ".join(f"{int(zz)}:{ww:.1f}" for zz, ww in zip(z, w)))
    print(f"  planner radius at the grip {rg:.2f} mm; widest above it {up:.2f} mm -> stand-off radius {rg_plan:.2f} mm; the moving jaw pushes the piece ~{rg_plan - rg + 2.8:.1f} mm before it reaches the fixed pad (not fixed-pad-first)")
    for e, s in spans.items():
        print(f"  {e:2d} mm pad centred at {gh}: widest {s['widest_mm']} mm, touched (within 0.3 mm) at z = {s['at_mm']}")
(ROOT / "results" / "queen_grasp_1207").mkdir(parents=True, exist_ok=True)
(ROOT / "results" / "queen_grasp_1207" / "profile_report.json").write_text(json.dumps(out, indent=1))
