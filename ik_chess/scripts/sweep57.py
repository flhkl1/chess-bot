"""Placement-margin sweep for ONE piece set on the regulation 57 mm board (issue #146, coordinator request).
    python sweep57.py ARM SET OUT.json --raises 5.5,20,40,60,80 [--borders 25,40,50] [--rstep 0.005]
ARM: stock | long | ext:A,B (any custom extension in mm).  Pieces are the set's real size, never scaled.
For each base riser height (mm above the board top plane... the arm base above the table) the radial reach band of every piece type is measured (point IK, tilt <= 15 deg, wrist >= 3 deg
inside the model's stop, grasp height from the planner's chooser); then, for each border width, the near gap g (pan axis -> near board edge, >= border + 50 mm) that maximises the
margin = min over squares and piece types of the distance of the square centre's radius from the band edge.  The full margin-vs-gap curve is kept."""
import argparse, json, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import matrix_check as M  # noqa: E402


def curve(arm, board, pset, raise_m, bands, w, border):
    pan = np.asarray(w.kin.pan_xy, float)
    M.BOARDS[board]["border"] = border
    out = {}
    for g in np.arange(0.030, 0.320, 0.005):
        L = M.make_layout(arm, board, pset, float(g), raise_m)
        ge = round(max(float(g), L.border + 0.05), 4)
        worst = 1e9
        for sq in M.SQUARES:
            r = float(np.linalg.norm(np.asarray(L.square_xy(sq), float) - pan))
            for t, bd in bands.items():
                if bd is None:
                    worst = -1e9
                    break
                worst = min(worst, r - bd[0], bd[1] - r)
        out[ge] = max(worst, out.get(ge, -1e9))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("arm"), ap.add_argument("set"), ap.add_argument("out")
    ap.add_argument("--board", default="b57")
    ap.add_argument("--raises", default="5.5,20,40,60,80")
    ap.add_argument("--borders", default="25,40,50")
    ap.add_argument("--rstep", type=float, default=0.005)
    a = ap.parse_args()
    if a.arm not in M.ARMS:
        M.ARMS[a.arm] = a.arm if a.arm.startswith("ext:") else a.arm
    pset = M.resolve_set(a.set)
    from ik_chess import arm as A
    A.LO[3] += np.deg2rad(M.WRIST_MARGIN_DEG)
    A.HI[3] -= np.deg2rad(M.WRIST_MARGIN_DEG)
    rec = dict(arm=a.arm, set=a.set, board=a.board, rows=[])
    for rz in [float(x) for x in a.raises.split(",")]:
        t0 = time.time()
        try:
            L0, w0, mo0, gh = M.build(a.arm, a.board, pset, 0.10, rz * 1e-3)
        except M.PieceSetDoesNotFit as e:
            rec["status"] = "does_not_fit"; rec["message"] = str(e); break
        bands = M.radial_bands(L0, w0, mo0, a.rstep)
        row = dict(raise_mm=rz, king_mm=round(L0.piece_height("king") * 1000, 1), grasp_heights_mm={t: round(v["height_m"] * 1000, 1) for t, v in gh.items()},
                   unmeasured_top=[t for t, v in gh.items() if v["unmeasured_top"]],
                   bands_mm={t: (None if b is None else [round(b[0] * 1000), round(b[1] * 1000)]) for t, b in bands.items()}, borders={})
        for bw in [float(x) for x in a.borders.split(",")]:
            c = curve(a.arm, a.board, pset, rz * 1e-3, bands, w0, bw * 1e-3)
            best = max(c, key=lambda g: c[g])
            ok = [g for g in c if c[g] > 0]
            row["borders"][str(int(bw))] = dict(best_gap_mm=round(best * 1000, 1), margin_mm=round(c[best] * 1000, 1), window_mm=[round(min(ok) * 1000), round(max(ok) * 1000)] if ok else None,
                                                  curve_mm={str(round(g * 1000)): round(v * 1000, 1) for g, v in sorted(c.items())})
        row["seconds"] = round(time.time() - t0)
        rec["rows"].append(row)
        Path(a.out).write_text(json.dumps(rec))
        print(rz, {k: v["margin_mm"] for k, v in row["borders"].items()}, row["bands_mm"]["K"], flush=True)
        del w0, mo0
    Path(a.out).write_text(json.dumps(rec))


main()
