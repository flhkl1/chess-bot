"""Two-row layout, real shoulder-pan range (docs/SIMUL_RAIL.md section 3 and 6d; issue #202): point-IK feasibility of every square of one 57 mm board served from stops that hold k files each,
with the base turned 90 degrees to the rail and the pan limited to the team's CALIBRATED range of the nov21 follower (model-frame -114.9 .. +119.9 degrees, calib/lerobot/robots/so_follower/New.json
through ik_chess/real/driver.Units; the model's own range is +-110) minus the planner margin 2.5 degrees. Long arm, base 60 mm up, fide_c02, every piece type, tilt <= 15 degrees (matrix_check.point_ok).
Board near edge at gap g from the pan axis (default 100 mm); the stop sits at the group's mean file; the board is on one side (pan about +90) or the other (about -90), with the base yaw balancing the range.
  python pan_check.py OUT.json [--gap 0.100] [--riser 60]"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import matrix_check as MC  # noqa: E402
from ik_chess import arm as A  # noqa: E402

LO_REAL, HI_REAL, MARGIN = -114.9, 119.9, 2.5


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--gap", type=float, default=0.100); ap.add_argument("--riser", type=float, default=60.0); ap.add_argument("--square", type=float, default=0.057)
    a = ap.parse_args()
    MC.ARMS["long"] = "ext:140,150"
    ps = MC.resolve_set("fide_c02")
    A.LO[3] += np.deg2rad(MC.WRIST_MARGIN_DEG); A.HI[3] -= np.deg2rad(MC.WRIST_MARGIN_DEG)
    A.LO[0] = np.deg2rad(LO_REAL + MARGIN); A.HI[0] = np.deg2rad(HI_REAL - MARGIN)         # the calibrated range, inside the planner margin
    L, w, mo, gh = MC.build("long", "b57", ps, 0.10, a.riser * 1e-3)
    pan = np.asarray(w.kin.pan_xy, float)
    s, g = a.square, a.gap
    delta = (LO_REAL + HI_REAL) / 2                                                         # balance the two boards inside the range
    res = {}
    for k in (1, 2, 3, 4):
        groups = [list(range(i, min(i + k, 8))) for i in range(0, 8, k)]
        bad = []
        n = 0
        for grp in groups:
            xc = np.mean(grp)
            for f in grp:
                u = (f - xc) * s
                for rk in range(8):
                    d = g + (rk + 0.5) * s
                    r = float(np.hypot(u, d))
                    for side in (1, -1):                                                    # board at pan about +90 / -90 (base yaw balances the range)
                        for sgn in (1, -1):                                                 # the square is ahead of / behind the stop along the rail
                            ang = side * np.deg2rad(90.0) + np.deg2rad(delta) + sgn * side * np.arctan2(u, d)
                            xy = pan + r * np.array([-np.sin(ang), np.cos(ang)])
                            for t in MC.TYPES:
                                n += 1
                                ok, tilt = MC.point_ok(mo, w.kin, L, MC.TYPES[t], f"b_{t}_0", xy)
                                if not ok:
                                    bad.append(dict(files=grp, file=f, rank=rk, side=side, sgn=sgn, piece=t, pan_deg=round(float(np.rad2deg(ang)), 1)))
        res[f"{k}_files_per_stop"] = dict(stops=len(groups), cells=n, failing=len(bad), examples=bad[:6])
        print(k, len(groups), n, len(bad), flush=True)
    Path(a.out).write_text(json.dumps(dict(gap=g, riser_mm=a.riser, square=s, pan_limits_deg=[LO_REAL + MARGIN, HI_REAL - MARGIN], results=res), indent=1))


if __name__ == "__main__":
    main()
