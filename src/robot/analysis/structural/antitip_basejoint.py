"""Loads on the base-to-plate joint (red-team finding 4, issue #61): the base footprint (87 x 110 mm, x -61 ... +26, y +-55 mm about the pan axis, from the MJCF base
meshes) bolted down with 2 bolts (kit, assumed 14 mm behind the pan axis and y +-40, positions unverified) or 4 bolts at the footprint corners.  Same wrench model and cases as the
plate hold-downs (SF 2, 1.5 faults); work set = TCP <= 250 mm.  Results are the loads for the structural FE of the printed base (a3dbc...) and the print-kit adapter (a2f04...)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_fix as sf                 # noqa: E402
import antitip_rt as rt                    # noqa: E402
from common import RESULTS                 # noqa: E402

OUT = RESULTS / "stability"


def main():
    fol, led, robot, Z = rt.sets(); R = {}
    X, Y, cx = 0.087, 0.110, -0.0175                  # footprint centre 17.5 mm behind the pan axis
    def mk(holds):
        return sf.Sheet(X, Y, 0.002, 0.02, [dict(x=-cx, y=0.0, yaw=0.0)], robot, (), holds, 0.3)
    kit = [dict(x=-0.014 - cx, y=y, cap_pull=8000.0, cap_lat=8000.0) for y in (-0.04, 0.04)]
    four = [dict(x=sx * 0.0355, y=sy * 0.047, cap_pull=8000.0, cap_lat=8000.0) for sx in (-1, 1) for sy in (-1, 1)]
    for nm, holds in (("kit: 2 x M5, 14 mm behind the pan axis, y +-40 (positions unverified)", kit), ("4 bolts at the footprint corners (x +-35.5, y +-47 about its centre)", four)):
        sh = mk(holds); R[nm] = {}
        print("==", nm)
        for who, d in (("follower", fol), ("leader", led)):
            for cn, (W, SFt) in d.items():
                r = sf.assess(sh, [(0, W)], SFt); h = r["holds"]
                R[nm][f"{who}: {cn}"] = dict(SF_target=SFt, pull_per_bolt_N=h["req_pull_per_fastener_N"], shear_per_bolt_N=h["req_shear_per_fastener_N"])
                print(f"   {who:8s} {cn[:58]:58s} SF {SFt}: pull/bolt {h['req_pull_per_fastener_N']:6.0f} N  shear/bolt {h['req_shear_per_fastener_N']:5.0f} N")
    json.dump(R, open(OUT / "antitip_basejoint.json", "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
