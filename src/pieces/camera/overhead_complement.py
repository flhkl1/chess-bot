"""Fused proxy score with the NEW overhead pose: for each arm x square (border 25) run complement.py with the overhead pose from overhead_validation.json
and the arm in its imaging pose, then summarise. python overhead_complement.py VALIDATION.json OUTDIR OUT.json [procs]"""
import json
import os
import subprocess
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from complement_analyze import analyse
from overhead_pose import IMAGING_Q, PAN_Y, recommended_gap

PY = sys.executable
URDF = {a: str(HERE.parents[1] / "robot" / "arms" / f) for a, f in (("short", "so101_stock.urdf"), ("extended", "so101_extended.urdf"), ("long", "so101_ext125.urdf"))}
KING = lambda s: max(63.0, 1.67 * s)  # noqa: E731


def run(a):
    row, outdir = a
    arm, s, b = row["arm"], row["square_mm"], row["border_mm"]
    tag = f"{arm}_{s:g}_{b:g}"
    oj = Path(outdir) / f"pose_{tag}.json"
    json.dump(dict(eye_mm=[row["eye_mm"][0], row["eye_mm"][1] + PAN_Y, row["eye_mm"][2]], look_at_mm=[row["look_at_mm"][0], row["look_at_mm"][1] + PAN_Y, row["look_at_mm"][2]]), open(oj, "w"))   # geom frame: origin at the arm base
    env = dict(os.environ, ARM="extended", ARM_EXT_URDF=URDF[arm], BOARD_CELL=str(s), BOARD_NEAR=str(recommended_gap(arm, b) + PAN_Y), BOARD_BORDER=str(b), KING_MM=str(KING(s)),
               OVERHEAD_JSON=str(oj), IMAGING_Q=json.dumps(IMAGING_Q[arm]))
    npz = Path(outdir) / f"comp_{tag}.npz"
    subprocess.run([PY, str(HERE / "complement.py"), "--out", str(npz), "--elevs", "45:50:5", "--azs", "45,315", "--n-pos", "60", "--procs", "1"], env=env, check=True, stdout=subprocess.DEVNULL, cwd=os.getcwd())
    o = analyse([str(npz)])
    best = max(o["diag"].items(), key=lambda kv: kv[1]["J"] if kv[1]["lens_clear"] >= 60 else -1)
    return tag, dict(arm=arm, square_mm=s, border_mm=b, overhead_inframe=o["overhead"]["inframe"], J_overhead=o["overhead"]["J"], best_diag=best[0], J_fused=best[1]["J"], diag_lens=best[1]["lens"], diag_clear=best[1]["lens_clear"], cover70=best[1]["cover70"])


if __name__ == "__main__":
    rows = [r for r in json.load(open(sys.argv[1])) if r["border_mm"] == 25 and r["square_mm"] in (30.9, 45, 57)]
    Path(sys.argv[2]).mkdir(parents=True, exist_ok=True)
    with Pool(int(sys.argv[4]) if len(sys.argv) > 4 else 3) as p:
        res = dict(p.map(run, [(r, sys.argv[2]) for r in rows], chunksize=1))
    json.dump(res, open(sys.argv[3], "w"), indent=1)
    print(len(res), "done")
