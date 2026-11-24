"""Old look vs new scenery (PR #102): same scene specs, same seeds, same pipeline. python metrology_scenery_delta.py OLD_DIR NEW_DIR [--out delta.json]
OLD_DIR / NEW_DIR hold metrology_eval.py outputs with the same file names (scene_profile files are ignored)."""
import glob
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrology_report as MR                                       # noqa: E402


def main():
    old, new = sys.argv[1], sys.argv[2]
    names = sorted(os.path.basename(f) for f in glob.glob(new + "/*.json") if "scene_profile" not in f and not os.path.basename(f).startswith(("w_", "nw_")))
    names = [n for n in names if os.path.exists(os.path.join(old, n))]
    O = MR.load([os.path.join(old, n) for n in names])
    N = MR.load([os.path.join(new, n) for n in names])
    out = dict(n_scenes=len(names), dims={}, board={})
    to, tn = MR.table(O), MR.table(N)
    for k in sorted(tn):
        if k in to:
            out["dims"][f"{k[0]}/{k[1]}"] = dict(old_median=to[k]["median"], new_median=tn[k]["median"], old_p95=to[k]["p95"], new_p95=tn[k]["p95"], old_bias=to[k]["bias"], new_bias=tn[k]["bias"])
    bo, bn = MR.board_table(O), MR.board_table(N)
    for k in bn:
        out["board"][k] = dict(old=bo[k], new=bn[k])
    json.dump(out, open(sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else "delta.json", "w"), indent=1)
    print(json.dumps({k: (round(v["old_median"], 2), round(v["new_median"], 2), round(v["old_p95"], 2), round(v["new_p95"], 2)) for k, v in out["dims"].items()}, indent=0))
    print(json.dumps(out["board"], indent=0, default=float)[:1500])


if __name__ == "__main__":
    main()
