"""Collects the FE / hand-calculation JSONs into the PASS/FAIL markdown tables used by docs/STRUCTURAL_VERIFICATION.md (written to results/structural/tables.md).

Targets: safety factor >= 3 for sustained loads (gravity, spring: PLA creeps), >= 2 for transient / fault loads (servo stall, hand force).
In-plane SF = 45 MPa / (99.9th-percentile max principal stress of the shell material); layer SF = 1 / sqrt((sigma_zz/15)^2 + (tau/9)^2) (50% knock-down of 30 / 18 MPa)."""
from __future__ import annotations

import glob
import json
from pathlib import Path

from common import RESULTS

SUSTAINED = ("static_far_spring", "static_horiz_spring", "static_scanworst_spring", "static_scanworst_fore_spring")


def target(case):
    return 3.0 if case in SUSTAINED else 2.0


def link_table(fn, label):
    d = json.load(open(fn)); rows = []
    for n, c in d["cases"].items():
        if n == "static_far_nospring":
            continue
        reg = c["regions"]; t = target(n)
        inp = min(v["sf_inplane_p1"] for v in reg.values()); lay = min(v["sf_layer"] for v in reg.values())
        wi = min(reg, key=lambda r: reg[r]["sf_inplane_p1"]); wl = min(reg, key=lambda r: reg[r]["sf_layer"])
        ok = inp >= t and lay >= t
        rows.append(f"| {label} | `{n}` | {'sustained' if n in SUSTAINED else 'transient'} | {t:.0f} | {inp:.1f} ({wi}) | {lay:.1f} ({wl}) | **{'PASS' if ok else 'FAIL'}** |")
    return rows


if __name__ == "__main__":
    out = ["| link | case | class | target SF | in-plane SF (region) | layer SF (region) | verdict |", "|---|---|---|---|---|---|---|"]
    for f, lab in sorted(glob.glob(str(RESULTS / "fe" / "*_PLA*.json"))) and [(x, Path(x).stem) for x in sorted(glob.glob(str(RESULTS / "fe" / "*_PLA*.json")))]:
        out += link_table(f, lab)
    (RESULTS / "tables.md").write_text("\n".join(out) + "\n"); print("\n".join(out))
