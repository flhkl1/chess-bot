"""Audit game traces with an arbiter taken from ANY ik-chess checkout (the arbiter is an offline audit tool, so it may be newer than the
pinned planner that generated the traces) and write <prefix>_arbiter.json = {violations, info, arbiter_commit} for the exporter.

  python audit_games.py --arbiter-root data/ikteach/arbiter_head --prefix chunk05/g010 chunk05/g011 ...
"""
import argparse
import json
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--arbiter-root", type=Path, required=True, help="dir with ik_chess/ and ARBITER_COMMIT.txt")
ap.add_argument("--prefix", type=Path, nargs="+", required=True)
a = ap.parse_args()
sys.path.insert(0, str(a.arbiter_root / "ik_chess"))
from ik_chess import arbiter  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
import rigsupport  # noqa: E402

commit = (a.arbiter_root / "ARBITER_COMMIT.txt").read_text().strip()
for pre in a.prefix:
    rigsupport.register_for(pre)
    V, info = arbiter.audit_trace(str(pre) + ".trace.npz", str(pre) + "_log.json")
    V += arbiter.audit_log(arbiter._load_log(str(pre) + "_log.json"))
    vs = [v.__dict__ | dict(article=v.article) for v in V]
    json.dump(dict(violations=vs, info=info, arbiter_commit=commit), open(str(pre) + "_arbiter.json", "w"), default=str)
    n_v = sum(v["severity"] == "violation" for v in vs)
    print(f"{pre.name}: {n_v} violations, {len(vs) - n_v} warnings; rules {sorted({v['rule'] for v in vs})}", flush=True)
