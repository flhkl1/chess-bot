"""#468: replay every Dec-3 real-arm run through the CURRENT sim servo and print real vs sim joint / tip tracking error.
usage (from ik_chess/):  python scripts/real_vs_sim_tracking.py RUNDIR [RUNDIR ...]   (IK_SERVO etc. in the environment select the sim servo)
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np  # noqa: E402

from ik_chess import realtrack as R  # noqa: E402

out = {}
for d in sys.argv[1:]:
    run = R.load_run(d)
    q, srv = R.replay_in_sim(run["cmd"], arm=__import__("os").environ.get("REPLAY_ARM", "long"), start=run["meas"][0], contacts=__import__("os").environ.get("REPLAY_CONTACTS", "1") == "1")
    c = R.compare(run, q, srv)
    name = Path(d).name
    print(f"== {name}  {len(run['t'])} ticks, {run['t'][-1] - run['t'][0]:.0f} s")
    print("joint   real(cmd-meas) mean/rms/p95/max deg      sim(cmd-sim) mean/rms/p95/max deg      gap(sim-meas) rms deg")
    for j in R.JOINTS:
        f = lambda s: "/".join(f"{v:6.2f}" for v in s)
        print(f"{j:6s}  {f(c['real'][j])}   {f(c['sim'][j])}   {c['gap'][j][1]:6.2f}")
    print("tip mm: " + "  ".join(f"{k}={v:.1f}" for k, v in c["tip"].items()))
    for ph in sorted(set(run["phase"])):
        m = run["phase"] == ph
        if m.sum() < 25:
            continue
        ts = c["tip_series"]
        print(f"   phase {ph:9s} n={int(m.sum()):5d}  tip real {ts['real'][m].mean():5.1f}  sim {ts['sim'][m].mean():5.1f}  gap(sim vs meas) {ts['gap'][m].mean():5.1f} mm")
    out[name] = {k: v for k, v in c.items() if k != "tip_series"}
print(json.dumps(out))
