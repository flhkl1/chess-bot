"""Friction validation report: g010, g013, g016 (same set, border, seeds, oracle on, scan off) at jaw mu 2.2 (the earlier runs) vs 0.4 vs 0.3.
Waits for the game jobs, runs the arbiter audit and touch metrics on the new traces as dibs jobs, then prints per game and mu: plies ok, first-try,
retries, rejections under the dataset filter (with reasons), unintended-drag count, placement error, the stopping failure, and every retry/slip
with its piece and phase (from the log's failed_attempts and the failure text).

  python mu_report.py --jobs 2805 2806 ... 
"""
import argparse
import json
import re
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

R = Path(__file__).resolve().parents[2]
D = R / "data" / "ikteach"
PY = "/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python"
sys.path.insert(0, str(R / "src" / "ikteach"))
from export_lerobot import accept  # noqa: E402

BASE = {"g010": "chunk05", "g013": "chunk05", "g016": "chunk06"}
ap = argparse.ArgumentParser()
ap.add_argument("--jobs", type=int, nargs="+", required=True)
a = ap.parse_args()


def state(j):
    m = re.search(r"queued|running|done|failed|cancelled", subprocess.run(["dibs", "show", str(j)], capture_output=True, text=True).stdout.splitlines()[0])
    return m.group(0) if m else "unknown"


while any(state(j) in ("queued", "running") for j in a.jobs):
    time.sleep(60)
print("games finished:", {j: state(j) for j in a.jobs}, flush=True)
pre = {}
for tag in ("mu04", "mu03"):
    for g in BASE:
        p = D / f"chunk10_{tag}" / g
        if (Path(str(p) + ".trace.npz")).exists():
            pre[(tag, g)] = p
ids = []
for (tag, g), p in pre.items():
    out = subprocess.run(["dibs", "submit", "--retry", "--cpus", "1", "--mem", "1800M", "--time", "5m", "--name", f"mu-audit-{tag}-{g}", "--", PY, str(R / "src/ikteach/audit_games.py"),
                          "--arbiter-root", str(D / "arbiter_head"), "--prefix", str(p)], capture_output=True, text=True).stdout
    ids.append(int(re.search(r"Job (\d+)", out).group(1)))
    out = subprocess.run(["dibs", "submit", "--retry", "--cpus", "1", "--mem", "1200M", "--time", "5m", "--name", f"mu-touch-{tag}-{g}", "--", PY, str(R / "src/ikteach/touch_games.py"),
                          "--ik-root", str(D / "pin/ik_chess"), "--prefix", str(p)], capture_output=True, text=True).stdout
    ids.append(int(re.search(r"Job (\d+)", out).group(1)))
while any(state(j) in ("queued", "running") for j in ids):
    time.sleep(30)


def stats(p):
    L = json.load(open(str(p) + "_log.json"))
    plies = L["plies"]
    v = json.load(open(str(p) + "_arbiter.json"))["violations"]
    t = json.load(open(str(p) + "_touch.json"))["plies"]
    pert = json.load(open(str(p) + "_perturb.json"))["plies"]
    rej = Counter()
    n_rej = 0
    for pl in plies:
        vs = [x for x in v if x.get("ply") == pl["ply"]]
        corr = bool(pl["retries"] or any(z.get("adjusted") for z in pl.get("adjusts", [])))
        r = accept(pl, vs, str(pl["ply"]) in pert, corr, touch=t.get(str(pl["ply"])))
        if r:
            n_rej += 1
            rej.update(r)
    err = [pl["err_mm"] for pl in plies if pl["err_mm"] == pl["err_mm"]]
    slips = []
    for pl in plies:
        for fa in pl.get("failed_attempts", []):
            slips.append((pl["ply"], pl["san"], str(fa)[:90]))
    c = sum(1 for x in t.values() for d in x["drag"] if d[2] == "c")
    last = None
    return dict(plies=len(plies), first_try=sum(1 for pl in plies if pl["first_try_ok"]), retries=sum(pl["retries"] for pl in plies), rejected=n_rej, reasons=dict(rej),
                unintended_drag=c, err_med=round(sorted(err)[len(err) // 2], 1) if err else None, err_max=round(max(err), 1) if err else None, slips=slips)


def stop_text(job):
    out = subprocess.run(["dibs", "logs", str(job)], capture_output=True, text=True).stdout
    f = [l for l in out.splitlines() if re.match(r"^\d+ \S+ \S+ FAIL", l)]
    return f[0][:200] if f else "none (ran to the cap)"


rows = {}
for g, d in BASE.items():
    rows[(g, "2.2")] = stats(D / d / g)
for (tag, g), p in pre.items():
    rows[(g, "0.4" if tag == "mu04" else "0.3")] = stats(p)
jobmap = dict(zip(a.jobs, [(t, g) for t in ("0.4", "0.3") for g in BASE]))
stops = {(g, t): stop_text(j) for j, (t, g) in jobmap.items()}
for g in BASE:
    for mu in ("2.2", "0.4", "0.3"):
        s = rows.get((g, mu))
        if not s:
            print(g, mu, "no result")
            continue
        print(f"{g} mu {mu}: plies ok {s['plies']} first-try {s['first_try']} retries {s['retries']} rejected {s['rejected']} {s['reasons']} unintended drags {s['unintended_drag']} placement err median {s['err_med']} max {s['err_max']} mm; stop: {stops.get((g, mu), '(earlier run)')}")
        for sl in s["slips"][:8]:
            print("      attempt", sl)
json.dump({f"{g}|{mu}": s for (g, mu), s in rows.items()}, open(D / "mu_report.json", "w"), indent=1, default=str)
