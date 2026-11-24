"""Validation of a new pin at the new friction against the mu 2.2 baseline (old pin 23dd3023): g010, g013, g016 with the same set, border, seeds.
Waits for the game jobs, audits and touch-checks the new traces (dibs jobs), then prints per game: plies ok, first-try, retries, placement error
median/max, accept-filter rejections with reasons, unintended drags, the stopping failure, and every failed attempt with piece and phase.

  python val_report.py --dir val_pin5 --pin pin5 --jobs 3252 3253 3254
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
ap.add_argument("--dir", required=True)
ap.add_argument("--pin", required=True)
ap.add_argument("--jobs", type=int, nargs=3, required=True, help="game jobs for g010 g013 g016, in that order")
a = ap.parse_args()


def state(j):
    m = re.search(r"queued|running|done|failed|cancelled", subprocess.run(["dibs", "show", str(j)], capture_output=True, text=True).stdout.splitlines()[0])
    return m.group(0) if m else "unknown"


def wait(ids):
    while any(state(j) in ("queued", "running") for j in ids):
        time.sleep(60)


wait(a.jobs)
print("games finished:", {j: state(j) for j in a.jobs}, flush=True)
ids = []
for g in BASE:
    p = D / a.dir / g
    if not Path(str(p) + ".trace.npz").exists():
        continue
    for name, mem, cmd in (("audit", "1800M", [PY, str(R / "src/ikteach/audit_games.py"), "--arbiter-root", str(D / "arbiter_head"), "--prefix", str(p)]),
                           ("touch", "1200M", [PY, str(R / "src/ikteach/touch_games.py"), "--ik-root", str(D / a.pin / "ik_chess"), "--prefix", str(p)])):
        out = subprocess.run(["dibs", "submit", "--retry", "-p", "6", "--cpus", "1", "--mem", mem, "--time", "5m", "--name", f"val-{name}-{g}", "--"] + cmd, capture_output=True, text=True).stdout
        ids.append(int(re.search(r"Job (\d+)", out).group(1)))
wait(ids)


def stats(p):
    plies = json.load(open(str(p) + "_log.json"))["plies"]
    v = json.load(open(str(p) + "_arbiter.json"))["violations"]
    t = json.load(open(str(p) + "_touch.json"))["plies"]
    pert = json.load(open(str(p) + "_perturb.json"))["plies"]
    rej, n_rej = Counter(), 0
    for pl in plies:
        vs = [x for x in v if x.get("ply") == pl["ply"]]
        corr = bool(pl["retries"] or any(z.get("adjusted") for z in pl.get("adjusts", [])))
        r = accept(pl, vs, str(pl["ply"]) in pert, corr, touch=t.get(str(pl["ply"])))
        if r:
            n_rej += 1
            rej.update(r)
    err = sorted(pl["err_mm"] for pl in plies if pl["err_mm"] == pl["err_mm"])
    slips = [(pl["ply"], pl["san"], str(fa.get("phase")), str(fa.get("why"))[:70]) for pl in plies for fa in pl.get("failed_attempts", [])]
    return dict(plies=len(plies), first_try=sum(1 for pl in plies if pl["first_try_ok"]), retries=sum(pl["retries"] for pl in plies), rejected=n_rej, reasons=dict(rej),
                drags_c=sum(1 for x in t.values() for d in x["drag"] if d[2] == "c"), err_med=round(err[len(err) // 2], 1) if err else None, err_max=round(err[-1], 1) if err else None, slips=slips)


def stop(j):
    out = subprocess.run(["dibs", "logs", str(j)], capture_output=True, text=True).stdout
    f = [l for l in out.splitlines() if re.match(r"^\d+ \S+ \S+ FAIL", l)]
    return f[0][:190] if f else "none (ran to the cap)"


res = {}
for (g, d), j in zip(BASE.items(), a.jobs):
    for tag, p in (("mu 2.2 old pin", D / d / g), (f"mu 0.3 {a.pin}", D / a.dir / g)):
        if Path(str(p) + "_touch.json").exists():
            s = stats(p)
            res[f"{g}|{tag}"] = s
            print(f"{g} {tag}: plies ok {s['plies']} first-try {s['first_try']} retries {s['retries']} placement median {s['err_med']} max {s['err_max']} mm; rejected {s['rejected']} {s['reasons']}; unintended drags {s['drags_c']}; stop: {stop(j) if 'pin5' in tag or a.pin in tag else '(earlier run)'}")
            for sl in s["slips"][:10]:
                print("      failed attempt", sl)
json.dump(res, open(D / f"{a.dir}_report.json", "w"), indent=1, default=str)
