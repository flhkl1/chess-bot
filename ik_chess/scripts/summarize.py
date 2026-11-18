"""Print per-condition / per-move-type tables from results/ik_chess/eval/*.jsonl (success, knocks, error, time, failure phases).
python scripts/summarize.py [--md out.md]"""
import glob, json, sys
from collections import Counter, defaultdict
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[2]
rows = []
for f in sorted(glob.glob(str(ROOT / "results/ik_chess/eval/*.jsonl"))):
    for ln in open(f):
        try:
            r = json.loads(ln)
        except Exception:
            continue
        r["file"] = Path(f).stem
        r["arm_"] = r.get("arm") or ("stock" if r["cfg"]["square"] < 0.0325 else ("extended" if r["cfg"]["square"] < 0.044 else "long"))
        rows.append(r)


def wilson(k, n, z=1.96):
    if n == 0:
        return (float("nan"),) * 2
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


def cond(r):
    c = r["mode"] + ("+adjust" if r.get("adjust") else "") + (f" retry{r['retries_allowed']}" + ("" if r.get("restore") is False else " [LEGACY: state restore, not valid]") if r.get("retries_allowed") else "")
    if r.get("rot") or r.get("trans"):
        c += f" rot{r['rot']:g}/tr{r['trans']:g}"
    if r["cfg"]["piece_set"] != "kripner" or r["cfg"]["style"] != "walnut":
        c += " (diverse)"
    return c


out = []
groups = defaultdict(list)
for r in rows:
    groups[(r["arm_"], cond(r))].append(r)
out.append("| arm | condition | n | eventual success (retries continue from the real state) | 95% CI | first-try success | knock | 7.4 events | median err mm | mean time s | max tilt |")
out.append("|---|---|---|---|---|---|---|---|---|---|---|")
for (arm, c), rs in sorted(groups.items()):
    k = sum(r["ok"] for r in rs)
    lo, hi = wilson(k, len(rs))
    errs = [r["err_mm"] for r in rs if r["ok"] and np.isfinite(r["err_mm"])]
    kn = sum(1 for r in rs if r["knocked"])
    ft = sum(r.get("first_try_ok", r["ok"]) for r in rs)
    out.append(f"| {arm} | {c} | {len(rs)} | {k/len(rs)*100:.0f}% | {lo*100:.0f}-{hi*100:.0f}% | {ft/len(rs)*100:.0f}% | {kn} | {sum(r.get('n74', 0) for r in rs)} | {np.median(errs) if errs else float('nan'):.1f} | {np.mean([r['sim_s'] for r in rs]):.1f} | {max(r['max_tilt'] for r in rs):.0f} |")
out.append("")
out.append("Per move type (all conditions pooled, per arm):")
out.append("| arm | kind | n | success |")
out.append("|---|---|---|---|")
bk = defaultdict(list)
for r in rows:
    bk[(r["arm_"], r["kind"])].append(r)
for (arm, k), rs in sorted(bk.items()):
    out.append(f"| {arm} | {k} | {len(rs)} | {np.mean([r['ok'] for r in rs])*100:.0f}% |")
out.append("")
fails = Counter((r["arm_"], r.get("phase") or "knock") for r in rows if not r["ok"])
out.append("Failures by phase: " + ", ".join(f"{a}/{p}: {n}" for (a, p), n in sorted(fails.items())))
print("\n".join(out))
if len(sys.argv) > 2 and sys.argv[1] == "--md":
    open(sys.argv[2], "w").write("\n".join(out) + "\n")
