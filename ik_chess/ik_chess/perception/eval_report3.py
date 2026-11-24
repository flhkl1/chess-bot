import json, sys
import numpy as np
rs = json.load(open(sys.argv[1]))
def ci(k, n):
    if n == 0: return "  n/a  "
    p = k / n; se = np.sqrt(p * (1 - p) / n)
    return f"{100 * p:5.1f}+-{196 * se:3.1f}"
print("exact rate AMONG DECLARED (conf >= 0.99), 95% binomial half-width; declared%, path p50 s")
print("kind      s   plnr | PRODUCT                    | HIER (s known)             | HIER0 (s assumed 0)")
for r in sorted(rs, key=lambda r: (r["kind"], r["cfg"]["s"], r["cfg"]["planner"])):
    f = lambda x: f"{ci(round((x['exact_declared'] or 0) * x['n_declared']), x['n_declared'])} ({x['n_declared']:3d}, {100 * x['declared']:3.0f}%, {x['path_p50'] or 0:4.1f}s)"
    print(f"{r['kind']:9s} {r['cfg']['s']:.1f}  {r['cfg']['planner']}   | {f(r['prod'])} | {f(r['hier'])} | {f(r['hier0'])}")
print("\nReliability pooled over planners (all steps): confidence bin -> n, mean conf, exact rate")
for kind in ("legal", "arbitrary"):
    for s in (0.0, 0.3, 0.6):
        for rule in ("prod", "hier", "hier0"):
            acc = {}
            for r in rs:
                if r["kind"] != kind or r["cfg"]["s"] != s: continue
                for lo, hi, n, ex, mc in r[rule]["reliability"]:
                    if n: a = acc.setdefault((lo, hi), [0, 0.0, 0.0]); a[0] += n; a[1] += n * mc; a[2] += n * ex
            row = "  ".join(f"[{lo:.2f},{min(hi,1):.2f}) n={int(a[0]):5d} conf={a[1] / a[0]:.3f} exact={a[2] / a[0]:.3f}" for (lo, hi), a in sorted(acc.items()) if a[0] >= 30)
            print(f"{kind:9s} s={s:.1f} {rule:5s} {row}")
