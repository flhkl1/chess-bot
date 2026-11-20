"""The re-centring acceptance gate (issues #112, #128), from play_game logs.
   python jadoube_gate.py LOG.json [LOG2.json ...] [--square-mm 57] [--trigger-frac 0.10] [--target-mm 3.5]
Per grasped piece: error before/after (mm), toppled (tilt > 10 deg at rest), worsened (after > before + 0.5 mm). Bystanders (non-target pieces moved > 0.5 mm) are separate.
Rationale for the numbers (measured, jaw mu 0.3): the scan's error vs truth is median 2.0 mm / p95 4.5 mm, the normal-move placement p95 is 3.3-4.3 mm (release agent), and the
game's own start scatter is +-10 % of a square. So: TRIGGER = 10 % of the square side (5.7 mm at 57 mm, scales with the square), and the TARGET is the normal placement p95
(3.5 mm until the merged code's number is in), not a tighter figure the robot never achieves anywhere else.
Gate: 0 toppled, 0 bystanders, 0 worsened, and >= 80 % of the truly displaced pieces (error before >= trigger) end within the target. Exit 1 if it fails.
Also reports the wrist hover look's estimate error (flag if its p95 exceeds 1.5 mm) and the mount (camera) the numbers used."""
import json, sys


def arg(name, default):
    return float(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default


def main():
    sq_mm, frac, target = arg("--square-mm", 57.0), arg("--trigger-frac", 0.10), arg("--target-mm", 3.5)
    trig = frac * sq_mm
    files = [a for i, a in enumerate(sys.argv[1:], 1) if not a.startswith("--") and not sys.argv[i - 1].startswith("--")]
    rows, dlog = [], []
    for f in files:
        d = json.load(open(f))
        dlog += d.get("displaced", []) if isinstance(d, dict) else []
        for p in (d["plies"] if isinstance(d, dict) else d):
            for a in p.get("adjusts", []):
                if "err_before_mm" in a:
                    rows.append(dict(ply=p["ply"], **a))
    print(f"trigger {trig:.1f} mm ({frac:.0%} of {sq_mm:g} mm), target {target:g} mm")
    print(f"{'ply':>3} {'sq':>3} {'before':>7} {'after':>6} {'tilt':>5}  flags")
    for r in rows:
        fl = [k for k in ("toppled", "worsened") if r[k]] + ([f"bystanders {r['bystanders']}"] if r["bystanders"] else []) + ([r["failed"][:60]] if r.get("failed") else []) + ([r["note"]] if r.get("note") else [])
        print(f"{r['ply']:>3} {r['sq']:>3} {r['err_before_mm']:>7.1f} {r['err_after_mm']:>6.1f} {r['tilt_after_deg']:>5.1f}  {', '.join(fl)}")
    hv = [r["hover"] for r in rows if r.get("hover")]
    if hv:
        import numpy as np
        wr = np.array([h["wrist_err_mm"] for h in hv]); aim = np.array([h["aim_err_mm"] for h in hv])
        p95 = float(np.percentile(wr, 95))
        print(f"\nwrist hover look ({len(hv)} looks; camera {hv[0]['wrist_cam']} at {hv[0]['wrist_cam_pos_in_body']} in its body: the MOUNT these numbers used): estimate error before (scan aim) "
              f"median {np.median(aim):.2f} mm, after (wrist) median {np.median(wr):.2f} mm, p95 {p95:.2f} mm{'  ** wrist p95 > 1.5 mm: revisit **' if p95 > 1.5 else ''}; applied {sum(bool(h['applied']) for h in hv)}/{len(hv)}")
    top = sum(r["toppled"] for r in rows); wor = sum(r["worsened"] for r in rows); by = sum(1 for r in rows if r["bystanders"])
    first, last = {}, {}
    for r in rows:                                    # a piece re-centred more than once counts by its FIRST error before and LAST error after
        first.setdefault((r["ply"], r["sq"]), r["err_before_mm"])
        last[(r["ply"], r["sq"])] = r["err_after_mm"]
    if dlog:                                          # the scenario's own record of what it displaced (start mm, final true mm): a robot that adjusts nothing must FAIL, not pass vacuously
        disp = [x for x in dlog if x["start_mm"] >= trig]
        ok_ = [x for x in disp if x["final_mm"] <= target]
    else:
        disp = [k for k, v in first.items() if v >= trig]
        ok_ = [k for k in disp if last[k] <= target]
    frac_ok = len(ok_) / len(disp) if disp else float("nan")
    print(f"\nj'adoubes {len(rows)} | toppled {top} | worsened {wor} | with bystanders moved {by} | truly displaced (>= {trig:.1f} mm) {len(disp)}, ending within {target:g} mm {len(ok_)} ({frac_ok:.0%})")
    ok = top == 0 and by == 0 and wor == 0 and (not disp or frac_ok >= 0.8)
    print("GATE:", "PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


main()
