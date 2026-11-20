"""The re-centring acceptance gate (issues #112, #128), from play_game logs.  python jadoube_gate.py LOG.json [LOG2.json ...]
Per grasped piece: error before/after (mm), toppled (tilt > 10 deg at rest), worsened (after > before + 0.5 mm). Bystanders (non-target pieces moved > 0.5 mm) are reported separately.
Gate at jaw mu 0.3: 0 toppled, 0 bystanders, 0 worsened, and >= 80 % of the truly displaced pieces (before >= 3 mm) end within 2 mm.  Exit 1 if it fails."""
import json, sys
rows = []
for f in sys.argv[1:]:
    d = json.load(open(f))
    for p in (d["plies"] if isinstance(d, dict) else d):
        for a in p.get("adjusts", []):
            if "err_before_mm" in a:
                rows.append(dict(ply=p["ply"], **a))
print(f"{'ply':>3} {'sq':>3} {'before':>7} {'after':>6} {'tilt':>5}  flags")
for r in rows:
    fl = [k for k in ("toppled", "worsened") if r[k]] + ([f"bystanders {r['bystanders']}"] if r["bystanders"] else []) + ([r["failed"][:50]] if r.get("failed") else [])
    print(f"{r['ply']:>3} {r['sq']:>3} {r['err_before_mm']:>7.1f} {r['err_after_mm']:>6.1f} {r['tilt_after_deg']:>5.1f}  {', '.join(fl)}")
hv = [r["hover"] for r in rows if r.get("hover")]
if hv:
    import statistics as st
    print(f"\nwrist hover look before the grasp ({len(hv)} looks; camera {hv[0]['wrist_cam']} at {hv[0]['wrist_cam_pos_in_body']} in its body: the MOUNT these numbers used): "
          f"estimate error before (the scan's aim) median {st.median(h['aim_err_mm'] for h in hv):.2f} mm, after (wrist) median {st.median(h['wrist_err_mm'] for h in hv):.2f} mm; applied {sum(bool(h['applied']) for h in hv)}/{len(hv)}")
top = sum(r["toppled"] for r in rows); wor = sum(r["worsened"] for r in rows); by = sum(1 for r in rows if r["bystanders"])
disp = [r for r in rows if r["err_before_mm"] >= 3.0]
# a piece re-centred more than once counts by its FIRST error before and LAST error after
first, last = {}, {}
for r in rows:
    first.setdefault((r["ply"], r["sq"]), r["err_before_mm"]); last[(r["ply"], r["sq"])] = r["err_after_mm"]
d3 = [k for k, v in first.items() if v >= 3.0]
ok2 = [k for k in d3 if last[k] <= 2.0]
frac = len(ok2) / len(d3) if d3 else float("nan")
print(f"\nj'adoubes {len(rows)} | toppled {top} | worsened {wor} | with bystanders moved {by} | truly displaced (>= 3 mm) {len(d3)}, ending within 2 mm {len(ok2)} ({frac:.0%})")
ok = top == 0 and by == 0 and wor == 0 and (not d3 or frac >= 0.8)
print("GATE:", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
