"""Merge search results into ik_chess/assets/imaging_poses.json and print the comparison tables.
Inputs: results/ik_chess/imaging_raw/*.json (old-format single-pose results) and results/ik_chess/restpose/raw/*.json (find_imaging_pose.py:
resting pose + comparison rows). An entry replaces any existing entry of the same arm (canonical name), square and border; every other
entry of the file is kept."""
import glob, json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.scene import arm_name

R = Path(__file__).resolve().parents[2]
F = R / "ik_chess/ik_chess/assets/imaging_poses.json"
tab = json.load(open(F)) if F.exists() else {}
rows = {}
cool_only = []
for f in sorted(glob.glob(str(R / "results/ik_chess/imaging_raw/*.json"))) + sorted(glob.glob(str(R / "results/ik_chess/restpose/raw/*.json"))) + sorted(glob.glob(str(R / "results/ik_chess/restpose/cool/*.json"))):
    try:
        v = json.loads(open(f).read().strip().splitlines()[-1])
    except Exception:
        continue
    if v.get("cool_only"):
        cool_only.append(v)
        continue
    for k in [k for k, e in tab.items() if arm_name(e["arm"]) == arm_name(v["arm"]) and abs(e["square"] - v["square"]) < 1e-6 and abs(e["border"] - v["border"]) < 1e-6]:
        del tab[k]
    ent = {k: v[k] for k in ("arm", "square", "border", "poses", "partly", "fully") if k in v}
    if v.get("cooldown"):
        ent["cooldown"] = {"0": v["cooldown"]["q"][0], "1": v["cooldown"]["q"][1]}
    if "gap" in v:
        ent["gap"] = v["gap"]
    tab[f"{v['arm']}|{v['square']*1000:.1f}|{v['border']*1000:.0f}"] = ent
    if "rows" in v:
        rows[(v["arm"], v["square"], v["border"])] = v
for v in cool_only:                      # cool-down poses are merged into the entry of the same layout (after the parking poses)
    for e in tab.values():
        if arm_name(e["arm"]) == arm_name(v["arm"]) and abs(e["square"] - v["square"]) < 1e-6 and abs(e["border"] - v["border"]) < 1e-6 and v.get("cooldown"):
            e["cooldown"] = {"0": v["cooldown"]["q"][0], "1": v["cooldown"]["q"][1]}
            e["cooldown_metrics"] = {k: v["cooldown"][k] for k in v["cooldown"] if k != "q"}
json.dump(tab, open(F, "w"), indent=1)
print("| arm | square mm | border mm | squares partly occluded | fully occluded |")
print("|---|---|---|---|---|")
for k, v in tab.items():
    print(f"| {v['arm']} | {v['square']*1000:.1f} | {v['border']*1000:.0f} | {v['partly']:.1f}% | {v['fully']:.1f}% |")
for (arm, sq, bd), v in rows.items():
    print(f"\n### {arm}, {sq*1000:.0f} mm squares, {bd*1000:.0f} mm border, gap {v.get('gap', 0)*1000:.0f} mm\n")
    print("| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | tau per joint pan,lift,elbow,wrist,roll (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for n, r in v["rows"].items():
        print(f"| {n} | {r['height']:.3f} | {r.get('tcp_z', 0):.3f} | {r.get('zmin', 0):.3f} | {r.get('radius', 0):.3f} | {r['tau_sum']:.2f} / {r['tau_max']:.2f} | {r.get('tau_joint', '')} | {r['trip']:.2f} | {r['hidden']} / {r['margin_px']:.0f} | {r['clear']*1000:.0f} | {r['stand']*1000:.0f} | {r['spring_F']:.1f} | "
              f"{r.get('limp_touch') or 'none'} / {r.get('limp_moved', 0):.2f} / {r.get('limp_settled')} | {'PASS' if r['ok'] else 'FAIL: ' + '; '.join(r['fails'][:2])} |")

for (arm, sq, bd), v in rows.items():
    c = v.get("cooldown")
    if c:
        print(f"\nCool-down pose, {sq*1000:.0f} mm squares / {bd*1000:.0f} mm border: robot 0 {[round(x, 3) for x in c['q'][0][:4]]}, robot 1 {[round(x, 3) for x in c['q'][1][:4]]}; height {c['height']:.3f} m; "
              f"servo-ON holding torque per joint (x stall) {c['tau_joint_servo_on']} (servos OFF there: no heat); power-off travel {c['limp_moved']:.2f} rad, touches {c['limp_touch'] or 'none'}, min clearance {c['limp_min_clear']*1000:.0f} mm; trip to ready {c['trip']:.2f} s")
