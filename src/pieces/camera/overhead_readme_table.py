"""Rewrite the mounting table in src/pieces/camera/README.md from overhead_validation.json. python overhead_readme_table.py"""
import json
from pathlib import Path

V = json.load(open("results/pieces/camera/overhead_validation.json"))
row = lambda a, s, b: next(r for r in V if r["arm"] == a and r["square_mm"] == s and r["border_mm"] == b)  # noqa: E731
L = ["| arm (gap to playing area) | square | lens (x, y, z) mm | tilt | stand setback | px/sq min | squares in 45-60 deg | lens to arm volume |", "|---|---|---|---|---|---|---|---|"]
for a in ("short", "extended", "long"):
    for s in (30.9, 35, 40, 45, 50, 57):
        r = row(a, s, 25); m = r["metrics"]; c = r["checks"]["arm"]
        L.append(f"| {a} ({r['base_dist_mm']:.0f} mm) | {s:g} | ({r['eye_mm'][0]:.0f}, {r['eye_mm'][1]:.0f}, {r['eye_mm'][2]:.0f}) | {r['tilt_deg']:.0f} deg | {c['setback_mm']:.0f} mm | {m['px_min']:.0f} | {100 * m['frac_in_band']:.0f}% | {c['lens_to_keepout_mm']:.0f} mm |")
p = Path("src/pieces/camera/README.md"); t = p.read_text()
i = t.index("| arm (") ; j = t.index("### How to mount")
t = t[:i] + "\n".join(L) + "\n\n" + t[j:]
n = len(V)
t = t.replace(t[t.index("Validation (72 configurations"):t.index("Deck: [results/pieces/camera/feh/]")], f"Validation ({n} configurations: squares 30.9, 35, 40, 45, 50, 57 mm x borders 10, 25, 40, 50 mm x arms short, extended, long; `overhead_pose_validate.py`): whole board plus border in frame in {sum(r['checks']['whole_board_in_frame'] for r in V)}, squares hidden at the imaging pose in {sum(1 for r in V if (r['checks']['imaging_occlusion'] or {{}}).get('hidden_squares'))} configurations, at least 40 px per square in {sum(r['checks']['px_ok'] for r in V)}/{n}, mount height at most 700 mm in {sum(r['checks']['height_ok'] for r in V)}/{n}. ")
p.write_text(t)
print("ok", n)
