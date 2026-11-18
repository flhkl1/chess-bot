"""Write PARTS.md's table + the overview slide from parts_meta.json and the per-part estimates.
usage: make_tables.py <repo root>"""
import json, sys, pathlib, re
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
ROOT = pathlib.Path(__file__).resolve().parents[1]; REPO = pathlib.Path(sys.argv[1])
meta = json.load(open(ROOT/"tools/parts_meta.json")); est = json.load(open(ROOT/"slicer/estimates_per_part.json"))
def mins(t):
    h = re.search(r"(\d+)h", t); m = re.search(r"(\d+)m", t); return (int(h.group(1)) if h else 0)*60 + (int(m.group(1)) if m else 0)
def fmt(m): return f"{m//60}h {m%60:02d}m"
def row(k, pk):
    e = est[k][pk]
    if "time" not in e: return 0, 0.0, 0.0     # does not fit this printer: not counted
    return mins(e["time"]), e["filament_g"] + 0, e["support_g"]
def cell(e): return "does not fit" if "time" not in e else f"{e['time']}, {e['filament_g']:.0f} g ({e['support_g']:.0f})"
groups = {"MUST PRINT (test + long links, 2 arms)": ["Gauge_0", "Gauge_tight_1", "Upper_arm_SO101_plus140_spring", "Under_arm_SO101_plus150", "Rotation_Pitch_SO101_springpost"],
          "DEFAULT PRINT: wrist camera mount (#30)": ["wrist_hexnut_camera_mount"],
          "ALTERNATIVE: two-piece links for the MK3S+ / small beds (print instead of the one-piece upper arm and forearm)": [k for k in meta if meta[k]["status"].startswith("ALTERN")],
          "LEADER-ONLY stock parts (reuse the existing leader)": [k for k in meta if meta[k]["status"].startswith("LEADER")],
          "SPARE stock parts (reuse the current arm instead)": [k for k in meta if meta[k]["status"].startswith("SPARE")],
          "APPENDIX, NOT NEEDED: overhead mounts (existing overhead camera is kept)": [k for k in meta if k.startswith("overhead_")]}
lines = ["| # | Part (print file) | Qty | New / replaced / reused | Needed? | Material | X1C time, g (support g) | MK3S+ time, g (support g) |", "|---|---|---|---|---|---|---|---|"]
tot = {}
for g, keys in groups.items():
    for pk in ("bambu_x1c", "prusa_mk3s"):
        tot.setdefault(g, {})[pk] = [sum(row(k, pk)[i] * int(str(meta[k]["qty"])[0]) for k in keys) for i in range(3)]
    for k in keys:
        m = meta[k]; a = est[k]["bambu_x1c"]; b = est[k]["prusa_mk3s"]
        kind = ("NEW (replaces stock link)" if "plus125" in k else "test print" if k.startswith("Gauge") else "default add-on" if k.startswith("wrist") else "appendix, not needed" if k.startswith("overhead") else "stock, unchanged")
        lines.append(f"| {m['n']} | `{m['file']}`<br>{m['title']} | {m['qty']} | {kind} | {m['status'].split(' - ')[0].title()} | PLA | {cell(a)} | {cell(b)} |")
lines += ["", "| Group | X1C time | X1C filament | MK3S+ time | MK3S+ filament |", "|---|---|---|---|---|"]
for g in groups:
    t = tot[g]; lines.append(f"| {g} | {fmt(t['bambu_x1c'][0])} | {t['bambu_x1c'][1]:.0f} g | {fmt(t['prusa_mk3s'][0])} | {t['prusa_mk3s'][1]:.0f} g |")
(ROOT/"tools/parts_table.md").write_text("\n".join(lines)+"\n")
# ---- overview slide
fig = plt.figure(figsize=(14, 7.8), dpi=100); ax = fig.add_axes([0, 0, 1, 1]); ax.axis("off")
ax.text(0.02, 0.965, "Long SO-101 (+150 mm links): what to print at Supernode (Cory 246)", fontsize=20, fontweight="bold", va="top")
y = 0.92
ax.text(0.02, y, "Estimates: OrcaSlicer 2.5.1, PLA, 0.4 mm nozzle, 0.2 mm layers, 4 walls, 20% gyroid, tree supports.  Printers at Supernode: Bambu X1C, Prusa MK3S+.", fontsize=9.5, va="top"); y -= 0.045
cols = [0.02, 0.07, 0.40, 0.46, 0.70, 0.85]
for g, keys in groups.items():
    t = tot[g]
    ax.text(0.02, y, g, fontsize=11.5, fontweight="bold", va="top", color={"M": "#a02020", "D": "#a06a00", "S": "#555555", "A": "#888888", "L": "#3a7a3a", "T": "#3a9a5b"}.get(g[0], "#555555"))
    ax.text(0.58, y, f"total  X1C {fmt(t['bambu_x1c'][0])}, {t['bambu_x1c'][1]:.0f} g   |   MK3S+ {fmt(t['prusa_mk3s'][0])}, {t['prusa_mk3s'][1]:.0f} g", fontsize=10, va="top", family="monospace"); y -= 0.03
    for k in keys:
        m = meta[k]; a = est[k]["bambu_x1c"]; b = est[k]["prusa_mk3s"]
        ax.text(0.04, y, f"{m['n']:02d}  {m['title']}", fontsize=8.8, va="top"); ax.text(0.58, y, f"X1C {a.get('time','n/a'):>9}, {a.get('filament_g',0):4.0f} g   MK3S+ {b.get('time','no fit'):>9}, {b.get('filament_g',0):4.0f} g", fontsize=8.8, va="top", family="monospace"); y -= 0.0212
    y -= 0.008
ax.text(0.02, 0.02, "Totals count the two links twice (follower + leader, both required). Print ONE link first and check it. Reuse the current arm and leader for the rest.", fontsize=9, va="bottom")
out = REPO/"results/print_kit/feh"; out.mkdir(parents=True, exist_ok=True); fig.savefig(out/"00_overview.png"); (out/"captions").mkdir(exist_ok=True)
mt = tot["MUST PRINT (test + long links, 2 arms)"]
(out/"captions/00_overview.txt").write_text(
 "Overview: everything to print for the long (+150 mm) SO-101, and what is optional.\n"
 f"Must print (2 fit gauges + 3 long-arm parts x2 for follower AND leader): X1C {fmt(mt['bambu_x1c'][0])} and {mt['bambu_x1c'][1]:.0f} g of PLA; MK3S+ {fmt(mt['prusa_mk3s'][0])}.\n"
 "The wrist camera mount (#30) is a default print. Spare stock parts and the overhead mounts are not needed (existing overhead camera is kept).\n"
 "Estimates come from OrcaSlicer 2.5.1 and were not measured on the printers.\n")
print("\n".join(lines))
