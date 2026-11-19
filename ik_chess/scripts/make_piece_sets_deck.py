"""Builds results/piece_sets/feh/ (ordered, captioned slideshow) from results/piece_sets/{renders,summary.json,king_sweep.json}."""
import json, shutil, sys
from pathlib import Path
import cv2, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import piece_sets as ps
R = Path(__file__).resolve().parents[2] / "results" / "piece_sets"
F = R / "feh"; C = F / "captions"
shutil.rmtree(F, ignore_errors=True); C.mkdir(parents=True)
cap = lambda n, t: (C / f"{n}.txt").write_text(t)
summ = json.load(open(R / "summary.json"))

# 01 dimensions
fig, ax = plt.subplots(figsize=(15, 6.5))
sets = ["fide_c02"] + [k for k in ps.SPECS if k != "fide_c02"]
order = sorted(sets, key=lambda n: -ps.SPECS[n]["pieces"]["K"]["h"])
w = 0.8 / len(order)
cols = plt.cm.tab20(np.linspace(0, 1, len(order) + 1))
for i, n in enumerate(order):
    hs = [ps.SPECS[n]["pieces"][L]["h"] for L in "KQRBNP"]
    ax.bar(np.arange(6) + i * w, hs, w, label=f"{n} (sq {ps.SPECS[n]['square_mm']:g})", color=cols[i])
ax.bar([0], [0])
for j, (L, h) in enumerate(zip("KQRBNP", (116.2, 105.7, 70.5, 100, 87.4, 62.6))):
    ax.hlines(h, j - 0.05, j + 0.85, colors="k", linestyles="--", lw=1.2)
ax.text(5.2, 118, "dashed: the sim's old x1.84 set (116 mm king)", fontsize=9)
ax.set_xticks(np.arange(6) + 0.4); ax.set_xticklabels(["king", "queen", "rook", "bishop", "knight", "pawn"])
ax.set_ylabel("height (mm)"); ax.legend(fontsize=7, ncol=2); ax.set_title("Piece heights of the 11 sets (published or estimated, see docs/PIECE_SETS.md)")
plt.tight_layout(); plt.savefig(F / "01_heights.png", dpi=110); plt.close()
cap("01_heights", "11 sets from a 50 mm Bauhaus king to a 112 mm luxury king. FIDE C.02 nominal is 95/85/70/60/55/50 mm. The sim's old x1.84 Kripner set (dashed) has a 116 mm king and a 71 mm rook: 22% over the FIDE king.")

# 02-03 lineups, 04 scene views
def montage(names, out, cols=2, size=(960, 540)):
    ims = [cv2.resize(cv2.imread(str(R / "renders" / f"{n}_lineup.png")), size) for n in names]
    while len(ims) % cols:
        ims.append(np.zeros_like(ims[0]))
    cv2.imwrite(str(F / out), np.vstack([np.hstack(ims[i:i + cols]) for i in range(0, len(ims), cols)]), [cv2.IMWRITE_JPEG_QUALITY, 90])
montage(["polyhaven_staunton_57", "fide_c02", "uscf_regulation", "wood_war_admiral_44"], "02_lineup_staunton.jpg")
cap("02_lineup_staunton", "Same camera, same real scale (1080p EGL, arms hidden). Top: the old x1.84 set (116 mm king) vs FIDE nominal 95 mm. Bottom: US Chess regulation 95.25 mm vs a 112 mm luxury king. White K Q R B N P and a black king.")
montage(["dubrovnik_375", "dubrovnik_380", "bauhaus_2in", "club_3in", "wood_championship_375", "wood_classic_409"], "03_lineup_other.jpg")
cap("03_lineup_other", "Non-Staunton and small sets: two Dubrovnik (stylised procedural profiles, proportions ESTIMATED), a 2 in Bauhaus (cylinders, king 50 mm on a 35 mm board), the 3 in club set, and two wooden club sets (95 mm, 104 mm kings).")
for n, name in (("04a", "polyhaven_staunton_57"), ("04b", "fide_c02")):
    for cam in ("overhead", "diag", "r0_wrist"):
        pass
ims = []
for name in ("polyhaven_staunton_57", "fide_c02"):
    ims.append(np.hstack([cv2.resize(cv2.imread(str(R / "renders" / f"{name}_{cam}.png")), (640, 360)) for cam in ("overhead", "diag", "r0_wrist")]))
cv2.imwrite(str(F / "04_cameras.jpg"), np.vstack(ims), [cv2.IMWRITE_JPEG_QUALITY, 90])
cap("04_cameras", "All three sim cameras (overhead, diagonal, wrist of robot 0) render every set; rows: old x1.84 set, FIDE set. Metrology ground truth: piece_sets.ground_truth(name).")

# 05 castling summary
fig, ax = plt.subplots(figsize=(11, 5.5))
for r in summ:
    n = r["castle_n"] - sum(f["phase"] == "home" for f in r["fails"])
    if r["castle_n"] == 0 or r["castle_ok"] + sum(f["phase"] != "home" for f in r["fails"]) == 0:
        continue
    tot = r["castle_ok"] + sum(f["phase"] != "home" for f in r["fails"])
    ax.scatter(r["king_mm"], r["castle_ok"] / tot, s=30 + 14 * tot, c="tab:red" if r["set"].startswith("polyhaven") else "tab:blue", alpha=.8)
    ax.annotate(f"{r['set']}@{r['square_mm']:g}\n{r['castle_ok']}/{tot}", (r["king_mm"], r["castle_ok"] / tot), fontsize=7, xytext=(4, -14), textcoords="offset points")
ax.set_xlabel("king height (mm)"); ax.set_ylabel("castling runs that succeeded"); ax.set_ylim(0, 1.1)
ax.set_title("Castling (oracle poses, long arm, FIDE order): outcomes per set (area = number of runs; red = old set)")
plt.tight_layout(); plt.savefig(F / "05_castling.png", dpi=110); plt.close()
cap("05_castling", "76 castling executions (O-O/O-O-O, both colours, FIDE order, oracle poses): 66 ok. All 8 Staunton/Dubrovnik failures are 'travel_to_clock: IK fail' AFTER the rook is placed (arm cannot reach the clock), at every king height, 95 mm included: not a crown collision. Bauhaus (35 mm board) fails 0/2.")

# 06 planner effort vs king height (castling runs, excluding the home-start failures)
import glob
from collections import defaultdict
pts = defaultdict(list)
for fn in glob.glob(str(R / "test_*.json")):
    d = json.load(open(fn))
    for c in d["castles"]:
        if c["phase"] != "home" and c["wall_s"] > 5:
            pts[d["set"]].append((c["wall_s"], c["worst_clearance_mm"], c["ok"], d["king_h_mm"]))
fig, ax = plt.subplots(1, 2, figsize=(14, 5.5))
for s, v in pts.items():
    kh = v[0][3]
    col = "tab:red" if s.startswith("polyhaven") else ("tab:orange" if s.startswith("dubrovnik") else "tab:blue")
    ax[0].scatter([kh] * len(v), [x[0] for x in v], c=col, alpha=.6)
    ax[1].scatter([kh] * len(v), [x[1] for x in v], c=col, alpha=.6)
    ax[0].annotate(s, (kh, max(x[0] for x in v)), fontsize=6, rotation=25)
ax[0].set_xlabel("king height (mm)"); ax[0].set_ylabel("wall time of one castling move (s)"); ax[0].set_title("Planner effort (red: old x1.84 set, orange: Dubrovnik)")
ax[1].set_xlabel("king height (mm)"); ax[1].set_ylabel("deepest rejected route (mm, negative = penetration)"); ax[1].set_title("Worst clearance among the routes the planner tried"); ax[1].axhline(0.6, ls="--", c="k", lw=1)
plt.tight_layout(); plt.savefig(F / "06_planner_effort.png", dpi=110); plt.close()
cap("06_planner_effort", "The tall king shows up as planner effort, not as failure: the 116/112 mm kings and the wide-crowned Dubrovnik need 3-5x the wall time (median 220-320 s vs 60-95 s for 95 mm Staunton) and reject routes that penetrate 2-6 mm. The final grasp itself never touches the king (static sweep up to a 146 mm king).")

# 07 table slide
rows = [["set", "sq", "K", "castle ok", "rook grasp mm", "sweep ok", "min sweep mm"]]
for r in summ:
    tot = r["castle_ok"] + sum(f["phase"] != "home" for f in r["fails"])
    g = r["rook_grasp_clear_mm"]
    rows.append([r["set"], f"{r['square_mm']:g}", f"{r['king_mm']:.0f}", f"{r['castle_ok']}/{tot}", f"{min(g):.2f}" if g else "-", f"{r['sweep_ok']}/{r['sweep_n']}" if r["sweep_n"] else "-", f"{r['sweep_min']['clear_mm']}" if r["sweep_min"] else "-"])
fig, ax = plt.subplots(figsize=(13, 0.4 * len(rows) + 1)); ax.axis("off")
tb = ax.table(cellText=rows[1:], colLabels=rows[0], loc="center", cellLoc="left"); tb.auto_set_font_size(False); tb.set_fontsize(9); tb.scale(1, 1.3)
plt.tight_layout(); plt.savefig(F / "00_overview.png", dpi=110); plt.close()
cap("00_overview", "Overview: per set and board, castling runs ok (home-start failures excluded), tightest static rook grasp beside the castled king, grasp-sweep success over the 32 start squares and its tightest clearance. Details: docs/PIECE_SETS.md")
(F / "run.sh").write_text("#!/bin/sh\ncd \"$(dirname \"$0\")\" && feh -F -D 8 --info 'cat captions/$(basename %f .png | sed s/.jpg//).txt' [0-9]*\n")
print(sorted(p.name for p in F.iterdir()))
