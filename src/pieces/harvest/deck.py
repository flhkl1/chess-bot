# ruff: noqa
"""feh deck of the harvest: results/pieces/harvest2/feh/ (gitignored: YouTube frames). python src/pieces/harvest/deck.py"""
import glob, json, os, random, sys
from collections import Counter
import cv2, numpy as np
sys.path.insert(0, "src/pieces/real/stress")
import deck_lib as L
L.OUT = "results/pieces/harvest2/feh"
import matplotlib.pyplot as plt
OUT = "data/harvest/out"
rows = [json.loads(l) for f in sorted(glob.glob(f"{OUT}/*.jsonl")) if not f.endswith("harvest_manifest.jsonl") for l in open(f)]
src = sorted({r["source"] for r in rows})
BINS = [(0, 30), (30, 45), (45, 65), (65, 91)]
def binof(e): return next((f"{a}-{b}" for a, b in BINS if a <= e < b), "?")
acc = {}
for f in glob.glob("data/harvest/reads/*_acc.jsonl"):
    v = os.path.basename(f)[:-8]; acc[v] = Counter(json.loads(l)["why"] for l in open(f))
# 0: overview
fig = L.new("Harvest: real board frames from online video, labelled by PGN / overlay alignment")
ax = fig.add_axes([0.03, 0.05, 0.94, 0.85]); ax.axis("off")
hdr = f"{'source':18s}{'frames':>8s}{'positions':>10s}{'videos':>8s}{'sets':>6s}   per elevation bin (0-30 / 30-45 / 45-65 / 65-91)   split"
lines = [hdr, "-" * 118]
for s in src:
    rs = [r for r in rows if r["source"] == s]
    eb = Counter(binof(r["elev"]) for r in rs)
    lines.append(f"{s:18s}{len(rs):8d}{len({r['fen'] for r in rs}):10d}{len({r['video'].split('_w')[0] for r in rs}):8d}{len({r['set'] for r in rs}):6d}   " + " / ".join(str(eb.get(f'{a}-{b}', 0)) for a, b in BINS) + f"   {','.join(sorted({r['split'] for r in rs}))}")
lines.append("-" * 118)
lines.append(f"{'TOTAL':18s}{len(rows):8d}{len({r['fen'] for r in rows}):10d}{len({r['video'].split('_w')[0] for r in rows}):8d}{len({r['set'] for r in rows}):6d}")
q = "data/harvest/queue/queue.jsonl"
if os.path.exists(q): lines += ["", f"label-tool queue: {len({json.loads(l)['frame'] for l in open(q)})} frames / {sum(1 for _ in open(q))} square questions"]
ax.text(0, 1, "\n".join(lines), family="monospace", fontsize=14, va="top")
L.slide("00_overview", fig, "Overview of the harvest manifests (data/harvest/out/*.jsonl, dataset/ format): frames, distinct positions, videos, physical sets and camera elevation bins per source. Every frame was accepted only after the PGN/overlay alignment and the per-frame agreement rules (RESULTS.md 2026-11-17).")
# examples per source
import chess
sys.path.insert(0, "src/pieces/harvest")
for i, s in enumerate(src):
    rs = [r for r in rows if r["source"] == s]; random.Random(1).shuffle(rs); rs = rs[:12]
    ims, labs = [], []
    for r in rs:
        im = cv2.imread(f"{OUT}/{r['path']}"); y = np.array(r["labels"])
        ims.append(L.draw_preds(im, r["corners"], y, y, 520)); labs.append(f"{r['video'][:11]} p{r['ply']} el{r['elev']:.0f}")
    L.image_slide(f"{i+1:02d}_{s}_examples", f"{s}: random accepted frames with grid, a1 (red dot) and the 64 labels", L.mosaic(ims, 4, 470, labs), f"Random accepted frames of source {s} (one label letter per square, a1 red dot). Each was checked by the alignment rules; the grid and letters sit on the right pieces if labels are correct.")
# elevation histogram
fig = L.new("Camera elevation of the accepted frames (from the validated corners)"); ax = fig.add_axes([0.07, 0.1, 0.88, 0.78])
bins = np.arange(0, 95, 5)
bot = np.zeros(len(bins) - 1)
for s in src:
    h, _ = np.histogram([r["elev"] for r in rows if r["source"] == s], bins); ax.bar(bins[:-1], h, 5, bottom=bot, align="edge", label=s); bot += h
ax.set_xlabel("elevation (deg)"); ax.set_ylabel("frames"); ax.legend()
L.slide("90_elevation", fig, "Camera elevation per source. The weak regime of our recognizer is 60-90 deg; the robot camera sees the board centre at about 57 deg.")
# angle x set heatmap
fig = L.new("Angle x physical set: kept frames per elevation bin and source"); ax = fig.add_axes([0.2, 0.12, 0.7, 0.75])
M = np.array([[sum(1 for r in rows if r["source"] == s and binof(r["elev"]) == f"{a}-{b}") for a, b in BINS] for s in src])
im_ = ax.imshow(M, cmap="Blues", aspect="auto"); ax.set_yticks(range(len(src))); ax.set_yticklabels(src); ax.set_xticks(range(len(BINS))); ax.set_xticklabels([f"{a}-{b} deg" for a, b in BINS])
for i in range(M.shape[0]):
    for j in range(M.shape[1]): ax.text(j, i, M[i, j], ha="center", va="center", fontsize=11)
L.slide("92_angle_x_set", fig, "Kept frames per camera elevation bin (columns) and physical set / event (rows). The robot cameras see the board at 45-65 degrees; broadcasts are mostly grazing (0-30) or overhead (65-91).")
# acceptance
fig = L.new("Frame acceptance per scanned video / window"); ax = fig.add_axes([0.2, 0.08, 0.75, 0.8])
vs = sorted(acc); why = ["accepted", "accepted_seg", "f_board", "f_clock", "f_variation", "dwell", "neighbour_ply", "ambiguous_rotation", "low_agree", "no_board"]
left = np.zeros(len(vs))
for w in why:
    v = np.array([acc[x][w] / max(sum(acc[x].values()), 1) for x in vs]); ax.barh(vs, v, left=left, label=w); left += v
ax.legend(loc="lower right"); ax.set_xlabel("fraction of scanned frames")
L.slide("91_acceptance", fig, "Why scanned frames were not accepted: no board found, read disagrees with every aligned position (camera on faces or hand over the board), rotation ambiguous, neighbouring ply not clearly worse, or too short a dwell (blitz).")
