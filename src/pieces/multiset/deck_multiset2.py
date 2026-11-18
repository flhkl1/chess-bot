# ruff: noqa: SIM115
"""Phase E deck part 2: data, labels, BoardNet slides (no new-classifier numbers needed)."""
import glob
import json
import os
import random
import subprocess
import sys

import cv2
import numpy as np

sys.path[:0] = ["src/pieces/real/stress", "src/pieces/multiset", "src/pieces", "src/board"]
import deck_lib as L

L.OUT = "results/pieces/real/multiset/feh"
M = "data/pieces/multiset"
RM = "results/pieces/multiset"
RS = "results/pieces/real/stress"
meta = {}
for d in ("yunker-chess", "chessflow"):
    for sp in ("train", "validation", "test"):
        for ln in open(f"{M}/meta/{d}/data/{sp}.jsonl"):
            r = json.loads(ln)
            meta[r["id"]] = r
cum = {}
for ln in open(f"{M}/labels/cum_r2.jsonl"):
    r = json.loads(ln)
    cum[r["id"]] = r
rows = {}
for src in ("yunker", "chessflow"):
    for sp in ("train", "validation", "test"):
        rs = [json.loads(ln) for ln in open(f"{M}/rows/{src}/data/{sp}.jsonl")]
        fetched = sum(len([f for f in os.listdir(f"{d}/{sp}") if f.endswith(".jpg")]) for d in glob.glob(f"{M}/crops/{src}_{sp}_s*") if os.path.isdir(f"{d}/{sp}"))
        lab = [cum[r["id"]] for r in rs if r["id"] in cum]
        acc = sum(x["accepted"] for x in lab)
        rows[(src, sp)] = (len({r["video_id"] for r in rs}), len(rs), fetched, len(lab), acc)
# ---- 02-01 data sources table
fig = L.new("Data sources: positions, fetched frames, validated labels")
cells = []
for (src, sp), (nv, n, f, nl, acc) in rows.items():
    cells.append([{"yunker": "YunkerChess", "chessflow": "ChessFlow"}[src], sp, nv, f"{n:,}", f"{f:,} ({100 * f / n:.0f}%)", f"{acc:,}", f"{100 * acc / max(nl, 1):.1f}% of {nl:,} labelled" if nl else "not labelled"])
cells += [["ChessReD2K", "train/val/test", "-", "2,078 photos", "all local", "GT corners", "official labels"], ["Fenit", "test only", "-", "485 photos", "485", "299", "FEN-vs-box check, 100%"], ["ChessQ Test", "test only", "-", "50 photos", "50", "30 corners / 50", "eye-verified corners"]]
ax = fig.add_axes([0.01, 0.05, 0.98, 0.8])
ax.axis("off")
t = ax.table(cellText=cells, colLabels=["source", "split", "videos", "positions (1 frame each)", "frames fetched", "accepted labels", "acceptance"], cellLoc="center", loc="upper center", colWidths=[0.13, 0.12, 0.07, 0.17, 0.17, 0.14, 0.2])
t.auto_set_font_size(False)
t.set_fontsize(13)
t.scale(1, 2.2)
L.slide("02-01_data_sources", fig, "Data sources. One frame per position (the middle one), board crop with 12% margin and the 2D answer overlay blacked out, labels = the dataset FEN, orientation and corners recovered by the validation procedure. Fetched 31,945 of 34,088 positions: YouTube asked for a sign-in after about 30k frames, so YunkerChess val (never) and parts of ChessFlow train and YunkerChess test (1 video) are missing; no cookies or login were used. Acceptance = frames whose occupancy reading agrees with the FEN on >= 62 of 64 squares with a clear rotation margin. YouTube crops are research-only and not committed.")
# ---- 02-02 examples
rnd = random.Random(3)
acc_ids = [i for i, r in cum.items() if r["accepted"] and r["split"] == "train"]
byv = {}
for i in acc_ids:
    byv.setdefault(cum[i]["video"], []).append(i)
vids = sorted(byv)
rnd.shuffle(vids)
files = {}
for d in glob.glob(f"{M}/crops/*_s*"):
    if os.path.isdir(d):
        for sp in ("train",):
            if os.path.isdir(f"{d}/{sp}"):
                for f in os.listdir(f"{d}/{sp}"):
                    files[f[:-4]] = f"{d}/{sp}/{f}"
pick = [rnd.choice(byv[v]) for v in vids[:12]] + [rnd.choice([i for i in byv[v]]) for v in [v for v in vids if cum[byv[v][0]]["src"] == "chessflow"][:4]]
ims = [cv2.imread(files[i]) for i in pick]
L.image_slide("02-02_data_examples", "Crops from 16 different videos (12 YunkerChess, 4 ChessFlow), no overlay", L.mosaic(ims, 4, 470, [f"{cum[i]['src']} {i[:11]}" for i in pick]), "Raw board crops (board_box + 12% margin, the 2D answer board blacked out where it intrudes). Many tables, boards, cameras and lighting conditions; ChessFlow is broadcast footage from tournament halls with very low, wide views. Frames are research-only and never committed.")
# ---- 03-01 label pipeline rates
fig = L.new("Labelling: acceptance of frames by self-training round")
ax = fig.add_axes([0.06, 0.12, 0.55, 0.72])
rounds = {}
for rnd_ in ("r0", "r1", "r2"):
    for f in glob.glob(f"{M}/labels/{rnd_}/*.jsonl"):
        for ln in open(f):
            r = json.loads(ln)
            rounds.setdefault((r["src"], r["split"]), {}).setdefault(rnd_, {})[r["id"]] = r["accepted"]
sets = [("yunker", "train"), ("chessflow", "train"), ("chessflow", "validation"), ("chessflow", "test"), ("yunker", "test")]
for k, (s, sp) in enumerate(sets):
    d = rounds[(s, sp)]
    allids = set().union(*[set(v) for v in d.values()])
    cumacc = set()
    vals = []
    for rnd_ in ("r0", "r1", "r2"):
        cumacc |= {i for i, a in d.get(rnd_, {}).items() if a}
        vals.append(100 * len(cumacc) / len(allids))
    for j, v in enumerate(vals):
        ax.bar(k + (j - 1) * 0.26, v, 0.25, color=[L.GREY, L.BLUE, L.GOOD][j], label=["round 0 (BASE BoardNet)", "after round 1", "after round 2"][j] if k == 0 else None)
        ax.text(k + (j - 1) * 0.26, v + 1, f"{v:.0f}", ha="center", fontsize=11)
ax.set_xticks(range(len(sets)), [f"{s}\n{sp}" for s, sp in sets])
ax.set_ylabel("cumulative accepted frames (%)")
ax.set_ylim(0, 100)
ax.legend(loc="upper left")
fig.text(0.65, 0.78, "Accept rule:\n occupancy reading vs FEN\n >= 62 of 64 squares under the\n best of 4 rotations, and\n >= 6 squares better than the\n second-best rotation;\n lattice refinement residual\n <= 0.06 sq, >= 25 inliers.\n\nBoardNet round 1: ChessReD x2 +\n4,801 accepted frames\n(411 videos); round 2: +9,991\n frames (555 videos).\n\nRound 2 on yunker test = first\nlabelling of those frames (the\nvideo test set).", fontsize=14, va="top")
L.slide("03-01_label_acceptance", fig, "Acceptance of the automatic labelling. Round 0 uses the ChessReD-only BoardNet; after self-training on its own accepted frames (round 1) most of the earlier rejects are recovered, especially ChessFlow's low broadcast views (14% -> 69%). Round 2 recovers little more on YunkerChess train (6.6% of the remaining rejects): what is left is mostly takebacks, camera cuts, hands over pieces and boards cropped by the frame. Yunker test shows only round 2 because it was fetched later.")
# ---- 03-02 label QA sheet + 03-03 rejected
sh = cv2.imread(f"{M}/qa/cum_acc_0.jpg")
L.image_slide("03-02_label_QA_accepted", "Label QA: 20 of 120 random accepted frames (one per video), grid and FEN letters drawn", sh, "QA of accepted labels: 120 random accepted frames from 120 videos checked by eye (grid on the squares, a1 corner, letters on the pieces). 116 clean, 4 doubtful on the grid (board partly cropped or strongly tilted) although all four agreed with the occupancy on >= 62 squares: estimated corner-doubt rate 3.3% (95% CI 1.3-8.3%), label error rate <= 3.3%. 20 of the 120 shown; all sheets are in data/pieces/multiset/qa (not committed).")
subprocess.run(["/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python", "src/pieces/multiset/qa_sheet.py", f"{M}/labels/cum_r2.jsonl", ",".join(sorted(d for d in glob.glob(f"{M}/crops/*_s*") if os.path.isdir(d))), "rejected", "20", f"{M}/qa/final_rej"], check=False)
if os.path.exists(f"{M}/qa/final_rej_0.jpg"):
    L.image_slide("03-03_rejected_frames", "Rejected frames (best candidate grid shown, agree/second-best, stage, candidates)", cv2.imread(f"{M}/qa/final_rej_0.jpg"), "Why frames fail: partial boards (cropped by the frame), hands and arms over the board, board strongly occluded by pieces or players, the best refined lattice shifted or too small, takebacks / camera cuts where the FEN does not match the picture (low agreement). Numbers above each tile: occupancy agreement of the best rotation / second best, stage (1 = zoom 1 only, 2 = all zooms), number of refined candidates.")
# ---- 04 BoardNet before/after
c = {t: json.load(open(f"{RM}/corners_{t}.json")) for t in ("base", "r1", "r2")}
fig = L.new("BoardNet before and after self-training: corner failures")
ax = fig.add_axes([0.06, 0.12, 0.4, 0.72])
labs = ["BASE", "round 1", "round 2"]
fr = [100 * c[t]["fenit"]["fail_rate"] for t in ("base", "r1", "r2")]
ax.bar(range(3), fr, color=[L.GREY, L.BLUE, L.GOOD])
for i, v in enumerate(fr):
    ax.text(i, v + 0.3, f"{v:.1f}%", ha="center")
ax.set_xticks(range(3), labs)
ax.set_ylabel("failure rate (no board or error > 0.5 sq), %")
ax.set_title("Fenit, 299 photos (GT keypoints)", fontsize=15, loc="left")
ax = fig.add_axes([0.55, 0.12, 0.4, 0.72])
cq = {"BASE": 18, "round 1": 30, "round 2": 29}
ax.bar(range(3), [100 * v / 50 for v in cq.values()], color=[L.GREY, L.BLUE, L.GOOD])
for i, v in enumerate(cq.values()):
    ax.text(i, 100 * v / 50 + 1, f"{v}/50", ha="center")
ax.set_xticks(range(3), labs)
ax.set_ylabel("photos with correct automatic corners, %")
ax.set_title("ChessQ, 50 photos (by eye; >= numbers, conservative)", fontsize=15, loc="left")
ax.set_ylim(0, 100)
L.slide("04-01_boardnet_before_after", fig, "BoardNet before/after. Self-training on ChessReD plus its own validated video frames cuts the fully automatic corner failure rate on Fenit from 13.7% to 2.7% and raises the number of ChessQ photos with correct automatic corners from 18 to at least 30 of 50 (round 2 reproduces 29 of the 30 eye-verified boards; the 30-photo set contains 12 photos that round 1 itself solved, so ChessQ numbers for later rounds are not independent of the verification). Corner precision stays at about 0.14 square median on Fenit: the refinement step, not the detector, sets the precision.")
print("part 2 done")
