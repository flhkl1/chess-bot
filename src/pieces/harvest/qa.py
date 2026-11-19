"""QA sheets for accepted frames: python qa.py ACC.jsonl FRAMES_DIR N OUT_PREFIX [--seed 0] [--rejected]   (grid + FEN letters drawn; a1 red dot)"""
import json, random, sys, os
import cv2, numpy as np
sys.path[:0] = ["src/pieces/real/stress", "src/pieces/harvest"]
import deck_lib as L
from align import CH, pos_labels
import chess
acc, fd, n, pre = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
rej = "--rejected" in sys.argv
rows = [json.loads(l) for l in open(acc)]
rows = [r for r in rows if (r["ok"] if not rej else (not r["ok"] and r.get("why") in ("dwell", "neighbour_ply", "low_agree", "ambiguous_rotation")))]
random.Random(0).shuffle(rows)
rows = rows[:n]
ims, labs = [], []
for r in rows:
    im = cv2.imread(f"{fd}/{r['id']}.jpg")
    y = pos_labels(chess.Board(r["fen"] + " w - - 0 1"))
    cor = r.get("corners")
    if cor is None:
        continue
    ims.append(L.draw_preds(im, cor, y, y, 520)); labs.append(f"{r['id']} p{r['ply']} {r.get('agree')}/{r.get('rot_margin')}/{r.get('ply_margin')}")
for s in range(0, len(ims), 20):
    cv2.imwrite(f"{pre}_{s//20}.jpg", L.mosaic(ims[s:s+20], 5, 400, labs[s:s+20]), [cv2.IMWRITE_JPEG_QUALITY, 85])
print(len(ims))
