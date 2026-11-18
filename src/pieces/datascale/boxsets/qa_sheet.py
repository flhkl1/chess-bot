"""Random QA contact sheets (default 30 accepted examples, 6 per sheet) for a box-labelled source, drawn with dataset/tools/show_labels.render.
  python qa_sheet.py <rows.jsonl> <stage_dir> <out_dir> [--n 30] [--seed 0] [--status accept]"""
import argparse, json, os, random, sys
import cv2, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "dataset", "tools"))
from show_labels import render, fen

ap = argparse.ArgumentParser()
ap.add_argument("rows"); ap.add_argument("stage"); ap.add_argument("out")
ap.add_argument("--n", type=int, default=30); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--status", default="accept")
a = ap.parse_args()
rows = [json.loads(l) for l in open(a.rows)]
rows = [r for r in rows if r["status"] == a.status and r.get("corners")]
random.Random(a.seed).shuffle(rows)
os.makedirs(a.out, exist_ok=True)
T = 640
tiles = []
for r in rows[: a.n]:
    im = render(f"{a.stage}/{r['id']}.jpg", r["corners"], r["labels"], f"{r['id']} ag{r['agree']} m{r['margin']} {r.get('orient')}", width=T)
    tiles.append(cv2.resize(im, (T, T + 54 if im.shape[0] > T else im.shape[0])) if False else cv2.copyMakeBorder(im, 0, T + 54 - im.shape[0], 0, T - im.shape[1], cv2.BORDER_CONSTANT) if im.shape[0] <= T + 54 and im.shape[1] <= T else cv2.resize(im, (T, T + 54)))
for s in range(0, len(tiles), 6):
    g = tiles[s : s + 6]
    while len(g) < 6: g.append(np.zeros_like(tiles[0]))
    cv2.imwrite(f"{a.out}/sheet{s // 6}.jpg", np.vstack([np.hstack(g[:3]), np.hstack(g[3:])]), [cv2.IMWRITE_JPEG_QUALITY, 88])
print(len(tiles), "tiles")
