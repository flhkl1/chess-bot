"""Random contact sheets with labels drawn, per group (event/set), for me to LOOK at.
  qa_sheet.py MANIFEST --by set --n 6 --out DIR [--local-root ROOT] [--min-rows 1]
Images are read from ROOT/<path> (local); rows whose file is missing are skipped. Sheet = 3 columns x ceil(n/3) rows, 640 px wide tiles."""
import argparse, json, os, random, sys
import cv2, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "dataset", "tools"))
from show_labels import render
ap = argparse.ArgumentParser()
ap.add_argument("manifest"); ap.add_argument("--by", default="set"); ap.add_argument("--n", type=int, default=6)
ap.add_argument("--out", required=True); ap.add_argument("--local-root", default=""); ap.add_argument("--seed", type=int, default=0)
a = ap.parse_args()
rows = [json.loads(l) for l in open(a.manifest)]
g = {}
for r in rows:
    if r.get("corners") and r.get("labels"): g.setdefault(str(r.get(a.by)), []).append(r)
os.makedirs(a.out, exist_ok=True)
for k, rs in sorted(g.items()):
    random.Random(a.seed).shuffle(rs); tiles = []
    for r in rs:
        p = os.path.join(a.local_root, r["path"])
        if not os.path.exists(p) and r.get("image"): p = r["image"]
        if not os.path.exists(p): continue
        im = render(p, r["corners"], r["labels"], f"{r.get('group','')[:14]} agree={r.get('agree')} elev={r.get('elev')}", 640)
        t = np.zeros((520, 640, 3), np.uint8); im = im[:520, :640]; t[: im.shape[0], : im.shape[1]] = im; tiles.append(t)
        if len(tiles) == a.n: break
    if not tiles: continue
    while len(tiles) % 3: tiles.append(np.zeros_like(tiles[0]))
    sheet = np.vstack([np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)])
    name = "".join(c if c.isalnum() else "_" for c in k)[:50]
    cv2.imwrite(f"{a.out}/{name}.jpg", sheet, [cv2.IMWRITE_JPEG_QUALITY, 85]); print(name, len(rs))
