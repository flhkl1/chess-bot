"""Lay the replay renders (render_set42.py --replay) over the real frames they repeat: the render's edges in green on the real frame.
Board lines and the piece's outline should fall on the real ones if the intrinsics, the pose convention and the set's sizes are right.

  python check_replay.py REPLAY_DIR REAL_FRAMES_DIR OUT.jpg [ids...]
"""
import json
import sys

import cv2
import numpy as np

D, REAL, OUT = sys.argv[1:4]
ids = [int(v) for v in sys.argv[4:]]
recs = {r["id"]: r for r in map(json.loads, open(D + "/labels.jsonl"))}
tiles = []
for i in ids or sorted(recs)[:6]:
    r = recs[i]
    syn = cv2.imread("%s/img/%06d.jpg" % (D, i))
    real = cv2.imread(REAL + "/" + r["look"])
    e = cv2.Canny(cv2.GaussianBlur(cv2.cvtColor(syn, cv2.COLOR_BGR2GRAY), (0, 0), 1.5), 25, 60)
    e = cv2.dilate(e, np.ones((2, 2), np.uint8))
    ov = real.copy()
    ov[e > 0] = (0, 255, 0)
    for p in r["pieces"]:
        b, t = [tuple(int(round(v)) for v in p[k]) for k in ("base", "top")]
        cv2.circle(ov, b, 6, (0, 0, 255), -1)
        cv2.circle(ov, t, 6, (255, 0, 0), -1)
    cv2.putText(ov, "%s  camera %.0f mm" % (r["look"], r["cam_mm"]), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    tiles.append(np.hstack([cv2.resize(x, (640, 360), interpolation=cv2.INTER_AREA) for x in (real, syn, ov)]))
cv2.imwrite(OUT, np.vstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 88])
print(len(tiles), "looks ->", OUT)
