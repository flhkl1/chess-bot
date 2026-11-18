"""Accepted frames -> crops + dataset-format manifest rows (data/harvest/out/<source>.jsonl, images/<source>/<video>/<id>.jpg).
  python finalize.py --acc acc.jsonl --frames DIR --video ID --source NAME --split train|val|test --group GROUPNAME --set SETNAME --cap 3 [--note TEXT]
Crop = board bbox enlarged by 30% per side (clipped); corners a1,h1,h8,a8 in crop px. Elevation and focal length from the full-frame corners (pose.focal_elev)."""
import argparse, json, os, sys
import chess, cv2, numpy as np
sys.path[:0] = ["src/pieces/real/stress", "src/pieces/harvest"]
from align import pos_labels
from pose import focal_elev

ap = argparse.ArgumentParser()
for k in ("acc", "frames", "video", "source", "split", "group", "set"):
    ap.add_argument("--" + k, required=True)
ap.add_argument("--cap", type=int, default=6); ap.add_argument("--note", default=""); ap.add_argument("--out", default="data/harvest/out")
ap.add_argument("--validated", default="PGN position (lichess broadcast) aligned by Viterbi on the ViT 13-class read; frame accepted at >=62/64 pieces, >=62/64 occupancy, rotation margin >=6, beats every other position by >=1 square, stable dwell")
a = ap.parse_args()
rows = [json.loads(l) for l in open(a.acc)]
rows = [r for r in rows if r["ok"]]
by = {}
for r in rows:
    by.setdefault(r["fen"], []).append(r)
keep = []
for fen, rs in by.items():
    rs.sort(key=lambda r: r["id"])
    idx = np.unique(np.linspace(0, len(rs) - 1, min(a.cap, len(rs))).round().astype(int))
    keep += [rs[i] for i in idx]
os.makedirs(f"{a.out}/images/{a.source}/{a.video}", exist_ok=True)
mf = f"{a.out}/{a.source}.jsonl"
if os.path.exists(mf):  # re-running a video replaces its rows
    old = [l for l in open(mf) if json.loads(l)["video"] != a.video]
    open(mf, "w").writelines(old)
    import glob
    for f_ in glob.glob(f"{a.out}/images/{a.source}/{a.video}/*.jpg"):
        os.remove(f_)
n = 0
with open(f"{a.out}/{a.source}.jsonl", "a") as fo:
    for r in sorted(keep, key=lambda r: r["id"]):
        im = cv2.imread(f"{a.frames}/{r['id']}.jpg"); H, W = im.shape[:2]
        c = np.array(r["corners"]); lo, hi = c.min(0), c.max(0); m = 0.3 * (hi - lo)
        x0, y0 = np.maximum(0, np.floor(lo - m)).astype(int); x1, y1 = np.minimum([W, H], np.ceil(hi + m)).astype(int)
        crop = im[y0:y1, x0:x1]; cc = c - [x0, y0]
        rel = f"images/{a.source}/{a.video}/{a.video}_{r['id']}.jpg"
        cv2.imwrite(f"{a.out}/{rel}", crop, [cv2.IMWRITE_JPEG_QUALITY, 92])
        f, elev = focal_elev(c, W, H)[:2]
        y = pos_labels(chess.Board(r["fen"] + " w - - 0 1"))
        fo.write(json.dumps({"path": rel, "source": a.source, "split": a.split, "group": a.group, "video": a.video, "set": a.set, "licence": "labels ours (CC BY-NC 4.0); pixels (c) channel, research use only",
            "corners": np.round(cc, 2).tolist(), "labels": y.tolist(), "fen": r["fen"], "validated": a.validated, "elev": round(float(elev), 1), "f": round(float(f), 1), "W": int(crop.shape[1]), "H": int(crop.shape[0]),
            "frame_wh": [W, H], "t": int(r["id"]), "ply": r["ply"], "game": r["gname"], "agree": r["agree"], "tier": r.get("tier", "frame"), "rot_margin": r["rot_margin"], "ply_margin": r["ply_margin"], "note": a.note}) + "\n")
        n += 1
print(a.video, "accepted frames", len(rows), "positions", len(by), "kept", n)
