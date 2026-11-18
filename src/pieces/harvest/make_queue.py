# ruff: noqa
"""Build the label-UI queue from near-miss frames: aligned to a PGN position, board found, rotation clear, but the read disagrees with the PGN on a few squares (or one
acceptance rule failed narrowly). One question per disagreeing square: 'what is on this square?'. The PGN label is guess 1, the read is guess 2.
Answer == PGN label for every asked square -> frame accepted with the PGN labels; any other answer, can't tell or bad grid -> frame dropped (the alignment is doubtful).
  python make_queue.py --acc a_acc.jsonl[,..] --frames DIR[,..] --video V[,..] --out data/harvest/queue --max 300"""
import argparse, json, os, random, sys
import cv2, numpy as np
import chess
sys.path.insert(0, "src/pieces/harvest")
from align import pos_labels
import filters

def dedup_g(g):
    seen, out = set(), []
    for x in g:
        if x[0] not in seen:
            seen.add(x[0]); out.append(x)
    return out


ap = argparse.ArgumentParser()
ap.add_argument("--acc", required=True); ap.add_argument("--frames", required=True); ap.add_argument("--video", required=True)
ap.add_argument("--out", default="data/harvest/queue"); ap.add_argument("--max", type=int, default=300); ap.add_argument("--per-frame", type=int, default=4)
a = ap.parse_args()
os.makedirs(f"{a.out}/images", exist_ok=True)
qf = f"{a.out}/queue.jsonl"
have = {json.loads(l)["frame"] for l in open(qf)} if os.path.exists(qf) else set()
cands = []
for acc, fd, v in zip(a.acc.split(","), a.frames.split(","), a.video.split(",")):
    for l in open(acc):
        r = json.loads(l)
        if r["ok"] or "corners" not in r or r.get("rot_margin", 0) < 6 or r.get("occ", 0) < 61 or not (56 <= r.get("agree", 0) <= 61) or not r.get("fit", False):
            continue
        y = pos_labels(chess.Board(r["fen"] + " w - - 0 1")); rd = np.array(r["read"])
        bad = np.nonzero(y != rd)[0]
        if not 1 <= len(bad) <= 8:
            continue
        try:  # analysis / variation boards are not worth a human question
            if filters.variation(r, filters.game_info(r["pgn"], r["gname"])):
                continue
        except Exception:
            pass
        fid = f"{v}_{r['id']}"
        if fid in have:
            continue
        cands.append((fd, v, r, y, bad, fid))
random.Random(0).shuffle(cands)
n = 0
with open(qf, "a") as fo:
    for fd, v, r, y, bad, fid in cands:
        if n >= a.max:
            break
        im = cv2.imread(f"{fd}/{r['id']}.jpg"); H, W = im.shape[:2]
        c = np.array(r["corners"]); lo, hi = c.min(0), c.max(0); m = 0.3 * (hi - lo)
        x0, y0 = np.maximum(0, np.floor(lo - m)).astype(int); x1, y1 = np.minimum([W, H], np.ceil(hi + m)).astype(int)
        rel = f"{a.out}/images/{fid}.jpg"
        cv2.imwrite(rel, im[y0:y1, x0:x1], [cv2.IMWRITE_JPEG_QUALITY, 93])
        rd = r["read"]
        for sq in bad[: a.per_frame]:
            fo.write(json.dumps({"qid": f"{fid}_{sq}", "frame": fid, "image": rel, "corners": (c - [x0, y0]).round(1).tolist(), "sq": int(sq), "guesses": dedup_g([[int(y[sq]), 0.6, "game record says"], [int(rd[sq]), 0.3, "model read"], [0, 0.1, "empty"]]),
                "labels": y.tolist(), "note": f"PGN says {y[sq]}, model read {rd[sq]}; frame agrees {r['agree']}/64 with the aligned position", "group": v, "t": int(r["id"]), "fen": r["fen"], "bad_squares": [int(b) for b in bad], "corners_full": c.round(1).tolist(), "frame_wh": [W, H], "agree": r["agree"], "ply": r["ply"], "game": r["gname"]}) + "\n")
        n += 1
print("frames queued", n, "of", len(cands))
