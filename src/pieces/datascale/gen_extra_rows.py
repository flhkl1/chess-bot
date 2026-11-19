"""Rows dir = official rows + EXTRA moments per position (same video/board box, distinct times inside the position's stable window).
  gen_extra_rows.py --src yunker --split validation --out rows/yunker_all [--accepted labels_a.jsonl,...] [--k 3]
Window of a row: [time - since_move, time + until_move]; extras keep >= 0.5 s from both ends and >= 1.0 s from the official frame and from each other.
Extra id = <video>_<frame>; fields pos_id (official id) and frame_kind ('official'/'extra') are added to every row. --accepted limits the positions that get extras."""
import argparse, json, os
ap = argparse.ArgumentParser()
ap.add_argument("--src", required=True); ap.add_argument("--split", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--rows", default="/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/data/pieces/multiset/rows")
ap.add_argument("--accepted", default=""); ap.add_argument("--k", type=int, default=3)
ap.add_argument("--no-official", action="store_true")
a = ap.parse_args()
rows = [json.loads(l) for l in open(f"{a.rows}/{a.src}/data/{a.split}.jsonl")]
acc = None
if a.accepted:
    acc = set()
    for f in a.accepted.split(","):
        for l in open(f):
            r = json.loads(l)
            if r.get("accepted"): acc.add(r["id"])
out, n_extra = [], 0
for r in rows:
    r = dict(r, pos_id=r["id"], frame_kind="official")
    if not a.no_official: out.append(r)
    if acc is not None and r["id"] not in acc: continue
    t0, t1 = r["time"] - (r["since_move"] or 0) + 0.5, r["time"] + (r["until_move"] or 0) - 0.5
    cand = [t0 + (t1 - t0) * q for q in (0.1, 0.3, 0.5, 0.7, 0.9)] if t1 - t0 > 0.5 else []
    picked = []
    for t in cand:
        if abs(t - r["time"]) >= 1.0 and all(abs(t - u) >= 1.0 for u in picked): picked.append(t)
    for t in picked[: a.k]:
        fr = round(t * r["fps"]); e = dict(r, frame=fr, time=round(fr / r["fps"], 3), frame_kind="extra")
        e["id"] = f"{r['video_id']}_{fr:06d}"; out.append(e); n_extra += 1
os.makedirs(f"{a.out}/data", exist_ok=True)
with open(f"{a.out}/data/{a.split}.jsonl", "w") as f:
    f.writelines(json.dumps(r) + "\n" for r in out)
print(len(rows), "official;", n_extra, "extra;", len({r['video_id'] for r in out}), "videos")
