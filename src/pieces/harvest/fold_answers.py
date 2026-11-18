# ruff: noqa
"""Fold the user's answers (tools/label_ui) back into the manifests. A queued frame is ACCEPTED (PGN labels, validated 'human-confirmed') only if every asked square was answered
and every answer equals the PGN label; otherwise it is dropped (counted). python fold_answers.py [queue.jsonl answers.jsonl]"""
import glob, json, os, sys
import cv2, numpy as np
sys.path[:0] = ["src/pieces/real/stress"]
from pose import focal_elev
Q = sys.argv[1] if len(sys.argv) > 1 else "data/harvest/queue/queue.jsonl"; A = sys.argv[2] if len(sys.argv) > 2 else "data/harvest/queue/answers.jsonl"
qs = [json.loads(l) for l in open(Q)]
ans = {}
for l in (open(A) if os.path.exists(A) else []):
    r = json.loads(l)
    if r.get("answer") is None: ans.pop(r["qid"], None)
    else: ans[r["qid"]] = r["answer"]
by = {}
for q in qs: by.setdefault(q["frame"], []).append(q)
meta = {}
for f in glob.glob("data/harvest/out/*.jsonl"):
    for l in open(f):
        r = json.loads(l); meta.setdefault(r["video"], (os.path.basename(f)[:-6], r))
done = {r["path"] for f in glob.glob("data/harvest/out/*.jsonl") for r in map(json.loads, open(f))}
acc = drop = pend = 0
for fid, items in by.items():
    if not all(q["qid"] in ans for q in items): pend += 1; continue
    v = items[0]["group"]
    ok = all(ans[q["qid"]] == q["labels"][q["sq"]] for q in items)
    if not ok: drop += 1; continue
    if v not in meta: continue
    src, m = meta[v]
    rel = f"images/{src}/{v}/{fid}.jpg"
    if rel in done: continue
    q = items[0]
    os.makedirs(f"data/harvest/out/images/{src}/{v}", exist_ok=True)
    os.replace(q["image"], f"data/harvest/out/{rel}") if False else open(f"data/harvest/out/{rel}", "wb").write(open(q["image"], "rb").read())
    W, H = q["frame_wh"]; f, el = focal_elev(np.array(q["corners_full"]), W, H)[:2]
    row = dict(m); row.update(path=rel, corners=q["corners"], labels=q["labels"], fen=q["fen"], elev=round(float(el), 1), f=round(float(f), 1), frame_wh=q["frame_wh"], t=q["t"], ply=q["ply"], game=q["game"], agree=q["agree"],
               validated="PGN position aligned to the video; squares where our read disagreed were confirmed by a human in tools/label_ui (all answers equal the PGN labels)")
    for k in ("rot_margin", "ply_margin", "W", "H"): row.pop(k, None)
    cim = cv2.imread(q["image"]); row["W"], row["H"] = cim.shape[1], cim.shape[0]
    open(f"data/harvest/out/{src}.jsonl", "a").write(json.dumps(row) + "\n"); acc += 1
print(f"frames accepted {acc}, dropped {drop}, pending {pend}")
