"""rows.jsonl from boxlabel.py -> dataset manifest (accepted rows, store:'drive') + label_ui queue (uncertain squares of 'queue' rows).
  python build_manifest.py <rows.jsonl> <stage_dir> <source> <set_id> <licence> <url> <manifest_out> <queue_out>"""
import json, os, sys
import cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "dataset", "tools"))
from show_labels import fen

rows_f, stage, source, set_id, licence, url, man_out, q_out = sys.argv[1:9]
man, queue = [], []
LET = " PNBRQKpnbrqk"
for ln in open(rows_f):
    r = json.loads(ln)
    drive = f"drive:chess_data/{source}/{r['id']}.jpg"
    if r["status"] == "accept":
        im = cv2.imread(f"{stage}/{r['id']}.jpg")
        man.append(dict(path=drive, store="drive", source=source, split="train", group=r["group"], set_id=set_id, licence=licence, source_url=url,
                        corners=r["corners"], labels=r["labels"], fen=fen(r["labels"]),
                        validated=f"box labels -> squares via corner homography; board finder corners; occupancy agrees on {r['agree']}/64 squares, rotation margin {r['margin']} ({r['orient']}), a1 dark: {r['parity']}, pawn rule: {r['pawn']}",
                        elev=None, agree=r["agree"], margin=r["margin"], orient=r["orient"], cls_agree=r["cls_agree"], mismatch=r["mismatch"],
                        W=int(im.shape[1]), H=int(im.shape[0]), orig_split=r["orig_split"]))
    elif r["status"] == "queue" and r.get("corners"):
        sqs = sorted(set(r["conflicts"]) | set(r["ambig"]) | set(r["mismatch"]))
        for sq in sqs:
            queue.append(dict(qid=f"{r['id']}_{sq}", image=drive, corners=r["corners"], sq=sq, guesses=[[r["labels"][sq], 0.5]], labels=r["labels"], note=r["why"], group=r["group"]))
with open(man_out, "w") as f:
    f.writelines(json.dumps(m) + "\n" for m in man)
os.makedirs(os.path.dirname(q_out), exist_ok=True)
with open(q_out, "w") as f:
    f.writelines(json.dumps(q) + "\n" for q in queue)
print(len(man), "manifest rows,", len(queue), "queue squares")
