"""Accepted label rows -> dataset/ manifest rows (+ optional Drive upload and local delete).
  export_manifest.py --labels a.jsonl,b.jsonl --crops dirA,dirB --source yunkerchess --split val --name yunker_val --kind official
      --licence "..." --out dataset/manifests/ds_yunker_val.jsonl [--upload]
Image path on Drive: Pathfinder:chess_data/images/<name>/<split>/<group>/<id>.jpg ; manifest `path` is that path relative to chess_data/, store='drive'."""
import argparse, glob, json, os, subprocess, sys
import cv2
sys.path.insert(0, os.path.dirname(__file__))
from pose import pose
ap = argparse.ArgumentParser()
for k in ("labels", "crops", "source", "split", "name", "licence", "out"): ap.add_argument("--" + k, required=True)
ap.add_argument("--kind", default="official"); ap.add_argument("--upload", action="store_true"); ap.add_argument("--split-field", default="")
ap.add_argument("--rows", default="", help="rows jsonl with per-id fields (split, pos_id ...) to merge")
a = ap.parse_args()
rowsx = {}
if a.rows:
    for l in open(a.rows):
        r = json.loads(l); rowsx[r["id"]] = r
files = {}
for d in a.crops.split(","):
    for p in glob.glob(f"{d}/**/*.jpg", recursive=True): files[os.path.basename(p)[:-4]] = p
CH = {c: i + 1 for i, c in enumerate("PNBRQKpnbrqk")}
def fen_labels(fen):
    y = [0] * 64
    for k, row in enumerate(fen.split("/")):
        f = 0
        for ch in row:
            if ch.isdigit(): f += int(ch)
            else: y[(7 - k) * 8 + f] = CH[ch]; f += 1
    return y
stage = os.path.expanduser(f"~/ds_stage/{a.name}"); n = 0
seen = set()
with open(a.out, "a") as fo:
    for fp in a.labels.split(","):
        for l in open(fp):
            r = json.loads(l)
            if not r.get("accepted") or r["id"] in seen or r["id"] not in files: continue
            seen.add(r["id"]); x = rowsx.get(r["id"], {})
            split = x.get("split") or a.split
            h, w = r["shape"]
            el, az = pose(r["corners"], w, h)
            grp = r["video"]
            rel = f"images/{a.name}/{split}/{grp}/{r['id']}.jpg"
            os.makedirs(os.path.dirname(f"{stage}/{rel}"), exist_ok=True)
            os.system(f"cp '{files[r['id']]}' '{stage}/{rel}'")
            row = {"path": rel, "store": "drive", "source": a.source, "split": split, "group": grp, "licence": a.licence,
                   "corners": [[round(p, 2) for p in c] for c in r["corners"]], "labels": fen_labels(r["fen"]), "fen": r["fen"],
                   "validated": f"FEN occupancy agrees with our occupancy read on {r['agree']}/64 squares, rotation margin {r['agree']-r['second']} (>=62 and >=6 required)",
                   "elev": round(el, 1), "az": round(az, 1), "W": w, "H": h, "agree": r["agree"], "frame_kind": a.kind,
                   "pos_id": x.get("pos_id", f"{grp}_{r['id']}"), "id": r["id"]}
            fo.write(json.dumps(row) + "\n"); n += 1
print("exported", n, "of", len(seen), "accepted")
if a.upload and n:
    subprocess.run(["rclone", "copy", stage, "Pathfinder:chess_data", "--transfers", "4", "--checkers", "8", "-q"], check=True)
    ls = subprocess.run(["rclone", "size", f"Pathfinder:chess_data/images/{a.name}", "--json"], capture_output=True, text=True).stdout
    print("drive", ls.strip())
    if json.loads(ls)["count"] >= n:
        subprocess.run(["rm", "-rf", stage]); print("local staging removed")
