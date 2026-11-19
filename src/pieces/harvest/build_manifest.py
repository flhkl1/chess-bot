"""Merge data/harvest/out/<source>.jsonl into one dataset-format manifest with splits assigned by whole event/video group (no group in two splits), and print the per-source /
per-elevation-bin counts. python build_manifest.py   -> data/harvest/out/harvest_manifest.jsonl and out/report.json
Split rule: test = whole held-out events (FIDE Candidates if present, else the Total Chess window _w3), val = Turkey Bowl last-round video 7RwhXfojp9o, rest train."""
import glob, json, os, zlib
from collections import Counter, defaultdict
OUT = "data/harvest/out"
rows = [json.loads(l) for f in sorted(glob.glob(f"{OUT}/*.jsonl")) if not f.endswith(("harvest_manifest.jsonl",)) for l in open(f)]
srcs = {r["source"] for r in rows}
test_src = "fidecandidates" if "fidecandidates" in srcs else None
for r in rows:
    v = r["video"]
    if test_src and r["source"] == test_src: r["split"] = "test"
    elif not test_src and v.startswith("4XWUPJibtvg_w3"): r["split"] = "test"
    elif v.startswith("7RwhXfojp9o"): r["split"] = "val"
    elif r["source"] in ("robertramirez", "totalchess"): r["split"] = "train"
    else:  # scale-up events: whole event in one split (crc32 of the event key): ~12% val, ~12% test, rest train
        h = zlib.crc32(r["source"].encode()) % 100
        r["split"] = "val" if h < 12 else "test" if h < 24 else "train"
    r["group"] = r["source"] if r["source"] not in ("robertramirez", "totalchess") else r["video"]
BINS = [(0, 30), (30, 45), (45, 65), (65, 91)]
with open(f"{OUT}/harvest_manifest.jsonl", "w") as f:
    for r in rows: f.write(json.dumps(r) + "\n")
rep = {}
for r in rows:
    s = rep.setdefault(r["source"], {"frames": 0, "positions": set(), "videos": set(), "sets": set(), "elev": Counter(), "split": Counter()})
    s["frames"] += 1; s["positions"].add(r["fen"]); s["videos"].add(r["video"].split("_w")[0]); s["sets"].add(r["set"]); s["split"][r["split"]] += 1
    s["elev"][next(f"{a}-{b}" for a, b in BINS if a <= r["elev"] < b)] += 1
out = {k: {"frames": v["frames"], "positions": len(v["positions"]), "videos": len(v["videos"]), "sets": len(v["sets"]), "elev": dict(v["elev"]), "split": dict(v["split"])} for k, v in rep.items()}
out["TOTAL"] = {"frames": len(rows), "positions": len({r["fen"] for r in rows}), "videos": len({r["video"].split("_w")[0] for r in rows}), "split": dict(Counter(r["split"] for r in rows)), "elev": dict(Counter(next(f"{a}-{b}" for a, b in BINS if a <= r["elev"] < b) for r in rows))}
json.dump(out, open(f"{OUT}/report.json", "w"), indent=1)
print(json.dumps(out, indent=1))
