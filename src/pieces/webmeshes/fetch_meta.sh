#!/bin/bash
# Objaverse 1.0 metadata (160 shards) -> objects whose name / tags / categories / description mention chess
cd ~/chess180/assets_ext/piece_models/_index && mkdir -p meta
seq 0 159 | xargs -P 6 -I{} sh -c "f=\$(printf \"000-%03d\" {}); [ -s meta/\$f.json.gz ] || curl -sS -L --retry 3 --max-time 300 -o meta/\$f.json.gz https://huggingface.co/datasets/allenai/objaverse/resolve/main/metadata/\$f.json.gz"
echo "shards: $(ls meta | wc -l), $(du -sh meta | cut -f1)"
~/chess180/.venv/bin/python - <<"PY"
import glob, gzip, json, re, collections
P = json.load(gzip.open("object-paths.json.gz"))
L = json.load(gzip.open("lvis-annotations.json.gz"))
lvis = {a["uid"] if isinstance(a, dict) else a for a in L.get("chessboard", [])}
pat = re.compile(r"chess|\bpawn\b|\brook\b|staunton", re.I)
out = []
for f in sorted(glob.glob("meta/*.json.gz")):
    try: M = json.load(gzip.open(f))
    except Exception as e:
        print("bad shard", f, repr(e)[:80]); continue
    for uid, a in M.items():
        tags = " ".join(t.get("name", "") for t in a.get("tags", []) or [])
        cats = " ".join(c.get("name", "") for c in a.get("categories", []) or [])
        name = a.get("name") or ""
        hit_name, hit_tag = bool(pat.search(name)), bool(pat.search(tags))
        if not (hit_name or hit_tag or uid in lvis): continue
        ar = a.get("archives", {}).get("glb", {}) or {}
        out.append({"uid": uid, "name": name, "tags": tags[:300], "categories": cats, "license": a.get("license"), "user": (a.get("user") or {}).get("username"),
                    "url": a.get("viewerUrl"), "faces": a.get("faceCount"), "vertices": a.get("vertexCount"), "size": ar.get("size"), "path": P.get(uid),
                    "lvis_chessboard": uid in lvis, "hit_name": hit_name, "hit_tag": hit_tag, "desc": (a.get("description") or "")[:200]})
json.dump(out, open("objaverse_chess.json", "w"), indent=0)
print("chess-related objects:", len(out), "| in name:", sum(o["hit_name"] for o in out), "| LVIS chessboard:", sum(o["lvis_chessboard"] for o in out))
print("licences:", collections.Counter(o["license"] for o in out).most_common())
sz = [o["size"] or 0 for o in out]
print("total GLB size GB:", round(sum(sz) / 1e9, 2), "| under 20 MB each:", sum(s < 20e6 for s in sz))
kw = collections.Counter()
for o in out:
    n = (o["name"] + " " + o["tags"]).lower()
    for w in ("set", "board", "pawn", "knight", "king", "queen", "rook", "bishop", "low poly", "lowpoly", "staunton", "scan", "photogrammetry"):
        kw[w] += w in n
print("keywords:", dict(kw))
PY
echo META_DONE
