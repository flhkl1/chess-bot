"""Objaverse chess-related objects -> the ones worth downloading (chess in name or tags, licence that allows use and modification, at most 25 MB)."""
import collections
import json
import re

A = json.load(open("_index/objaverse_chess.json"))
chess = re.compile(r"chess|staunton", re.I)
keep, why = [], collections.Counter()
for o in A:
    text = o["name"] + " " + o["tags"]
    if not (chess.search(text) or o["lvis_chessboard"]):
        why["no chess in name/tags"] += 1
    elif o["license"] not in ("by", "cc0", "by-sa"):
        why["licence " + str(o["license"])] += 1
    elif not o["path"]:
        why["no file"] += 1
    elif (o["size"] or 0) > 25e6:
        why["over 25 MB"] += 1
    else:
        keep.append(o)
json.dump(keep, open("objaverse/manifest.json", "w"), indent=0)
with open("objaverse/urls.txt", "w") as f:
    for o in keep:
        f.write(o["uid"] + " https://huggingface.co/datasets/allenai/objaverse/resolve/main/" + o["path"] + "\n")
print("kept", len(keep), "of", len(A), "| dropped:", dict(why))
print("download size GB:", round(sum(o["size"] or 0 for o in keep) / 1e9, 2), "| licences:", dict(collections.Counter(o["license"] for o in keep)))
print("authors:", len({o["user"] for o in keep}))
kw = collections.Counter()
for o in keep:
    n = o["name"].lower()
    for w in ("set", "board", "pawn", "knight", "king", "queen", "rook", "bishop"):
        kw[w] += w in n
print("in the object name:", dict(kw))
