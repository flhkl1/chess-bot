"""Second Objaverse pick: chess sets and pieces of 25 to 60 MB (left out of the first pick for size), usable licence, name says chess or a piece type."""
import json
import os
import re

A = json.load(open("_index/objaverse_chess.json"))
want = re.compile(r"chess|ajedrez|schach|pawn|rook|bishop|knight|\bking\b|queen", re.I)
skip = re.compile(r"mvs_training|tarkin|sidious|leia|gandalf|vader|table|statue|vine|\bleg\b|room|park|figure stand", re.I)
keep = [o for o in A if 25e6 < (o["size"] or 0) <= 60e6 and o["license"] in ("by", "cc0", "by-sa") and o["path"] and want.search(o["name"]) and not skip.search(o["name"])
        and (o["faces"] or 0) <= 1_500_000]
have = {o["uid"] for o in json.load(open("objaverse/manifest.json"))}
keep = [o for o in keep if o["uid"] not in have]
os.makedirs("objaverse_big/glb", exist_ok=True)
json.dump(keep, open("objaverse_big/manifest.json", "w"), indent=0)
with open("objaverse_big/urls.txt", "w") as f:
    for o in keep:
        f.write(o["uid"] + " https://huggingface.co/datasets/allenai/objaverse/resolve/main/" + o["path"] + "\n")
print("added", len(keep), "| GB", round(sum(o["size"] for o in keep) / 1e9, 2))
