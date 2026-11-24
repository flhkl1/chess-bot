"""Deterministic fit / held-out split of the 45 human-labelled boards BY GROUP (author/dataset/look), so no look appears in both halves.
Boards I had already looked at while building tools (the first 7 CC boards: calibration, confident-wrong squares) are marked `seen` and
reported separately; boards with hidden squares (label -1) are kept for evaluation (hidden squares ignored) but excluded from fine-tuning.
  python human45_split.py items_human45.json out_prefix"""
import json
import sys

import numpy as np

SEEN = {"commons_fccf83c3c88b", "commons_9cd93e084397", "commons_cf6e2f7fd474", "commons_61638c17cf0b", "commons_cb7cfb066ffb", "commons_b44d4d6e2c44", "commons_596cb655cb31"}
items = json.load(open(sys.argv[1]))
groups = sorted({f'{x["src"]}|{x["video"]}' for x in items})
rng = np.random.default_rng(0)
order = list(rng.permutation(len(groups)))
fit_g = {groups[i] for i in order[: len(groups) // 2]}
out = {"fit": [], "held": []}
for x in items:
    x = dict(x)
    x["seen"] = any(s in x["id"] for s in SEEN)
    x["hidden"] = int(sum(1 for v in x["y"] if v < 0))
    out["fit" if f'{x["src"]}|{x["video"]}' in fit_g else "held"].append(x)
for k, v in out.items():
    json.dump(v, open(f"{sys.argv[2]}_{k}.json", "w"))
    print(k, len(v), "boards;", sum(x["seen"] for x in v), "seen;", sum(x["hidden"] > 0 for x in v), "with hidden squares;", len({f'{x["src"]}|{x["video"]}' for x in v}), "groups;", {s: sum(1 for x in v if x["src"] == s) for s in ("cc20", "lacrosse12", "lerobot13")})
