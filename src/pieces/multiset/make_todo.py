"""ids still to label for round N: every fetched crop of every split minus the ids accepted in the given earlier rounds.  python make_todo.py OUT_TAG r0 r1 -> labels/todo_<tag>_<src>_<split>.json"""
import glob
import json
import os
import sys

M = "data/pieces/multiset"
tag, rounds = sys.argv[1], sys.argv[2:]
acc = set()
for rnd in rounds:
    for f in glob.glob(f"{M}/labels/{rnd}/*.jsonl"):
        for ln in open(f):
            r = json.loads(ln)
            if r["accepted"]:
                acc.add(r["id"])
for src in ("yunker", "chessflow"):
    for sp in ("train", "validation", "test"):
        ids = []
        for d in glob.glob(f"{M}/crops/{src}_{sp}_s*"):
            if os.path.isdir(d) and os.path.isdir(f"{d}/{sp}"):
                ids += [f[:-4] for f in os.listdir(f"{d}/{sp}") if f.endswith(".jpg")]
        todo = sorted(i for i in ids if i not in acc)
        if todo:
            json.dump(todo, open(f"{M}/labels/todo_{tag}_{src}_{sp}.json", "w"))
            print(src, sp, len(ids), "fetched,", len(todo), "to label")
