#!/usr/bin/env python
"""export.py queue.jsonl answers.jsonl out.jsonl -> {"frame","sq","label"} per numeric answer; bad frames listed."""
import json, sys

q, a, out = sys.argv[1:4]
items = {}
for l in open(q):
    if l.strip():
        d = json.loads(l); items[d["qid"]] = d
ans = {}
for l in open(a):
    if l.strip():
        d = json.loads(l)
        if d.get("answer") is None: ans.pop(d["qid"], None)
        else: ans[d["qid"]] = d["answer"]
bad, n, cant = set(), 0, 0
with open(out, "w") as f:
    for qid, v in ans.items():
        it = items.get(qid)
        if not it: continue
        if v == "bad": bad.add(it["image"])
        elif v == "cant": cant += 1
        else:
            f.write(json.dumps({"frame": it["image"], "sq": it["sq"], "label": v}) + "\n"); n += 1
print(f"{n} corrections -> {out}; {cant} can't-tell; {len(bad)} bad frames:")
for b in sorted(bad): print("  bad", b)
