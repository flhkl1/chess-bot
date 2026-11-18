"""Acceptance statistics per source/split/round from data/pieces/multiset/labels/<round>/*.jsonl (latest record per id wins within a round).  python accept_stats.py r0 [r1 ...]"""
import glob
import json
import sys
from collections import Counter, defaultdict

M = "data/pieces/multiset"
for rnd in sys.argv[1:]:
    rs = {}
    for f in sorted(glob.glob(f"{M}/labels/{rnd}/*.jsonl")):
        for ln in open(f):
            r = json.loads(ln)
            rs[(r["src"], r["split"], r["id"])] = r
    by = defaultdict(list)
    for (s, sp, _), r in rs.items():
        by[(s, sp)].append(r)
    for k, v in sorted(by.items()):
        vids = defaultdict(list)
        for r in v:
            vids[r["video"]].append(r["accepted"])
        why = Counter("accepted" if r["accepted"] else ("no_candidate" if not r.get("ncand") else ("ambiguous_rotation" if r.get("agree", 0) >= 62 else "low_agreement")) for r in v)
        print(f"{rnd} {k[0]:9s} {k[1]:10s} frames {len(v):6d} accepted {sum(r['accepted'] for r in v):6d} ({100 * sum(r['accepted'] for r in v) / len(v):.1f}%) videos {len(vids)} with>=1 accepted {sum(any(a) for a in vids.values())}  {dict(why)}")

if len(sys.argv) > 2 or True:  # cumulative acceptance over the given rounds (an id accepted in any round counts)
    cum = {}
    for rnd in sys.argv[1:]:
        for f in sorted(glob.glob(f"{M}/labels/{rnd}/*.jsonl")):
            for ln in open(f):
                r = json.loads(ln)
                k = (r["src"], r["split"], r["id"])
                if k not in cum or (r["accepted"] and not cum[k]["accepted"]):
                    cum[k] = r
    tot = defaultdict(lambda: [0, 0, set(), set()])
    for (s, sp, _), r in cum.items():
        t = tot[(s, sp)]
        t[0] += 1
        t[1] += r["accepted"]
        t[2].add(r["video"])
        if r["accepted"]:
            t[3].add(r["video"])
    for k, t in sorted(tot.items()):
        print(f"CUMULATIVE {'+'.join(sys.argv[1:])} {k[0]:9s} {k[1]:10s} frames {t[0]:6d} accepted {t[1]:6d} ({100 * t[1] / t[0]:.1f}%) videos {len(t[2])} with >=1 accepted {len(t[3])}")
