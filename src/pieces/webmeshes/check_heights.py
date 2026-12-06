"""Cross-check of shape-typed pieces against the height order inside their own source model (king tallest, pawn shortest, queen above the rest).

  python -I check_heights.py LIB_DIR [LIB_DIR ...]      prints the sets that break the order; rel_h is only meaningful for set files
"""
import collections
import json
import os
import sys

if __name__ == "__main__":
    num = {}
    if os.path.exists("complete_sets.json"):
        num = {(m["lib"], m["set"]): m["n"] for m in json.load(open("complete_sets.json"))}
    for d in sys.argv[1:]:
        S = collections.defaultdict(list)
        for e in json.load(open(d + "/index.json")):
            S[e["set"]].append(e)
        mixed = [E for E in S.values() if len({e["type"] for e in E}) >= 2 and not all(e["tier"] in "AB" for e in E)]
        flagged = 0
        for E in mixed:
            mx = collections.defaultdict(float)
            for e in E:
                mx[e["type"]] = max(mx[e["type"]], e["rel_h"])
            why = []
            if "K" in mx and any(mx[t] > mx["K"] + 0.02 for t in mx if t != "K"):
                why.append("K not tallest")
            if "Q" in mx and any(mx[t] > mx["Q"] + 0.02 for t in "BNRP" if t in mx):
                why.append("Q below another")
            if "P" in mx and any(mx[t] < mx["P"] - 0.02 for t in mx if t != "P"):
                why.append("P not shortest")
            if why:
                flagged += 1
                E = sorted(E, key=lambda e: "KQRBNP".index(e["type"]))
                print(d, num.get((d, E[0]["set"]), "-"), E[0]["set"][:10], str(E[0]["author"])[:16], "|", " ".join("%s%s:%.2f" % (e["type"], e["tier"], e["rel_h"]) for e in E), "|", "; ".join(why))
        print(d, "| sets with shape-typed pieces and two or more types:", len(mixed), "| flagged:", flagged)
