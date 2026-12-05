import json, sys
from pathlib import Path
D = Path(sys.argv[1])


def load(p):
    return {r["i"]: r for r in json.loads(Path(p).read_text())}


def cat(r):
    if r["lenient"]:
        return "success"
    if not r["gripped"]:
        return "never gripped"
    if not r["lifted"]:
        return "gripped, never lifted"
    if not r["transported"]:
        return "lifted, then lost"
    return "placed badly"


CATS = ["success", "lifted, then lost", "gripped, never lifted", "never gripped", "placed badly"]
runs = {"run2_n5 (old hand-off, L4)": D / "run2_n5.json", "base_n5 (old hand-off, T4)": D / "base_n5/trials.json",
        "hc_n5 (fix)": D / "hc_n5/trials.json", "sc_n5 (fix + scripted close)": D / "sc_n5/trials.json",
        "run2_n15 (old hand-off, L4)": D / "run2_n15.json", "hc_n15 (fix)": D / "hc_n15/trials.json",
        "sc_n15 (fix + scripted close)": D / "sc_n15/trials.json"}
R = {k: load(p) for k, p in runs.items() if p.exists()}
print("%-32s %4s %8s %7s %7s %6s %11s %8s %8s | " % ("run", "n", "lenient", "strict", "gripped", "lifted", "transported", "toppled", "timeout")
      + " | ".join(CATS[1:]))
for k, rs in R.items():
    v = list(rs.values())
    c = {x: sum(cat(r) == x for r in v) for x in CATS}
    print("%-32s %4d %8d %7d %7d %6d %11d %8d %8d | " % (k, len(v), c["success"], sum(r["success"] for r in v),
          sum(r["gripped"] for r in v), sum(r["lifted"] for r in v), sum(r["transported"] for r in v),
          sum(r["toppled"] for r in v), sum(r["timed_out"] for r in v)) + " | ".join(str(c[x]) for x in CATS[1:]))
for n in ("5", "15"):
    old = R.get(f"run2_n{n} (old hand-off, L4)")
    if not old:
        continue
    for k in R:
        if not k.startswith(("hc_n" + n + " ", "sc_n" + n + " ", "base_n" + n + " ")):
            continue
        new = R[k]
        print(f"\n{k} vs run2_n{n}: where the old failures went")
        for x in CATS:
            ids = [i for i in old if cat(old[i]) == x and i in new]
            if not ids:
                continue
            to = {}
            for i in ids:
                to[cat(new[i])] = to.get(cat(new[i]), 0) + 1
            print(f"  old {x:24s} {len(ids):3d} -> " + ", ".join(f"{y} {to[y]}" for y in CATS if y in to))
