"""#345: board-1/board-4 squares reachable per (arm mount offset m, extra end travel e), from slide_scan.py SS lines (design analysis, pure python, seconds).
Usage: python offset_overhang_table.py LABEL=ss.log [LABEL=ss.log ...] [--board 1|4]
A square counts for board 1 when some carriage dx (mm from the board centre) at or above dmin = LO + m - e - C1 grasps it (king height 'k', the harder one); for board 4 at or below dmax = HI + m + e - C4.
LO, HI = rail_stops.Limits.table() limits (184.7, 2253.7 mm), C1, C4 = the first and last board centres (262.2, 2152.2 mm as in the #345 handoff); m = pan axis minus platform centre (today +48)."""
import json
import sys

LO, HI, C1, C4 = 184.7, 2253.7, 262.2, 2152.2
SQ = [f + r for f in "abcdefgh" for r in "12345678"]
args = [a for a in sys.argv[1:] if "=" in a]
board = 4 if "--board" in sys.argv and sys.argv[sys.argv.index("--board") + 1] == "4" else 1
for a in args:
    label, path = a.split("=", 1)
    line = next(l for l in open(path) if l.startswith("SS "))
    r = json.loads(line[3:])["reach"]
    print(f"\n{label}  (board {board}; squares of 64 reachable at the king grasp height)")
    es = list(range(0, 301, 50))
    print("  m \\ e " + "".join(f"{e:>6}" for e in es))
    for m in range(-150, 51, 25):
        row = []
        for e in es:
            if board == 1:
                dmin = LO + m - e - C1
                row.append(sum(any(x >= dmin for x in r[s]["k"]) for s in SQ))
            else:
                dmax = HI + m + e - C4
                row.append(sum(any(x <= dmax for x in r[s]["k"]) for s in SQ))
        print(f"{m:>7} " + "".join(f"{v:>6}" for v in row))
