#!/usr/bin/env python3
"""Backlash / deadband analysis for the real arm (procedure: docs/STRUCTURAL_VERIFICATION.md, section 9).

Input: a CSV `joint,approach,dial_mm,lever_mm` with one row per reading, where for every joint you sweep the joint to +target from below ('up') and to the same
target from above ('down') a few times and read the dial gauge (or ruler) at the TCP in mm; `lever_mm` is the distance from that joint's axis to the gauge contact point.
Output per joint: the lash (up-down difference of the mean reading) in mm and in degrees, its repeatability (std), and the worst-case TCP error at the far square
(pan 0.71 m, lift 0.51, elbow 0.32, wrist 0.16 m levers; budget 13 mm worst case / 7 mm RSS assumes +-0.5 deg per joint).

  python backlash_analyze.py readings.csv
"""
import csv
import math
import sys
from collections import defaultdict

LEVER_FAR_M = {"shoulder_pan": 0.71, "shoulder_lift": 0.51, "elbow_flex": 0.32, "wrist_flex": 0.16}


def main(fn):
    d = defaultdict(lambda: defaultdict(list)); lev = {}
    for r in csv.DictReader(open(fn)):
        d[r["joint"]][r["approach"]].append(float(r["dial_mm"])); lev[r["joint"]] = float(r["lever_mm"])
    tot = 0.0; rss = 0.0
    for j, a in d.items():
        mu = {k: sum(v) / len(v) for k, v in a.items()}; sd = max((math.sqrt(sum((x - mu[k]) ** 2 for x in v) / max(len(v) - 1, 1)) for k, v in a.items()), default=0.0)
        lash_mm = abs(mu["up"] - mu["down"]); lash_deg = math.degrees(lash_mm / lev[j]); half = 0.5 * lash_deg
        far = math.radians(half) * LEVER_FAR_M.get(j, 0.3) * 1000.0
        tot += far; rss += far ** 2
        print(f"{j:14s} lash {lash_mm:.2f} mm at {lev[j]:.0f} mm = {lash_deg:.2f} deg (+-{half:.2f}), repeatability sd {sd:.2f} mm, TCP error at the far square +-{far:.1f} mm")
    print(f"far-square worst case (sum) +-{tot:.1f} mm, RSS +-{math.sqrt(rss):.1f} mm (paper budget 13 / 7 mm)")


if __name__ == "__main__":
    main(sys.argv[1])
