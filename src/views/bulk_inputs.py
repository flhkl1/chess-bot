# ruff: noqa: SIM115
"""Bulk ViewCrafter input set (about 240 clips) for R3, with the SAME source photos usable by R1 (equal-source comparison).

  python src/views/bulk_inputs.py      # -> data/pieces/real/colab_inputs_bulk/<id>.{jpg,json} + src/views/bulk_manifest.json
All source photos are ChessReD2K TRAIN photos. Groups (each photo gets ONE target camera; 25 frames per clip):
  lao_elev : 140 photos with elevation < 45 deg; half get "elev_to80" (camera rises toward 80 deg, at most +45), half "elev_p20" (+20 deg)
  lao_az   : 40 White-half photos (azimuth clips drift from their labels in the phase-2 samples, so fewer) (az < 90 or >= 270); azimuth +-90 toward the Black half (az in [0,90): d_phi +90, az in [270,360): -90)
  full     : 60 other photos, one of elev_p20 / elev_m15 / az_p45 / az_m45 (general views for the full-data arm)
The manifest (ids, group, target; no images) is committed so training can map clips back to photos. Photos only inside a 16:9 window."""

import json
import os
import sys

import numpy as np

sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), "src/data", "src/board"]
from chessred import ChessReD
from prepare_inputs import window_ok, write_input

ds = ChessReD("data/chessred")
ang = {x["iid"]: x for x in json.load(open("results/pieces/real/chessred2k_angles.json"))}
tr = sorted(i for i in ds.split_ids("chessred2k/train") if i in ds.corners)
rng = np.random.default_rng(7)
rng.shuffle(tr)
ok = [i for i in tr if window_ok(ds, i)]
white = lambda i: ang[i]["az"] < 90 or ang[i]["az"] >= 270  # noqa: E731
used, man = set(), []


def take(group, cond, n, target_fn):
    k = 0
    for i in ok:
        if i in used or not cond(i):
            continue
        used.add(i)
        man.append({"id": int(i), "group": group, "targets": [target_fn(i, k)], "elev": ang[i]["elev"], "az": ang[i]["az"]})
        k += 1
        if k == n:
            break
    assert k == n, (group, k)


take("lao_elev", lambda i: ang[i]["elev"] < 45, 140, lambda i, k: "elev_to80" if k % 2 == 0 else "elev_p20")
take("lao_az", white, 40, lambda i, k: "az_p90" if ang[i]["az"] < 90 else "az_m90")
take("full", lambda i: True, 60, lambda i, k: ["elev_p20", "elev_m15", "az_p45", "az_m45"][k % 4])
out = "data/pieces/real/colab_inputs_bulk"
os.makedirs(out, exist_ok=True)
for m in man:
    write_input(ds, ang, m["id"], out, {"targets": m["targets"], "group": m["group"]})
json.dump(man, open("src/views/bulk_manifest.json", "w"), indent=0)
from collections import Counter

print(len(man), "clips", Counter(m["group"] for m in man), Counter(m["targets"][0] for m in man))
