"""Diagnose a failed ply from its trace: for the pieces involved, (1) where they were relative to their nominal squares at the start of the ply (already
off the square before the grasp = an earlier release slide), and (2) how far each moved during each attempt's frames (pushed by the closing jaw).
Attempts = the aborted attempts stored in the trace plus the last one (the frames of the ply still in q).

  python diag_ply.py --ik-root <ik_chess dir> --prefix chunk10_mu04/g010 --ply 20 --pieces b_K_0:e8 b_R_1:h8
"""
import argparse
import json
import pickle
import sys
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--ik-root", type=Path, required=True)
ap.add_argument("--prefix", type=Path, required=True)
ap.add_argument("--ply", type=int, required=True)
ap.add_argument("--pieces", nargs="+", required=True, help="<piece name>:<its square at the start of the ply>")
ap.add_argument("--targets", nargs="*", default=[], help="<piece name>:<square it should end on>")
a = ap.parse_args()
sys.path.insert(0, str(a.ik_root))
from ik_chess import scene  # noqa: E402

z = np.load(str(a.prefix) + ".trace.npz", allow_pickle=False)
meta = pickle.loads(z["meta"].tobytes())
L = meta["layout"]
model, mm = scene.build(L, arm=meta["arm"], style=meta["style"])
q, plyarr = z["q"], z["ply"]
ev = json.loads(str(z["events"]))
ab = json.loads(str(z["aborted"]))
abq = z["aborted_q"]
print("aborted attempts in the trace:", [(x["ply"], x["attempt"], x["frames"]) for x in ab])
segs, pos = [], 0
for x in ab:
    if x["ply"] == a.ply:
        segs.append((f"aborted attempt {x['attempt']}", abq[pos:pos + x["frames"]], x["events"]))
    pos += x["frames"]
fr = np.flatnonzero(plyarr == a.ply)
segs.append(("last attempt (ply frames in q)", q[fr[0]:fr[-1] + 1], [e for e in ev if fr[0] <= e["frame"] <= fr[-1]]))
for spec in a.pieces:
    name, sq = spec.split(":")
    ad = model.joint(model.body(name).jntadr[0]).qposadr[0]
    nom = np.asarray(L.square_xy(sq), float)[:2]
    p0 = q[fr[0]][ad:ad + 2]
    print(f"{name}: at the start of ply {a.ply} it sits {np.linalg.norm(p0 - nom) * 1000:.1f} mm from the centre of {sq} (offset {np.round((p0 - nom) * 1000, 1).tolist()} mm)")
    for label, Q, evs in segs:
        if len(Q) < 2 or Q.shape[1] <= ad + 2:
            print(f"   {label}: {len(Q)} frames, no usable rows")
            continue
        d = np.linalg.norm(Q[:, ad:ad + 2] - Q[0][ad:ad + 2], axis=1) * 1000
        first = int(np.argmax(d > 0.5)) if (d > 0.5).any() else None
        print(f"   {label}: {len(Q)} frames; {name} moved at most {d.max():.1f} mm during the attempt (first > 0.5 mm at frame {first} of {len(Q)}); events: {[(e['type'], e.get('piece'), e.get('text')) for e in evs][:8]}")

for spec in a.targets:
    name, sq = spec.split(":")
    ad = model.joint(model.body(name).jntadr[0]).qposadr[0]
    nom = np.asarray(L.square_xy(sq), float)[:2]
    end = q[fr[-1]][ad:ad + 2]
    print(f"{name}: at the end of the ply it sits {np.linalg.norm(end - nom) * 1000:.1f} mm from the centre of {sq} (offset {np.round((end - nom) * 1000, 1).tolist()} mm)")
