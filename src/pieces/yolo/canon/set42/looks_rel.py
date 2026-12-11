"""The real looks of a rig session as camera poses relative to the piece looked at, for render_set42.py.

  python looks_rel.py SAMPLES.json OUT.json

SAMPLES.json: the session's look frames with their measured camera pose (T_cam_meas, camera to board, metres), the piece's position on
the board (piece_est_mm) and the jaw opening. Looks with the piece in the jaws (the place half of a move) have no free piece in view and
are left out by render_set42.py (jaw_deg < 10).
"""
import json
import sys

import numpy as np

d = json.load(open(sys.argv[1]))
out = []
for f in d["frames"]:
    if not f.get("T_cam_meas") or not f.get("piece_est_mm"):
        continue
    T = np.array(f["T_cam_meas"], float)
    p = np.array(f["piece_est_mm"], float)[:2]
    tag = f["tag"]
    if tag.startswith(("pre", "post")):
        grp = "".join(c for c in tag if c.isalpha())
    else:
        grp = ("place_" if tag.startswith("p") else "") + "".join(c for c in tag.lstrip("p") if c.isalpha())
    T[:2, 3] -= p / 1000
    out.append(dict(file=f["file"], run=f["run"], tag=tag, grp=grp, jaw_deg=f["jaw_deg"], piece_mm=p.round(2).tolist(), T_rel=T.round(6).tolist()))
json.dump(dict(K=d["K"], looks=out), open(sys.argv[2], "w"))
print(len(out), "looks;", {g: sum(o["grp"] == g for o in out) for g in sorted({o["grp"] for o in out})})
