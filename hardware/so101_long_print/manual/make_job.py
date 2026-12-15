"""Helpers: turn scene.json + a pose into Blender job objects."""
import json, pathlib, numpy as np
HERE = pathlib.Path(__file__).parent
COL = {"old": (0.95, 0.62, 0.58), "new": (1.0, 0.45, 0.05), "reused": (0.82, 0.83, 0.85), "servo": (0.13, 0.13, 0.15), "steel": (0.55, 0.60, 0.66), "spring": (0.70, 0.72, 0.76)}
def scene(name="scene.json"): return json.load(open(HERE/name))
def objs(S, pose, only=None, hide=(), offsets=None, col=None):
    out = []; offsets = offsets or {}
    for p in S["parts"]:
        if (only and p["id"] not in only) or p["id"] in hide: continue
        M = np.array(S["poses"][pose][p["id"]]); M = M.copy(); M[:3, 3] += np.array(offsets.get(p["id"], (0, 0, 0)))
        out.append(dict(id=p["id"], stl=p["stl"], scale=p["scale"], M=M.tolist(), col=(col or {}).get(p["id"], COL[p["cls"]])))
    return out
def cam(target, az, el, ortho, dist=1.5): return dict(target=list(map(float, target)), az=az, el=el, ortho=ortho, dist=dist)
