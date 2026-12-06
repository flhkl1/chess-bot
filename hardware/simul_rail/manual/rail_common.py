"""Helpers shared by the step builders: parts.json -> Blender objects (metres) with offsets and colour overrides, primitives for tools and marks."""
import json, pathlib, math
import numpy as np
import hw
import os
WORK = pathlib.Path(os.environ.get("RAIL_WORK", str(pathlib.Path.home()/".cache/claude-scratch/railman/work")))
P = json.load(open(WORK/"parts.json")); PARTS = P["parts"]; C = P["consts"]
BLUE = (0.1, 0.4, 0.95); RED = (0.85, 0.15, 0.15); DARKC = (0.13, 0.13, 0.15); STEEL = (0.55, 0.60, 0.66); LIGHT = (0.85, 0.86, 0.9); ORANGE = (1.0, 0.45, 0.05)
def group(*g): return [k for k, v in PARTS.items() if v["group"] in g]
def objs(ids, offsets=None, col=None):
    offsets = offsets or {}; col = col or {}; out = []
    for k in ids:
        M = np.eye(4); M[:3, 3] = np.array(offsets.get(k, (0, 0, 0)), float)/1000.0
        out.append(dict(id=k, stl=PARTS[k]["stl"], scale=0.001, M=M.tolist(), col=col.get(k, PARTS[k]["col"])))
    return out
def cam(target_mm, az, el, ortho_m): return dict(target=[x/1000.0 for x in target_mm], az=az, el=el, ortho=ortho_m, dist=3.0)
def pbox(c_mm, size_mm, col, name="box"):
    M = np.eye(4); M[:3, 3] = np.array(c_mm, float)/1000.0
    return dict(prim="box", M=M.tolist(), size=[s/1000.0 for s in size_mm], col=col, name=name)
def pcyl(p0_mm, p1_mm, r_mm, col, name="cyl", seg=24):
    o = hw.solid_cyl(np.array(p0_mm, float)/1000.0, np.array(p1_mm, float)/1000.0, r_mm/1000.0, col, seg); o["name"] = name; return o
def parrow(p0_mm, p1_mm, col=BLUE, r_mm=2.5):
    o = hw.arrow(np.array(p0_mm, float)/1000.0, np.array(p1_mm, float)/1000.0, r=r_mm/1000.0, col=col); return o
def pline(p0_mm, p1_mm, col=BLUE, r_mm=1.0):
    return hw.line(np.array(p0_mm, float)/1000.0, np.array(p1_mm, float)/1000.0, r=r_mm/1000.0, col=col)
def pdisc(c_mm, r_mm, col, z_mm=0.4, h_mm=0.5): return pcyl([c_mm[0], c_mm[1], z_mm], [c_mm[0], c_mm[1], z_mm+h_mm], r_mm, col)
