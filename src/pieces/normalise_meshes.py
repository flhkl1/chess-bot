# ruff: noqa: SIM115
"""Normalise raw image-to-3D meshes into the renderer's piece frame (geometry only, colours dropped).

  data/pieces/tripo/venv/bin/python src/pieces/normalise_meshes.py data/pieces/meshes/tripo data/pieces/meshes/lib_tripo \
      subprojects/piece-recognition/photo_manifest.json
Frame: z up, base at z=0, vertical axis through x=y=0, height = 1 (the renderer scales to the type's height),
base radius reported in the index. Steps: largest component, up axis = the raw first axis (TripoSR keeps the photo's vertical there), base end = the end with the wider cross-section,
Taubin smoothing (removes marching-cubes stair-steps), vertex colours dropped.
"""

import json
import os
import sys

import numpy as np
import trimesh

src, out, manifest = sys.argv[1:4]
os.makedirs(out, exist_ok=True)
index = []
for m in json.load(open(manifest)):
    f = os.path.join(src, m["id"] + ".obj")
    if not os.path.exists(f):
        continue
    mesh = trimesh.load(f, process=True, force="mesh")
    parts = mesh.split(only_watertight=False)
    mesh = max(parts, key=lambda p: len(p.faces))
    V = np.asarray(mesh.vertices, float)
    ext = V.max(0) - V.min(0)
    up = 0  # TripoSR output keeps the photo's vertical on its first axis (true for all 48 meshes; longest-axis fails on squat pieces)
    V = V[:, [i for i in range(3) if i != up] + [up]]  # (h1, h2, up)
    lo, hi = V[:, 2].min(), V[:, 2].max()
    H = hi - lo
    w_lo = V[V[:, 2] < lo + 0.12 * H][:, :2].std(0).mean()
    w_hi = V[V[:, 2] > hi - 0.12 * H][:, :2].std(0).mean()
    if w_hi > w_lo:
        V[:, 2] = -V[:, 2]
        V[:, 0] = -V[:, 0]
    V[:, 2] -= V[:, 2].min()
    # straighten: the photo's viewpoint leaves the reconstruction's axis tilted. Fit the axis through the slab centroids of
    # the (rotationally symmetric) lower part and shear it vertical (heights unchanged).
    zf = 0.16 if m["type"] == "N" else 0.6
    zz = V[:, 2] / V[:, 2].max()
    cen = []
    for k in range(6):
        sel = (zz >= zf * k / 6) & (zz < zf * (k + 1) / 6)
        if sel.sum() > 10:
            lo_, hi_ = V[sel, :2].min(0), V[sel, :2].max(0)
            cen.append((V[sel, 2].mean(), (lo_ + hi_) / 2))
    if (
        len(cen) >= 3 and m["type"] != "N"
    ):  # knights: base slab too short for a stable fit, left unstraightened
        zc = np.array([c[0] for c in cen])
        xy = np.array([c[1] for c in cen])
        slope = np.polyfit(zc, xy, 1)  # (2,2): slope row, intercept row
        V[:, :2] -= np.outer(V[:, 2], slope[0])
        print(m["id"], "axis tilt (deg)", np.degrees(np.arctan(np.abs(slope[0]))).round(1))
    base = V[V[:, 2] < 0.1 * H][:, :2]
    ctr = (base.min(0) + base.max(0)) / 2
    V[:, :2] -= ctr
    V /= H
    mesh = trimesh.Trimesh(V, mesh.faces, process=False)
    trimesh.smoothing.filter_taubin(mesh, iterations=6)
    V = mesh.vertices
    rad = float(np.sqrt((V[V[:, 2] < 0.1, :2] ** 2).sum(1)).max())
    width = float(np.sqrt((V[:, :2] ** 2).sum(1)).max())
    mesh.export(os.path.join(out, m["id"] + ".obj"))
    index.append(
        {
            "id": m["id"],
            "set": m["set"],
            "type": m["type"],
            "file": m["id"] + ".obj",
            "base_radius": rad,
            "max_radius": width,
            "n_faces": int(len(mesh.faces)),
            "source": m["commons_page"],
            "license": m["license"],
            "author": m["author"],
            "up_axis_in_raw": up,
        }
    )
json.dump(index, open(os.path.join(out, "index.json"), "w"), indent=1)
print(len(index), "meshes")
