# ruff: noqa: E741
"""Wrist-camera renders for the board-corner model, on top of src/pieces/yolo/canon/synth/render_web.py (neither file is edited).

  blender -b -P render_wrist.py -- --web REPO/src/pieces/yolo/canon/synth/render_web.py --fx 246.5 [render_web.py's own arguments]

render_web.py is loaded without its last line (the call to main); then:
  - camera: the wrist camera, pinhole at 640 x 360 (the real one undistorted and halved: fx about 246), looking at a point on or near the
    board from 1.1 to 9 squares up (log-uniform), the optical axis 35 to 90 degrees below the horizon, any roll. 92% of the images have at
    least 4 inner corners in view. Pieces, clutter and occluders the camera would sit inside are moved under the table (and dropped from
    the labels).
  - glare (--p_glare): a glossy board and an area light placed where its mirror image lands in view.
  - hinge (--p_hinge): a thin dark strip on the board's middle line, like the real folding board's 2 mm gap.
  - labels: every inner corner (49, at whole squares, board units) that projects into the image: pixel position, whether the ray from the
    camera reaches it (vis), and how many of 4 points 0.12 square around it it also reaches (clean, 0..4).
The scene's unit is one square (the board spans -4..4), so the labels hold for any board size.
"""
import argparse
import math
import random
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:]
ap = argparse.ArgumentParser()
ap.add_argument("--web", required=True)
ap.add_argument("--fx", type=float, default=246.5)
ap.add_argument("--p_glare", type=float, default=0.45)
ap.add_argument("--p_hinge", type=float, default=0.5)
ap.add_argument("--p_board", type=float, default=0.92)
W_ARGS, rest = ap.parse_known_args(argv)
sys.argv = sys.argv[: sys.argv.index("--") + 1] + rest

src = open(W_ARGS.web).read().rstrip()
assert src.endswith('NS["main"]()'), "render_web.py no longer ends with the call to main"
G = {"__name__": "render_web", "__file__": W_ARGS.web}
exec(compile(src[: -len('NS["main"]()')], W_ARGS.web, "exec"), G)
NS = G["NS"]
G["SIZES"][:] = [(640, 360)]
INNER = np.array([[i, j, 0.0] for i in range(-3, 4) for j in range(-3, 4)])
STATE = {}


def lookat(C, T, roll):
    z = (T - C).normalized()
    up = Vector((0, 0, 1)) if abs(z.z) < 0.999 else Vector((1, 0, 0))
    x = z.cross(up).normalized()
    y = z.cross(x)
    c, s = math.cos(roll), math.sin(roll)
    x, y = x * c + y * s, -x * s + y * c
    return np.array([x[:], y[:], z[:]])


def in_view(K, R, C, W, H, P):
    Pc = (P - np.array(C[:])) @ R.T
    ok = Pc[:, 2] > 0.05
    uv = Pc @ K.T
    uv = uv[:, :2] / np.maximum(uv[:, 2:3], 1e-9)
    return ok & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)


def world_box(ob):
    bb = np.array([ob.matrix_world @ Vector(c) for c in ob.bound_box])
    return bb.min(0), bb.max(0)


def clear_around(C):
    """Move whatever the camera would sit inside (or nearly) under the table."""
    hidden = 0
    c = np.array(C[:])
    for ob in list(bpy.data.objects):
        if ob.type != "MESH" or ob.name in ("board", "table") or ob.name.startswith("hinge"):
            continue
        lo, hi = world_box(ob)
        if (c > lo - 0.45).all() and (c < hi + 0.35).all():
            ob.location.z -= 100.0
            hidden += 1
    return hidden


def add_glare(r, C, T):
    bd = bpy.data.objects.get("board")
    if bd is None:
        return False
    for m in bd.data.materials:
        if m and m.use_nodes:
            for n in m.node_tree.nodes:
                if n.type == "BSDF_PRINCIPLED":
                    n.inputs["Roughness"].default_value = r.uniform(0.03, 0.18)
    P = np.array([T.x + r.uniform(-1.5, 1.5), T.y + r.uniform(-1.5, 1.5), 0.0])
    v = np.array(C[:]) - P
    v /= np.linalg.norm(v)
    d = r.uniform(6, 20)
    L = P + d * np.array([-v[0], -v[1], v[2]])
    ld = bpy.data.lights.new("glare", "AREA")
    ld.size = r.uniform(0.5, 4.0)
    ld.energy = r.uniform(0.5, 2.5) * d * d * 20
    ob = bpy.data.objects.new("glare", ld)
    bpy.context.scene.collection.objects.link(ob)
    ob.location = Vector(L.tolist())
    ob.rotation_euler = (Vector(P.tolist()) - ob.location).to_track_quat("-Z", "Y").to_euler()
    return True


def add_hinge(r):
    bd = bpy.data.objects.get("board")
    if bd is None:
        return 0.0
    half = float(max(abs(v.co.x) for v in bd.data.vertices))
    g = r.uniform(0.03, 0.09)
    v = r.uniform(0.01, 0.12)
    NS["mesh_obj"]("hinge", NS["box"](0, 0, 0, 2 * half, g, 0.004), smooth=False, mat=NS["flat_mat"]("hinge", (v, v, v), r.uniform(0.3, 0.8)))
    return g


def wrist_camera(rnd, W, H):
    r = random.Random(rnd.random())
    fx = W_ARGS.fx * r.uniform(0.95, 1.05)
    K = np.array([[fx, 0, W / 2], [0, fx, H / 2], [0, 0, 1.0]])
    want = r.random() < W_ARGS.p_board
    for k in range(40):
        u = r.random()
        lim = 4.2 if u < 0.75 else (6.5 if u < 0.92 else 10.0)
        T = Vector((r.uniform(-lim, lim), r.uniform(-lim, lim), 0.0))
        h = math.exp(r.uniform(math.log(1.1), math.log(9.0)))
        el = math.radians(r.uniform(35, 90))
        az = r.uniform(0, 2 * math.pi)
        dist = h / math.sin(el)
        C = T + Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))) * dist
        R = lookat(C, T, r.uniform(0, 2 * math.pi))
        if (in_view(K, R, C, W, H, INNER).sum() >= 4) == want:
            break
    STATE.update(hidden=clear_around(C), hinge=add_hinge(r) if r.random() < W_ARGS.p_hinge else 0.0,
                 glare=add_glare(r, C, T) if r.random() < W_ARGS.p_glare else False, height=h, el=math.degrees(el))
    return K, R, -R @ np.array(C[:]), C, el


def corner_labels(K, R, t, W, H):
    C = -R.T @ t
    dg = bpy.context.evaluated_depsgraph_get()
    sc = bpy.context.scene
    Pc = INNER @ R.T + t
    uv = Pc @ K.T
    uv = uv[:, :2] / np.maximum(uv[:, 2:3], 1e-9)
    out = []

    def reach(P):
        d = P - C
        n = float(np.linalg.norm(d))
        hit, loc, *_ = sc.ray_cast(dg, Vector(C.tolist()), Vector((d / n).tolist()), distance=n + 0.5)
        return bool(hit) and float(np.linalg.norm(np.array(loc[:]) - P)) < 0.03

    for (i, j, _), (x, y), z in zip(INNER, uv, Pc[:, 2]):
        if z <= 0.05 or not (-2 <= x < W + 2 and -2 <= y < H + 2):
            continue
        P = np.array([i, j, 0.0])
        vis = reach(P)
        clean = sum(reach(P + np.array([dx, dy, 0.0])) for dx, dy in ((0.12, 0.12), (-0.12, 0.12), (0.12, -0.12), (-0.12, -0.12))) if vis else 0
        out.append([int(i), int(j), round(float(x), 3), round(float(y), 3), int(vis), int(clean)])
    return out


WEB_RENDER_ONE = G["render_one"]


def render_one(idx, fen, a, assets, lib=None):
    rec = WEB_RENDER_ONE(idx, fen, a, assets, lib)
    bpy.context.view_layer.update()
    K, R, t = np.array(rec["K"]), np.array(rec["R"]), np.array(rec["t"])
    rec["pieces"] = [p for p in rec["pieces"] if p.get("base_w", [0, 0, 0])[2] > -10]
    rec["corners"] = corner_labels(K, R, t, rec["W"], rec["H"])
    rec.update(wrist=1, **STATE)
    return rec


NS.update(sample_camera=wrist_camera, render_one=render_one, Matrix=Matrix)
NS["main"]()
