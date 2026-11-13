# ruff: noqa: E741, SIM115, B007, B905, F841
"""Randomised chess-scene renderer. Run inside Blender (bundled Python, no cv2 / python-chess):

  blender -b -P src/pieces/blender_render.py -- --fens data/pieces/fens.txt --out data/pieces/synth/part0 \
      --start 0 --n 1000 --assets data/pieces/assets [--samples 24]

Scene units: 1 Blender unit = 1 chess square. Board top is the plane z=0, centred on the origin;
board frame: +x = files a->h, +y = ranks 1->8, a1 outer corner = (-4,-4,0). Pieces are procedural:
lathe-revolved profiles (pawn/rook/bishop/queen/king, randomised per set) plus an extruded
horse-head silhouette on a lathe base for the knight. This is the "revolve a profile" shortcut
instead of image-to-3D (see subprojects/piece-recognition/README.md).

Per image we write <out>/img/<id>.jpg and one JSON line in <out>/labels.jsonl with the OpenCV-convention
camera (K, R, t: x_cam = R X + t, +z forward, +y down), the 81 grid points are re-projected downstream.
Distortion, blur, noise and JPEG are NOT applied here (train-time augmentation, src/pieces/data.py).
"""

import argparse
import json
import math
import os
import random
import sys
import time

import bpy
import numpy as np
from mathutils import Matrix, Vector

TYPES = ["P", "N", "B", "R", "Q", "K"]
HEIGHT_REL = {"P": 0.52, "N": 0.70, "B": 0.78, "R": 0.58, "Q": 0.90, "K": 1.0}
N_SEG = 48


# ----------------------------------------------------------------------------------------------
# geometry
# ----------------------------------------------------------------------------------------------
def lathe(rows, nseg=N_SEG, extra_rot=0.0):
    """rows: list of (r, z, zmod) with zmod a callable theta->dz or None. Returns verts, faces."""
    verts, faces = [], []
    th = np.linspace(0, 2 * math.pi, nseg, endpoint=False) + extra_rot
    for r, z, zm in rows:
        for t in th:
            dz = zm(t) if zm else 0.0
            verts.append((r * math.cos(t), r * math.sin(t), z + dz))
    for i in range(len(rows) - 1):
        for j in range(nseg):
            a = i * nseg + j
            b = i * nseg + (j + 1) % nseg
            faces.append((a, b, b + nseg, a + nseg))
    return verts, faces


def arc(cx_r, cz, rad, a0, a1, n=8, sx=1.0):
    return [
        (max(cx_r + rad * sx * math.cos(math.radians(a)), 0.0), cz + rad * math.sin(math.radians(a)))
        for a in np.linspace(a0, a1, n)
    ]


def box(cx, cy, cz, sx, sy, sz):
    v = [
        (cx + dx * sx / 2, cy + dy * sy / 2, cz + dz * sz / 2)
        for dz in (-1, 1)
        for dy in (-1, 1)
        for dx in (-1, 1)
    ]
    f = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return v, f


def merge(parts):
    V, F = [], []
    for v, f in parts:
        off = len(V)
        V += v
        F += [tuple(i + off for i in fc) for fc in f]
    return V, F


def stem_points(Rb, rn, z0, z1, p, n=8):
    """concave taper from base radius at z0 to neck radius rn at z1."""
    pts = []
    for k in range(n):
        t = k / (n - 1)
        pts.append((rn + (Rb - rn) * (1 - t) ** p, z0 + (z1 - z0) * t))
    return pts


def base_rows(Rb, H, rnd):
    pts = [(0.0, 0.0), (Rb * 0.96, 0.0), (Rb, 0.02 * H), (Rb, 0.05 * H + rnd.uniform(0, 0.03) * H)]
    pts += [(Rb * 0.88, 0.09 * H), (Rb * 0.78, 0.10 * H + 0.02)]
    return pts


HORSE = [  # unit-ish silhouette in (x forward, z up), z in 0..1 above the base top; traced by hand
    (-0.35, 0.00),
    (-0.40, 0.25),
    (-0.38, 0.55),
    (-0.30, 0.80),
    (-0.22, 1.00),
    (-0.10, 0.96),
    (-0.04, 1.06),
    (0.04, 0.98),
    (0.20, 0.92),
    (0.38, 0.72),
    (0.44, 0.56),
    (0.40, 0.50),
    (0.28, 0.54),
    (0.14, 0.52),
    (0.04, 0.40),
    (0.14, 0.22),
    (0.32, 0.10),
    (0.36, 0.00),
]


def build_piece(t, Rb, H, rnd):
    """Returns verts, faces for a piece of type t, base radius Rb, height H (units: squares)."""
    rows = base_rows(Rb, H, rnd)
    j = lambda a=0.1: 1 + rnd.uniform(-a, a)  # noqa: E731
    extras = []
    if t == "P":
        rn = Rb * rnd.uniform(0.3, 0.45)
        zn = H * rnd.uniform(0.5, 0.62)
        rows += stem_points(Rb * 0.7, rn, 0.12 * H, zn, rnd.uniform(1.8, 3.0))
        rc = rn * rnd.uniform(1.3, 1.9)
        rows += [(rc, zn + 0.02 * H), (rc, zn + 0.05 * H), (rn * 0.9, zn + 0.08 * H)]
        rh = rn * rnd.uniform(1.2, 1.7)
        zc = H - rh
        rows += arc(0, zc, rh, -60, 90, 10)
    elif t == "R":
        rt = Rb * rnd.uniform(0.7, 0.9)
        rn = rt * rnd.uniform(0.6, 0.8)
        zt = H * rnd.uniform(0.62, 0.72)
        rows += stem_points(Rb * 0.78, rn, 0.12 * H, zt, rnd.uniform(1.5, 2.5))
        rows += [(rt * 0.95, zt + 0.02 * H), (rt, zt + 0.06 * H)]
        nt = rnd.choice([4, 4, 5, 6, 8])
        amp = H * rnd.uniform(0.07, 0.12)

        def zm(th, nt=nt, amp=amp):
            return 0.0 if (th / (2 * math.pi) * nt * 2) % 2 < 1 else -amp

        rows = [(r, z, None) for r, z in rows]
        rows += [
            (rt, H - amp, None),
            (rt, H, zm),
            (rt * 0.72, H, zm),
            (rt * 0.72, H - amp * 1.3, None),
            (0.0, H - amp * 1.3, None),
        ]
        return lathe(rows), extras
    elif t == "B":
        rn = Rb * rnd.uniform(0.3, 0.42)
        zn = H * rnd.uniform(0.45, 0.55)
        rows += stem_points(Rb * 0.7, rn, 0.12 * H, zn, rnd.uniform(1.8, 3.0))
        rc = rn * rnd.uniform(1.5, 2.2)
        rows += [(rc, zn + 0.02 * H), (rc, zn + 0.045 * H), (rn * 0.95, zn + 0.07 * H)]
        rh = Rb * rnd.uniform(0.45, 0.62)
        zc = zn + 0.1 * H + rh * 1.3
        tip = H * 0.93
        rows += [
            (
                rh * math.cos(math.radians(a)),
                zc + (rh * 1.5 if a > 0 else rh * 1.3) * math.sin(math.radians(a)),
            )
            for a in np.linspace(-70, 60, 9)
        ]
        rows += [(rh * 0.25, tip), (rh * 0.3, tip + 0.01), (rh * 0.2, H - 0.01), (0.0, H)]
    elif t in ("Q", "K"):
        rn = Rb * rnd.uniform(0.3, 0.42)
        zn = H * rnd.uniform(0.42, 0.52)
        rows += stem_points(Rb * 0.7, rn, 0.12 * H, zn, rnd.uniform(1.8, 3.0))
        rc = rn * rnd.uniform(1.6, 2.3)
        rows += [(rc, zn + 0.02 * H), (rc, zn + 0.05 * H), (rn * 0.95, zn + 0.08 * H)]
        rt = Rb * rnd.uniform(0.62, 0.8)
        zt = H * (0.74 if t == "Q" else 0.7)
        rows += [(rn * 1.3, zn + 0.12 * H), (rt * 0.8, zt - 0.03 * H), (rt, zt)]
        if t == "Q":
            ns = rnd.choice([8, 10, 12])
            amp = H * rnd.uniform(0.04, 0.09)

            def zm(th, ns=ns, amp=amp):
                return amp * abs(((th / (2 * math.pi) * ns) % 1.0) * 2 - 1)

            zr = zt + 0.08 * H
            rows += [(rt * 1.05, zr, None), (rt * 1.0, zr + 0.01, zm), (rt * 0.6, zr - 0.02 * H, zm)]
            rb_ = Rb * rnd.uniform(0.14, 0.22)
            rows += [(rb_ * 1.0, zr - 0.03 * H, None)]
            rows += arc(0, H - rb_, rb_, -90, 90, 9)
        else:
            rows += [
                (rt * 1.02, zt + 0.05 * H, None),
                (rt * 0.7, zt + 0.1 * H, None),
                (rt * 0.4, zt + 0.12 * H, None),
            ]
            ch = H * 0.14
            cw = ch * rnd.uniform(0.28, 0.4)
            zcr = H - ch * 1.1
            rows += [(0.0, zt + 0.12 * H, None)]
            extras.append(box(0, 0, zcr + ch * 0.5, cw, cw, ch * 1.1))
            extras.append(box(0, 0, zcr + ch * 0.68, ch * 0.8, cw, cw))
        rows = [(r[0], r[1], r[2] if len(r) > 2 else None) for r in rows]
        v, f = lathe(rows)
        return merge([(v, f)] + extras), extras
    elif t == "N":
        zb = H * 0.32
        rn = Rb * 0.7
        rows += stem_points(Rb * 0.78, rn, 0.12 * H, zb, 2.0)
        rows += [(rn * 1.15, zb + 0.015), (rn * 1.0, zb + 0.04), (0.0, zb + 0.04)]
        rows = [(r[0], r[1], r[2] if len(r) > 2 else None) for r in rows]
        v, f = lathe(rows)
        # horse head: extrude polygon along y with taper (thicker at the neck than the nose)
        sc_x = Rb * 2.0 * rnd.uniform(0.95, 1.2)
        sc_z = H - zb - 0.02
        thick = Rb * rnd.uniform(0.7, 0.95)
        poly = [(x * sc_x * j(0.05), zb + 0.03 + z * sc_z * j(0.03)) for x, z in HORSE]
        pv, pf = [], []
        n = len(poly)
        for side, yy in ((0, -1), (1, 1)):
            for x, z in poly:
                w = thick * (0.5 + 0.5 * (1 - (x / sc_x + 0.4) / 0.9)) * 0.5
                pv.append((x, yy * max(w, 0.05), z))
        pf.append(tuple(range(n)))
        pf.append(tuple(range(2 * n - 1, n - 1, -1)))
        for i in range(n):
            a, b = i, (i + 1) % n
            pf.append((a, b, b + n, a + n))
        return merge([(v, f), (pv, pf)]), extras
    rows = [(r[0], r[1], r[2] if len(r) > 2 else None) for r in rows]
    return lathe(rows), extras


def mesh_obj(name, vf, smooth=True, mat=None):
    v, f = vf
    me = bpy.data.meshes.new(name)
    me.from_pydata(v, [], f)
    me.update()
    if smooth:
        for p in me.polygons:
            p.use_smooth = True
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    if mat is not None:
        ob.data.materials.append(mat)
    return ob


# ----------------------------------------------------------------------------------------------
# materials
# ----------------------------------------------------------------------------------------------
_IMG = {}


def load_img(path):
    if path not in _IMG:
        _IMG[path] = bpy.data.images.load(path, check_existing=True)
    return _IMG[path]


def rgb(rnd, lo=0.0, hi=1.0):
    return [rnd.uniform(lo, hi) for _ in range(3)]


def hsv_to_rgb(h, s, v):
    import colorsys

    return list(colorsys.hsv_to_rgb(h % 1.0, s, v))


def lum(c):
    return 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]


def piece_colors(rnd):
    """Two distinct side colours. Mode 'classic' = light vs dark; 'any' = arbitrary hue pairs."""
    if rnd.random() < 0.4:
        a = hsv_to_rgb(rnd.uniform(0.05, 0.14), rnd.uniform(0.02, 0.35), rnd.uniform(0.75, 1.0))
        b = hsv_to_rgb(rnd.uniform(0, 1), rnd.uniform(0.0, 0.5), rnd.uniform(0.02, 0.2))
    else:
        for _ in range(50):
            a = hsv_to_rgb(rnd.random(), rnd.uniform(0.2, 1), rnd.uniform(0.25, 1))
            b = hsv_to_rgb(rnd.random(), rnd.uniform(0.2, 1), rnd.uniform(0.25, 1))
            if sum((x - y) ** 2 for x, y in zip(a, b)) ** 0.5 > 0.45:
                break
    if rnd.random() < 0.5:
        a, b = b, a
    return a, b


def new_mat(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    return m, m.node_tree.nodes, m.node_tree.links


def piece_material(rnd, col, name):
    m, nd, lk = new_mat(name)
    bsdf = nd["Principled BSDF"]
    kind = rnd.choices(["plastic", "lacquer", "metal", "wood", "glass", "matte"], [3, 2, 1, 2, 0.7, 1.5])[0]
    base = nd.new("ShaderNodeRGB")
    base.outputs[0].default_value = (*col, 1)
    src = base.outputs[0]
    if kind == "wood":  # grain modulation
        tc = nd.new("ShaderNodeTexCoord")
        mp = nd.new("ShaderNodeMapping")
        mp.inputs["Scale"].default_value = (rnd.uniform(1, 3), rnd.uniform(1, 3), rnd.uniform(6, 14))
        wv = nd.new("ShaderNodeTexWave")
        wv.inputs["Scale"].default_value = rnd.uniform(2, 6)
        wv.inputs["Distortion"].default_value = rnd.uniform(2, 8)
        lk.new(tc.outputs["Object"], mp.inputs[0])
        lk.new(mp.outputs[0], wv.inputs[0])
        mx = nd.new("ShaderNodeMix")
        mx.data_type = "RGBA"
        mx.blend_type = "MULTIPLY"
        mx.inputs[0].default_value = rnd.uniform(0.15, 0.5)
        lk.new(wv.outputs["Color"], mx.inputs[7])
        lk.new(src, mx.inputs[6])
        src = mx.outputs[2]
    lk.new(src, bsdf.inputs["Base Color"])
    rough = {
        "plastic": (0.15, 0.5),
        "lacquer": (0.03, 0.2),
        "metal": (0.1, 0.4),
        "wood": (0.3, 0.7),
        "glass": (0.05, 0.3),
        "matte": (0.6, 1.0),
    }[kind]
    bsdf.inputs["Roughness"].default_value = rnd.uniform(*rough)
    if kind == "metal":
        bsdf.inputs["Metallic"].default_value = 1.0
    if kind == "lacquer":
        bsdf.inputs["Coat Weight"].default_value = 1.0
        bsdf.inputs["Coat Roughness"].default_value = 0.03
    if kind == "glass":
        bsdf.inputs["Transmission Weight"].default_value = rnd.uniform(0.8, 1.0)
    return m


def board_material(rnd, assets, texs):
    m, nd, lk = new_mat("board")
    bsdf = nd["Principled BSDF"]
    classic = rnd.random() < 0.6
    if classic:
        pal = [
            ((0.55, 0.38, 0.22), (0.92, 0.82, 0.62)),
            ((0.25, 0.45, 0.25), (0.9, 0.9, 0.78)),
            ((0.2, 0.3, 0.45), (0.85, 0.85, 0.85)),
            ((0.35, 0.2, 0.12), (0.8, 0.65, 0.45)),
            ((0.1, 0.1, 0.1), (0.85, 0.85, 0.8)),
            ((0.45, 0.5, 0.55), (0.9, 0.92, 0.95)),
        ]
        dark, light = [list(c) for c in rnd.choice(pal)]
        dark = [min(max(c * rnd.uniform(0.8, 1.2), 0), 1) for c in dark]
        light = [min(max(c * rnd.uniform(0.85, 1.1), 0), 1) for c in light]
    else:
        for _ in range(50):
            dark = hsv_to_rgb(rnd.random(), rnd.uniform(0, 1), rnd.uniform(0.1, 0.8))
            light = hsv_to_rgb(rnd.random(), rnd.uniform(0, 0.8), rnd.uniform(0.4, 1))
            if abs(lum(dark) - lum(light)) > 0.12:
                break
    frame = hsv_to_rgb(rnd.random(), rnd.uniform(0, 0.7), rnd.uniform(0.05, 0.7))
    tc = nd.new("ShaderNodeNewGeometry")
    sep = nd.new("ShaderNodeSeparateXYZ")
    lk.new(tc.outputs["Position"], sep.inputs[0])

    def mth(op, a=None, b=None):
        n = nd.new("ShaderNodeMath")
        n.operation = op
        if a is not None:
            if isinstance(a, (int, float)):
                n.inputs[0].default_value = a
            else:
                lk.new(a, n.inputs[0])
        if b is not None:
            if isinstance(b, (int, float)):
                n.inputs[1].default_value = b
            else:
                lk.new(b, n.inputs[1])
        return n.outputs[0]

    fx = mth("FLOOR", mth("ADD", sep.outputs[0], 4.0))
    fy = mth("FLOOR", mth("ADD", sep.outputs[1], 4.0))
    par = mth("MODULO", mth("ADD", fx, fy), 2.0)
    ax = mth("ABSOLUTE", sep.outputs[0])
    ay = mth("ABSOLUTE", sep.outputs[1])
    inside = mth("LESS_THAN", mth("MAXIMUM", ax, ay), 4.0)
    cd = nd.new("ShaderNodeRGB")
    cd.outputs[0].default_value = (*dark, 1)
    cl = nd.new("ShaderNodeRGB")
    cl.outputs[0].default_value = (*light, 1)
    cf = nd.new("ShaderNodeRGB")
    cf.outputs[0].default_value = (*frame, 1)
    mx1 = nd.new("ShaderNodeMix")
    mx1.data_type = "RGBA"
    lk.new(par, mx1.inputs[0])
    lk.new(cd.outputs[0], mx1.inputs[6])
    lk.new(cl.outputs[0], mx1.inputs[7])
    col = mx1.outputs[2]
    # optional grain (wood / marble photo) multiplied over everything
    if texs and rnd.random() < 0.6:
        it = nd.new("ShaderNodeTexImage")
        it.image = load_img(rnd.choice(texs))
        mp = nd.new("ShaderNodeMapping")
        s = rnd.uniform(0.1, 0.5)
        mp.inputs["Scale"].default_value = (s, s, s)
        mp.inputs["Rotation"].default_value = (0, 0, rnd.uniform(0, 6.28))
        lk.new(tc.outputs["Position"], mp.inputs[0])
        lk.new(mp.outputs[0], it.inputs[0])
        g = nd.new("ShaderNodeMix")
        g.data_type = "RGBA"
        g.blend_type = "MULTIPLY"
        g.inputs[0].default_value = rnd.uniform(0.3, 0.9)
        lk.new(col, g.inputs[6])
        lk.new(it.outputs[0], g.inputs[7])
        col = g.outputs[2]
        g2 = nd.new("ShaderNodeBrightContrast")
        lk.new(col, g2.inputs[0])
        g2.inputs["Bright"].default_value = 0.35
        col = g2.outputs[0]
    mx2 = nd.new("ShaderNodeMix")
    mx2.data_type = "RGBA"
    lk.new(inside, mx2.inputs[0])
    lk.new(cf.outputs[0], mx2.inputs[6])
    lk.new(col, mx2.inputs[7])
    lk.new(mx2.outputs[2], bsdf.inputs["Base Color"])
    bsdf.inputs["Roughness"].default_value = rnd.uniform(0.2, 0.8)
    return m


def table_material(rnd, texs):
    m, nd, lk = new_mat("table")
    bsdf = nd["Principled BSDF"]
    if texs and rnd.random() < 0.75:
        tc = nd.new("ShaderNodeNewGeometry")
        mp = nd.new("ShaderNodeMapping")
        s = rnd.uniform(0.05, 0.4)
        mp.inputs["Scale"].default_value = (s, s, s)
        mp.inputs["Rotation"].default_value = (0, 0, rnd.uniform(0, 6.28))
        it = nd.new("ShaderNodeTexImage")
        it.image = load_img(rnd.choice(texs))
        it.extension = "REPEAT"
        lk.new(tc.outputs["Position"], mp.inputs[0])
        lk.new(mp.outputs[0], it.inputs[0])
        tint = nd.new("ShaderNodeMix")
        tint.data_type = "RGBA"
        tint.blend_type = "MULTIPLY"
        tint.inputs[0].default_value = 1.0
        tint.inputs[7].default_value = (
            *hsv_to_rgb(rnd.random(), rnd.uniform(0, 0.4), rnd.uniform(0.6, 1.2)),
            1,
        )
        lk.new(it.outputs[0], tint.inputs[6])
        lk.new(tint.outputs[2], bsdf.inputs["Base Color"])
    else:
        bsdf.inputs["Base Color"].default_value = (
            *hsv_to_rgb(rnd.random(), rnd.uniform(0, 0.6), rnd.uniform(0.05, 0.9)),
            1,
        )
    bsdf.inputs["Roughness"].default_value = rnd.uniform(0.2, 0.9)
    return m


def flat_mat(name, col, rough=0.5, metal=0.0):
    m, nd, lk = new_mat(name)
    b = nd["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*col, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    return m


# ----------------------------------------------------------------------------------------------
# occluders (hand / arm / robot arm) - crude but physically placed above the board
# ----------------------------------------------------------------------------------------------
def capsule(p0, p1, r0, r1, mat, n=12):
    p0, p1 = Vector(p0), Vector(p1)
    d = p1 - p0
    L = d.length
    bpy.ops.mesh.primitive_cone_add(vertices=n, radius1=r0, radius2=r1, depth=L, location=(p0 + p1) / 2)
    ob = bpy.context.active_object
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(d)
    ob.data.materials.append(mat)
    for p in ob.data.polygons:
        p.use_smooth = True
    for c, r in ((p0, r0), (p1, r1)):
        bpy.ops.mesh.primitive_uv_sphere_add(segments=n, ring_count=n // 2, radius=r, location=c)
        s = bpy.context.active_object
        s.data.materials.append(mat)
        for p in s.data.polygons:
            p.use_smooth = True
        s.name = "occ_s"
    ob.name = "occ_c"


def add_occluders(rnd, mat_pool):
    """Returns the number of occluder objects. A human arm+hand or a robot arm reaching in from a random side."""
    n_arms = rnd.choice([1, 1, 1, 2])
    human = rnd.random() < 0.6
    skin = hsv_to_rgb(rnd.uniform(0.02, 0.1), rnd.uniform(0.25, 0.6), rnd.uniform(0.25, 0.95))
    sleeve = hsv_to_rgb(rnd.random(), rnd.uniform(0, 0.8), rnd.uniform(0.05, 0.9))
    robot = rnd.choice([(0.9, 0.9, 0.9), (0.05, 0.05, 0.05), (0.9, 0.4, 0.1), (0.1, 0.5, 0.5)])
    for _ in range(n_arms):
        ang = rnd.uniform(0, 2 * math.pi)
        dirv = Vector((math.cos(ang), math.sin(ang), 0))
        side = Vector((-dirv.y, dirv.x, 0))
        reach = rnd.uniform(-1.5, 3.5)
        tip = dirv * reach + side * rnd.uniform(-2.5, 2.5)
        h = rnd.uniform(0.6, 3.0)
        tip.z = h
        far = dirv * (reach + rnd.uniform(5, 9)) + side * rnd.uniform(-2, 2)
        far.z = h + rnd.uniform(1.5, 5.0)
        if human:
            w = rnd.uniform(0.7, 1.0)
            ms = flat_mat("skin", skin, rnd.uniform(0.4, 0.8))
            mc = flat_mat("sleeve", sleeve, 0.8)
            wrist = tip + (far - tip).normalized() * rnd.uniform(1.6, 2.2)
            capsule(tip, wrist, w * 0.5, w * 0.55, ms)  # hand
            capsule(wrist, far, w * 0.55, w * 0.8, mc if rnd.random() < 0.6 else ms)  # forearm
            for k in range(rnd.randint(2, 4)):  # fingers
                off = side * (k - 1.5) * w * 0.28
                capsule(
                    tip + off,
                    tip
                    + off
                    - (far - tip).normalized() * -rnd.uniform(0.5, 0.9)
                    + Vector((0, 0, -rnd.uniform(0, 0.4))),
                    0.14,
                    0.12,
                    ms,
                    8,
                )
        else:
            mr = flat_mat("robot", robot, rnd.uniform(0.2, 0.6), rnd.choice([0, 0, 1]))
            mid = (tip + far) / 2 + Vector((0, 0, rnd.uniform(1, 3)))
            capsule(tip, mid, 0.45, 0.6, mr, 16)
            capsule(mid, far, 0.6, 0.75, mr, 16)
            capsule(
                tip,
                tip + (tip - mid).normalized() * 0.9,
                0.4,
                0.2,
                flat_mat("grip", (0.05, 0.05, 0.05), 0.6),
                12,
            )
    return [o for o in bpy.data.objects if o.name.startswith("occ_")]


# ----------------------------------------------------------------------------------------------
# camera, light, scene
# ----------------------------------------------------------------------------------------------
def set_world(rnd, hdris):
    w = bpy.data.worlds.new("w")
    w.use_nodes = True
    nd, lk = w.node_tree.nodes, w.node_tree.links
    bg = nd["Background"]
    if hdris and rnd.random() < 0.9:
        env = nd.new("ShaderNodeTexEnvironment")
        env.image = load_img(rnd.choice(hdris))
        mp = nd.new("ShaderNodeMapping")
        mp.inputs["Rotation"].default_value = (0, 0, rnd.uniform(0, 6.28))
        tc = nd.new("ShaderNodeTexCoord")
        lk.new(tc.outputs["Generated"], mp.inputs[0])
        lk.new(mp.outputs[0], env.inputs[0])
        lk.new(env.outputs[0], bg.inputs[0])
        bg.inputs[1].default_value = rnd.uniform(0.15, 1.0)
    else:
        bg.inputs[0].default_value = (
            *hsv_to_rgb(rnd.random(), rnd.uniform(0, 0.3), rnd.uniform(0.02, 0.5)),
            1,
        )
        bg.inputs[1].default_value = 1.0
    bpy.context.scene.world = w


def add_lights(rnd):
    for _ in range(rnd.choice([0, 1, 1, 2, 3])):
        kind = rnd.choice(["POINT", "AREA", "SPOT"])
        ld = bpy.data.lights.new("l", kind)
        d = rnd.uniform(5, 18)
        el = math.radians(rnd.uniform(25, 85))
        az = rnd.uniform(0, 2 * math.pi)
        ld.energy = rnd.uniform(0.3, 2.0) * d * d * (15 if kind != "AREA" else 20)
        ld.color = hsv_to_rgb(rnd.random(), rnd.uniform(0, 0.35), 1.0)
        if kind == "AREA":
            ld.size = rnd.uniform(2, 10)
        elif kind == "POINT":
            ld.shadow_soft_size = rnd.uniform(0.2, 3)
        else:
            ld.spot_size = math.radians(rnd.uniform(40, 90))
            ld.shadow_soft_size = rnd.uniform(0.2, 2)
        ob = bpy.data.objects.new("l", ld)
        bpy.context.scene.collection.objects.link(ob)
        ob.location = (d * math.cos(el) * math.cos(az), d * math.cos(el) * math.sin(az), d * math.sin(el))
        tgt = Vector((rnd.uniform(-2, 2), rnd.uniform(-2, 2), 0))
        ob.rotation_euler = (tgt - ob.location).to_track_quat("-Z", "Y").to_euler()


def sample_camera(rnd, W, H):
    robot = rnd.random() < 0.35
    el = math.radians(
        rnd.uniform(52, 80)
        if robot
        else rnd.choice([rnd.uniform(18, 90), rnd.uniform(30, 90), rnd.uniform(55, 90)])
    )
    az = rnd.uniform(0, 2 * math.pi)
    fov = math.radians(rnd.uniform(40, 90) if robot else rnd.uniform(35, 80))  # horizontal
    fx = (W / 2) / math.tan(fov / 2)
    tgt = Vector((rnd.uniform(-1.2, 1.2), rnd.uniform(-1.2, 1.2), 0))
    fill = rnd.uniform(0.5, 0.95)
    dirv = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
    roll = rnd.gauss(0, math.radians(4)) if rnd.random() < 0.9 else rnd.uniform(-math.pi, math.pi)
    K = np.array([[fx, 0, W / 2], [0, fx, H / 2], [0, 0, 1.0]])
    corners = [Vector((x, y, 0)) for x in (-4, 4) for y in (-4, 4)]

    def pose(dist):
        C = tgt + dirv * dist
        z = (tgt - C).normalized()  # forward
        up = Vector((0, 0, 1)) if abs(z.z) < 0.999 else Vector((math.sin(az), -math.cos(az), 0))
        x = z.cross(up).normalized()  # right
        y = z.cross(x)  # "down" in the image (OpenCV)
        c, s = math.cos(roll), math.sin(roll)
        x, y = x * c + y * s, -x * s + y * c
        R = np.array([x[:], y[:], z[:]])
        return C, R

    def extent(dist):
        C, R = pose(dist)
        P = np.array([R @ (np.array(p[:]) - np.array(C[:])) for p in corners])
        if (P[:, 2] < 0.3).any():
            return 9.9
        uv = (K @ P.T).T
        uv = uv[:, :2] / uv[:, 2:3]
        return max((uv[:, 0].max() - uv[:, 0].min()) / W, (uv[:, 1].max() - uv[:, 1].min()) / H)

    lo, hi = 3.0, 200.0
    for _ in range(40):  # bisection on distance so the board spans `fill` of the longer image side
        mid = (lo + hi) / 2
        if extent(mid) > fill:
            lo = mid
        else:
            hi = mid
    C, R = pose(hi)
    t = -R @ np.array(C[:])
    return K, R, t, C, el


def project(K, R, t, P):
    P = np.asarray(P, float).reshape(-1, 3)
    Pc = P @ R.T + t
    uv = Pc @ K.T
    return uv[:, :2] / uv[:, 2:3], Pc[:, 2]


def set_blender_camera(K, R, t, W, H, C):
    cam = bpy.data.cameras.new("cam")
    cam.sensor_fit = "HORIZONTAL"
    cam.sensor_width = 36.0
    cam.lens = K[0, 0] / W * 36.0
    cam.clip_start = 0.1
    cam.clip_end = 1000
    ob = bpy.data.objects.new("cam", cam)
    bpy.context.scene.collection.objects.link(ob)
    # blender camera looks along -Z with +Y up; OpenCV: +Z forward, +Y down  => flip y and z
    Rcw = R.T  # cam->world (OpenCV axes)
    flip = np.diag([1, -1, -1])
    M = np.eye(4)
    M[:3, :3] = Rcw @ flip
    M[:3, 3] = [C.x, C.y, C.z]
    ob.matrix_world = Matrix(M.tolist())
    bpy.context.scene.camera = ob
    bpy.context.scene.render.resolution_x = W
    bpy.context.scene.render.resolution_y = H
    return ob


def clear_scene():
    for ob in list(bpy.data.objects):
        bpy.data.objects.remove(ob, do_unlink=True)
    for coll in (bpy.data.meshes, bpy.data.materials, bpy.data.lights, bpy.data.cameras, bpy.data.worlds):
        for d in list(coll):
            coll.remove(d)


def fen_to_pieces(fen):
    out = []
    for i, row in enumerate(fen.split()[0].split("/")):
        r = 7 - i
        f = 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                out.append((f, r, ch.upper(), 0 if ch.isupper() else 1))
                f += 1
    return out


# ----------------------------------------------------------------------------------------------
# mesh library (real image-to-3D meshes and Staunton models), normalised: z up, base z=0, height 1
# ----------------------------------------------------------------------------------------------
_MESH_CACHE = {}


def read_obj(path):
    if path not in _MESH_CACHE:
        V, F = [], []
        for line in open(path):
            if line.startswith("v "):
                V.append(tuple(float(x) for x in line.split()[1:4]))
            elif line.startswith("f "):
                F.append(tuple(int(tok.split("/")[0]) - 1 for tok in line.split()[1:]))
        _MESH_CACHE[path] = (V, F)
    return _MESH_CACHE[path]


def load_meshlibs(specs):
    """specs: ['name=dir', ...] -> {source: {set: {type: [entry,...]}}}; entries come from <dir>/index.json filtered by
    <dir>/approved.txt (one id per line) when it exists (the quality gate)."""
    lib = {}
    for spec in specs or []:
        name, d = spec.split("=")
        idx = json.load(open(os.path.join(d, "index.json")))
        ok = None
        if os.path.exists(os.path.join(d, "approved.txt")):
            ok = {l.strip() for l in open(os.path.join(d, "approved.txt")) if l.strip()}
        for e in idx:
            if ok is not None and e["id"] not in ok:
                continue
            e = dict(e, path=os.path.join(d, e["file"]), source_name=name)
            lib.setdefault(name, {}).setdefault(e["set"], {}).setdefault(e["type"], []).append(e)
    return lib


def pick_meshes(lib, source, rnd_p):
    """One mesh entry per piece type for this image. One set per image; types the set lacks are filled from another
    set of the same pool; 15% of types come from a random other set (minority mixing)."""
    pools = [source] if source in lib else list(lib)  # 'both': choose a pool uniformly
    pool = lib[rnd_p.choice(pools)]
    sets = sorted(pool)
    primary = rnd_p.choice(sets)
    out = {}
    for t in TYPES:
        have = [x for x in sets if t in pool[x]]
        use = primary if (t in pool[primary] and rnd_p.random() > 0.15) else rnd_p.choice(have)
        out[t] = rnd_p.choice(pool[use][t])
    return out


def render_one(idx, fen, a, assets, lib=None):
    rnd = random.Random(a.seed * 1_000_003 + idx)
    clear_scene()
    sc = bpy.context.scene
    hdris = sorted(os.path.join(assets, "hdri", f) for f in os.listdir(os.path.join(assets, "hdri")))
    texs = sorted(os.path.join(assets, "tex", f) for f in os.listdir(os.path.join(assets, "tex")))
    W, H = rnd.choice([(640, 480), (640, 480), (768, 432), (512, 512), (480, 640), (640, 360)])
    # board
    wfr = rnd.choice([0.0, 0.0, rnd.uniform(0.05, 0.4), rnd.uniform(0.3, 1.2)])
    half = 4 + wfr
    th = rnd.choice([0.03, rnd.uniform(0.1, 0.6)])
    v = [(sx * half, sy * half, z) for z in (0, -th) for sy in (-1, 1) for sx in (-1, 1)]
    f = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    bm = board_material(rnd, assets, texs)
    board = mesh_obj("board", (v, f), smooth=False, mat=bm)
    # table
    tv = [(sx * 300, sy * 300, -th) for sy in (-1, 1) for sx in (-1, 1)]
    mesh_obj("table", (tv, [(0, 1, 3, 2)]), smooth=False, mat=table_material(rnd, texs))
    # pieces
    Rb = rnd.uniform(0.25, 0.4)
    Hk = rnd.uniform(1.35, 2.1)
    temps = {}
    mats = []
    ca, cb = piece_colors(rnd)
    cols = [ca, cb]
    for s in range(2):
        mats.append(piece_material(rnd, cols[s], f"piece{s}"))
    set_rnd = random.Random(rnd.random())
    rnd_p = random.Random(
        a.seed * 7919 + idx
    )  # piece-source choices only: other random streams are identical across arms
    chosen = pick_meshes(lib, a.piece_source, rnd_p) if a.piece_source != "procedural" else None
    mesh_templates = {}
    for t in TYPES:
        Ht = Hk * HEIGHT_REL[t] * rnd.uniform(0.95, 1.05)
        Rb_t = Rb * rnd.uniform(0.9, 1.05)
        if chosen is None:
            (vf, _) = build_piece(t, Rb_t, Ht, random.Random(set_rnd.random()))
            temps[t] = vf
        else:
            e = chosen[t]
            V, F = read_obj(e["path"])
            sc_m = Ht
            if e["base_radius"] * sc_m > 0.46:  # a base must fit inside its square
                sc_m = 0.46 / e["base_radius"]
            if e["max_radius"] * sc_m > 0.62 if "max_radius" in e else False:
                sc_m = 0.62 / e["max_radius"]
            me = bpy.data.meshes.new(f"tpl_{t}")
            me.from_pydata([(x * sc_m, y * sc_m, z * sc_m) for x, y, z in V], [], F)
            me.update()
            for pl in me.polygons:
                pl.use_smooth = True
            me.materials.append(mats[0])
            mesh_templates[t] = me
    placed = []
    pieces_meta = []
    facing = {0: math.pi / 2, 1: -math.pi / 2}
    for fx_, ry, t, side in fen_to_pieces(fen):
        if chosen is None:
            ob = mesh_obj(f"pc_{t}{side}", temps[t], smooth=(t != "N"), mat=mats[side])
        else:
            ob = bpy.data.objects.new(f"pc_{t}{side}", mesh_templates[t])
            bpy.context.scene.collection.objects.link(ob)
            ob.material_slots[0].link = "OBJECT"
            ob.material_slots[0].material = mats[side]
        x = fx_ - 3.5 + rnd.gauss(0, 0.04)
        y = ry - 3.5 + rnd.gauss(0, 0.04)
        yaw = rnd.uniform(0, 2 * math.pi)
        if t == "N":
            yaw = facing[side] + (
                rnd.uniform(-0.5, 0.5) if rnd.random() < 0.8 else rnd.uniform(0, 2 * math.pi)
            )
            # horse silhouette points toward +x in local frame; rotate so it faces yaw direction
            yaw -= 0.0
        if chosen is not None and t == "N":
            yaw = rnd_p.uniform(0, 2 * math.pi)  # library knights have an unknown facing direction: any yaw
        ob.location = (x, y, 0.0)
        ob.rotation_euler = (0, 0, yaw)
        sc_ = rnd.uniform(0.97, 1.03)
        ob.scale = (sc_, sc_, sc_)
        placed.append(ob)
        pieces_meta.append({"f": fx_, "r": ry, "t": t, "side": side, "ob": ob})
    # occluders
    occ = []
    if rnd.random() < a.p_occ:
        occ = add_occluders(rnd, None)
    set_world(rnd, hdris)
    add_lights(rnd)
    K, R, t_, C, el = sample_camera(rnd, W, H)
    set_blender_camera(K, R, t_, W, H, C)
    # render settings
    sc.render.engine = "CYCLES"
    sc.cycles.samples = a.samples
    sc.cycles.use_denoising = True
    sc.cycles.denoiser = "OPTIX"
    sc.cycles.device = "GPU"
    sc.cycles.max_bounces = 6
    sc.view_settings.view_transform = rnd.choice(["AgX", "AgX", "Filmic", "Standard"])
    sc.view_settings.look = "None"
    sc.render.film_transparent = False
    sc.render.image_settings.file_format = "JPEG"
    sc.render.image_settings.quality = 95
    sc.render.resolution_percentage = 100
    sc.render.filepath = os.path.join(a.out, "img", f"{idx:06d}.jpg")
    bpy.ops.render.render(write_still=True)
    # occluder mask: re-render only occluders (1 sample)
    has_mask = False
    if occ:
        for ob in bpy.data.objects:
            if ob not in occ and ob.type == "MESH":
                ob.hide_render = True
        sc.render.film_transparent = True
        sc.cycles.samples = 1
        sc.cycles.use_denoising = False
        sc.render.image_settings.file_format = "PNG"
        sc.render.image_settings.color_mode = "RGBA"
        sc.render.filepath = os.path.join(a.out, "mask", f"{idx:06d}.png")
        bpy.ops.render.render(write_still=True)
        has_mask = True
    # labels
    pcs = []
    for p in pieces_meta:
        ob = p["ob"]
        bb = np.array([ob.matrix_world @ Vector(c) for c in ob.bound_box])
        uv, _ = project(K, R, t_, bb)
        pcs.append(
            {
                "f": p["f"],
                "r": p["r"],
                "t": p["t"],
                "side": p["side"],
                "bbox": [
                    float(uv[:, 0].min()),
                    float(uv[:, 1].min()),
                    float(uv[:, 0].max()),
                    float(uv[:, 1].max()),
                ],
                "height": float(max(c[2] for c in bb)),
            }
        )
    return {
        "id": idx,
        "fen": fen,
        "W": W,
        "H": H,
        "K": K.tolist(),
        "R": R.tolist(),
        "t": list(map(float, t_)),
        "frame": wfr,
        "elev_deg": math.degrees(el),
        "pieces": pcs,
        "mask": has_mask,
        "colors": [list(map(float, c)) for c in cols],
        "piece_source": a.piece_source,
        "meshes": {t: e["id"] for t, e in chosen.items()} if chosen else None,
    }


def enable_gpu():
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for typ in ("OPTIX", "CUDA"):
        try:
            prefs.compute_device_type = typ
            prefs.get_devices()
            devs = [d for d in prefs.devices if d.type == typ]
            if devs:
                for d in prefs.devices:
                    d.use = d.type == typ
                print("render device:", typ, [d.name for d in devs])
                return
        except Exception as e:  # noqa: BLE001
            print("device", typ, "failed", e)
    print("WARNING: no GPU found, rendering on CPU")


def main():
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--fens", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--assets", required=True)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--samples", type=int, default=24)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--p_occ", type=float, default=0.35)
    ap.add_argument(
        "--piece_source", default="procedural", help="procedural | staunton | tripo | both (needs --meshlib)"
    )
    ap.add_argument(
        "--meshlib", action="append", default=[], help="name=dir (dir has index.json, optional approved.txt)"
    )
    a = ap.parse_args(argv)
    os.makedirs(os.path.join(a.out, "img"), exist_ok=True)
    os.makedirs(os.path.join(a.out, "mask"), exist_ok=True)
    fens = [l.strip() for l in open(a.fens) if l.strip()]
    enable_gpu()
    lib = load_meshlibs(a.meshlib)
    if a.piece_source != "procedural":
        print("mesh library:", {k: {s_: sorted(v) for s_, v in d.items()} for k, d in lib.items()})
    lab = open(os.path.join(a.out, "labels.jsonl"), "a")
    t0 = time.time()
    for k in range(a.n):
        idx = a.start + k
        try:
            rec = render_one(idx, fens[idx % len(fens)], a, a.assets, lib)
        except Exception as e:  # noqa: BLE001
            import traceback

            traceback.print_exc()
            print("FAILED", idx, e)
            continue
        lab.write(json.dumps(rec) + "\n")
        lab.flush()
        print(f"[{k + 1}/{a.n}] id {idx} {time.time() - t0:.0f}s", flush=True)


main()
