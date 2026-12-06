# ruff: noqa: E741
"""Synthetic board renders for PiecePose from the web mesh libraries, on top of src/pieces/blender_render.py (that file is not edited).

  blender -b -P render_web.py -- --renderer REPO/src/pieces/blender_render.py --fens fens.txt --out OUT --assets ASSETS \
      --lib DIR [--lib DIR ...] [--start 0 --n 100 --seed 0 --samples 24 --p_occ 0.35 --p_fallen 0.45 --p_messy 0.08 --p_top 0.30 --p_low 0.25 --big]

The renderer's source is loaded, a few anchor lines are swapped (each is asserted, so a changed renderer fails loudly), and a few of its
functions are replaced:
  - boards: more of the usual high-contrast boards (black and white, green and cream, brown and cream), random colour pairs must differ
    clearly in brightness, and the grain texture no longer lifts the dark squares to grey. Half the images use the plain "Standard" view
    transform, which looks like a webcam; AgX and Filmic flatten the contrast.
  - meshes: one pool over all libraries. 65% of the images use one complete set (10% of its types swapped for another model's),
    the rest draw every type from any model, so single-type models are used too.
  - colours: side 0 is always the lighter side (class "white" = the lighter pieces), in three families: cream vs dark, light vs
    saturated colour, light wood vs dark wood.
  - fallen pieces: some pieces are laid on their side in a rest pose (the direction that puts the centre of mass lowest near the
    lying position), close to where they stood, without touching another piece.
  - off-centre pieces: standing pieces are moved off the middle of their square (displace below): a fifth stay near the centre, half
    land anywhere within 0.3 square, the rest anywhere within 0.45, so a base may sit on a line. The renderer alone puts every
    piece within 0.04 of the centre.
  - clutter around the board (clutter below): pieces standing or lying next to the board, on its frame or on the table, labelled like
    the pieces on it ("off": true in the record; whether a piece is on the board is decided later from its base point, not by the
    model); boxes, cups, sheets of paper, cables. A share --p_wide of the images shows more of the table around the board.
  - labels: every piece also gets exact fields from its mesh: tight box, base centre and top of its axis (image px and board units),
    fallen flag. Upright pieces keep the renderer's own fields.
  - cameras: every camera frames the board closely (sample_camera below). The model only sees the crop around the board, so the
    renderer's own cameras, which leave the board at a quarter of the frame in many images, spend most pixels on the table.
  - denoiser: OptiX where the machine has it, otherwise OpenImageDenoise. Image sizes: 600 to 960 px on the longer side; --big = 960 and up.
"""
import argparse
import math
import os
import random
import sys

import bpy
import numpy as np
from mathutils import Quaternion, Vector

ap = argparse.ArgumentParser()
ap.add_argument("--renderer", required=True)
ap.add_argument("--fens", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--assets", required=True)
ap.add_argument("--lib", action="append", required=True)
ap.add_argument("--start", type=int, default=0)
ap.add_argument("--n", type=int, default=10)
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--samples", type=int, default=24)
ap.add_argument("--p_occ", type=float, default=0.35)
ap.add_argument("--p_fallen", type=float, default=0.45, help="share of images with 1 to 4 fallen pieces")
ap.add_argument("--p_messy", type=float, default=0.08, help="share of images with 5 to 12 fallen pieces")
ap.add_argument("--p_full", type=float, default=0.65, help="share of images whose pieces come from one complete set")
ap.add_argument("--p_top", type=float, default=0.30, help="share of images seen from above (72 to 90 degrees)")
ap.add_argument("--p_low", type=float, default=0.25, help="share of images seen from low down (22 to 45 degrees); the rest is 45 to 72")
ap.add_argument("--p_clutter", type=float, default=0.85, help="share of images with things on the table around the board")
ap.add_argument("--p_wide", type=float, default=0.3, help="share of images framed wider, to show the table around the board")
ap.add_argument("--tiers", default="", help="keep only meshes whose type came from these tiers, e.g. AB (default: all)")
ap.add_argument("--big", action="store_true")
A = ap.parse_args(sys.argv[sys.argv.index("--") + 1:])

src = open(A.renderer).read().rstrip()
assert src.endswith("main()"), "renderer no longer ends with main()"
src = src[: -len("main()")]
SWAPS = [
    ('    sc.cycles.denoiser = "OPTIX"\n', "    sc.cycles.denoiser = DENOISER\n"),
    ("    W, H = rnd.choice([(640, 480), (640, 480), (768, 432), (512, 512), (480, 640), (640, 360)])\n", "    W, H = rnd.choice(SIZES)\n"),
    ("    # occluders\n    occ = []\n", "    HOOK(rnd, pieces_meta)\n    # occluders\n    occ = []\n"),
    # boards: the renderer adds 0.35 to the colour after the grain texture, which turns black squares grey; a gain keeps the contrast between the squares
    ('        g2.inputs["Bright"].default_value = 0.35\n',
     '        gain = rnd.uniform(1.2, 1.8)\n        g2.inputs["Contrast"].default_value = gain - 1\n        g2.inputs["Bright"].default_value = (gain - 1) / 2\n'),
    ("    classic = rnd.random() < 0.6\n", "    classic = rnd.random() < 0.8\n"),
    ("            ((0.45, 0.5, 0.55), (0.9, 0.92, 0.95)),\n        ]\n",
     "            ((0.45, 0.5, 0.55), (0.9, 0.92, 0.95)),\n            ((0.03, 0.03, 0.03), (0.92, 0.92, 0.9)),\n            ((0.05, 0.05, 0.06), (0.8, 0.8, 0.8)),\n"
     "            ((0.12, 0.3, 0.16), (0.93, 0.93, 0.85)),\n            ((0.3, 0.17, 0.09), (0.9, 0.78, 0.55)),\n        ]\n"),
    ("            if abs(lum(dark) - lum(light)) > 0.12:\n", "            if abs(lum(dark) - lum(light)) > 0.3:\n"),
    ('    sc.view_settings.view_transform = rnd.choice(["AgX", "AgX", "Filmic", "Standard"])\n', '    sc.view_settings.view_transform = rnd.choice(["Standard", "Standard", "AgX", "Filmic"])\n'),
]
for a, b in SWAPS:
    assert src.count(a) == 1, "anchor not found in the renderer: " + a.strip()
    src = src.replace(a, b)

try:
    bpy.context.scene.render.engine = "CYCLES"
    bpy.context.scene.cycles.denoiser = "OPTIX"
    DENOISER = "OPTIX"
except Exception:  # noqa: BLE001
    DENOISER = "OPENIMAGEDENOISE"
print("denoiser:", DENOISER)
SIZES = ([(960, 720), (960, 720), (1024, 576), (768, 768), (720, 960), (960, 540)] if A.big else
         [(720, 540), (720, 540), (800, 600), (640, 640), (720, 720), (600, 720), (864, 486), (960, 720)])

LAST = []  # the renderer's pieces_meta of the image being made
EXTRA = []  # pieces next to the board in that image: dicts ob, t, side, fallen
VERTS = {}


def verts(ob):
    """Mesh vertices in the object's own frame, (n, 3)."""
    k = ob.data.name
    if k not in VERTS:
        v = np.empty(len(ob.data.vertices) * 3)
        ob.data.vertices.foreach_get("co", v)
        VERTS[k] = v.reshape(-1, 3)
    return VERTS[k]


def rest_direction(V, rnd):
    """Body-frame unit vector that points down when the piece lies at rest: a local minimum of the height of the centre of mass,
    searched among directions 55 to 125 degrees from the axis, starting from a random side."""
    z = V[:, 2]
    H = z.max()
    r2 = V[:, 0] ** 2 + V[:, 1] ** 2
    bins = np.minimum((z / H * 24).astype(int), 23)
    w = np.zeros(24)
    np.maximum.at(w, bins, r2)  # radius squared per height slice: volume of a turned body
    com = np.array([0.0, 0.0, float(((np.arange(24) + 0.5) / 24 * H * w).sum() / max(w.sum(), 1e-9))])
    S = V[:: max(1, len(V) // 4000)]
    phi0 = rnd.uniform(0, 2 * math.pi)
    best = None
    for th in np.radians(np.arange(55, 126, 5)):
        for dphi in np.radians(np.arange(-30, 31, 10)):
            d = np.array([math.sin(th) * math.cos(phi0 + dphi), math.sin(th) * math.sin(phi0 + dphi), math.cos(th)])
            h = float((S @ d).max() - com @ d)
            if best is None or h < best[0]:
                best = (h, d)
    return best[1]


def footprint(ob, fallen):
    """Sample points on the floor under a piece and its radius there, for the no-touch test."""
    V = verts(ob) * ob.scale.x
    rad = float(np.sqrt(V[:, 0] ** 2 + V[:, 1] ** 2).max())
    if not fallen:
        return np.array([[ob.location.x, ob.location.y]]), rad
    M = np.array(ob.matrix_world)
    ends = np.array([[0, 0, 0], [0, 0, V[:, 2].max() / ob.scale.x]]) @ M[:3, :3].T + M[:3, 3]
    return np.linspace(ends[0, :2], ends[1, :2], 7), rad


def topple(rnd, p, feet):
    ob = p["ob"]
    V = verts(ob) * ob.scale.x
    H = float(V[:, 2].max())
    rad = float(np.sqrt(V[:, 0] ** 2 + V[:, 1] ** 2).max())
    q0 = Vector(rest_direction(V, rnd).tolist()).rotation_difference(Vector((0, 0, -1)))
    x0, y0 = ob.location.x, ob.location.y
    for k in range(30):
        q = Quaternion((0, 0, 1), rnd.uniform(0, 2 * math.pi)) @ q0
        R = np.array(q.to_matrix())
        W = V @ R.T
        top = R @ np.array([0, 0, H])
        spread = 0.9 if k < 15 else 2.5
        cx, cy = x0 + rnd.uniform(-spread, spread), y0 + rnd.uniform(-spread, spread)
        base = np.array([cx - top[0] / 2, cy - top[1] / 2])
        seg = np.linspace(base, base + top[:2], 7)
        if np.abs(seg).max() > 3.9:
            continue
        if any(np.linalg.norm(seg[:, None] - pts[None], axis=2).min() < 0.95 * (rad + r) for i, (pts, r) in feet.items() if i != id(p)):
            continue
        ob.rotation_mode = "QUATERNION"
        ob.rotation_quaternion = q
        ob.location = (float(base[0]), float(base[1]), float(-W[:, 2].min()))
        p["fallen"] = True
        feet[id(p)] = (seg, rad)
        return True
    return False


def displace(r, pieces_meta):
    """Move standing pieces off the middle of their square, as a hand or a gripper leaves them. A fifth stay within 0.08 square of the
    centre, half land anywhere within 0.3, the rest anywhere within 0.45: the base then crosses the line, its centre stays in its square.
    A move that would push a piece into a neighbour is tried again, smaller each time."""
    rad = {id(p): footprint(p["ob"], False)[1] for p in pieces_meta}
    for p in r.sample(pieces_meta, len(pieces_meta)):
        u = r.random()
        lim = 0.08 if u < 0.2 else (0.3 if u < 0.7 else 0.45)
        ob = p["ob"]
        x0, y0 = ob.location.x, ob.location.y
        for k in range(6):
            x = max(-3.82, min(3.82, x0 + r.uniform(-lim, lim) * 0.75 ** k))
            y = max(-3.82, min(3.82, y0 + r.uniform(-lim, lim) * 0.75 ** k))
            if all(math.hypot(x - q["ob"].location.x, y - q["ob"].location.y) > 0.9 * (rad[id(p)] + rad[id(q)]) for q in pieces_meta if q is not p):
                ob.location.x, ob.location.y = x, y
                break


TEXS = sorted(os.path.join(A.assets, "tex", f) for f in os.listdir(os.path.join(A.assets, "tex"))) if os.path.isdir(os.path.join(A.assets, "tex")) else []


def clutter(r, pieces_meta):
    """Things around the board. Pieces standing or lying next to it, on the frame or on the table: they are labelled (EXTRA), because the
    robot has to find them too (a queen for a promotion, a piece knocked off the board), and whether a piece is on the board is a
    question for the geometry, not for the detector. Plain things: boxes (a clock, a phone), cups, sheets of paper (also under the
    board), cables."""
    bd = bpy.data.objects.get("board")
    if bd is None or r.random() >= A.p_clutter:
        return
    co = np.array([v.co[:] for v in bd.data.vertices])
    half, zt = float(np.abs(co[:, :2]).max()), float(co[:, 2].min())  # half width of the board with its frame; height of the table

    def spot(lo, hi):
        a, b = r.uniform(lo, hi) * r.choice([-1, 1]), r.uniform(-hi, hi)
        return (a, b) if r.random() < 0.5 else (b, a)

    def mat():
        if TEXS and r.random() < 0.4:
            return NS["table_material"](r, TEXS)
        if r.random() < 0.4:
            col = r.choice([(0.9, 0.9, 0.9), (0.03, 0.03, 0.03), (0.4, 0.4, 0.42)])
        else:
            col = NS["hsv_to_rgb"](r.random(), r.uniform(0.2, 0.9), r.uniform(0.15, 0.9))
        return NS["flat_mat"]("clutter", col, r.uniform(0.15, 0.9), 1.0 if r.random() < 0.12 else 0.0)

    tpl = [m for m in bpy.data.meshes if m.name.startswith("tpl_")]
    sides = (bpy.data.materials.get("piece0"), bpy.data.materials.get("piece1"))
    taken = [(p["ob"].location.x, p["ob"].location.y, 0.6 if p.get("fallen") else footprint(p["ob"], False)[1]) for p in pieces_meta]
    for _ in range(r.choice([0, 0, 1, 2, 3, 5, 8, 12]) if tpl and None not in sides else 0):
        me, side = r.choice(tpl), r.randint(0, 1)
        ob = bpy.data.objects.new("clt_piece", me)
        bpy.context.scene.collection.objects.link(ob)
        if len(ob.material_slots):
            ob.material_slots[0].link = "OBJECT"
            ob.material_slots[0].material = sides[side]
        V = verts(ob)
        fallen = r.random() < 0.35
        rad = 0.6 * float(V[:, 2].max()) if fallen else float(np.sqrt(V[:, 0] ** 2 + V[:, 1] ** 2).max())
        for _try in range(8):  # just outside the playing area (on the frame, if the board has one) up to 3 squares from the board
            x, y = spot(4.5, half + 3.2)
            m = max(abs(x), abs(y))
            if (m < half - 0.4 or m > half + 0.4) and all(math.hypot(x - a, y - b) > 0.9 * (rad + c) for a, b, c in taken):
                break
        else:
            bpy.data.objects.remove(ob, do_unlink=True)
            continue
        z = 0.0 if m < half else zt
        if fallen:
            q = Quaternion((0, 0, 1), r.uniform(0, 2 * math.pi)) @ Vector(rest_direction(V, r).tolist()).rotation_difference(Vector((0, 0, -1)))
            ob.rotation_mode = "QUATERNION"
            ob.rotation_quaternion = q
            W = V @ np.array(q.to_matrix()).T
            top = np.array(q.to_matrix()) @ np.array([0, 0, float(V[:, 2].max())])
            ob.location = (x - top[0] / 2, y - top[1] / 2, z - float(W[:, 2].min()))
        else:
            ob.rotation_euler = (0, 0, r.uniform(0, 2 * math.pi))
            ob.location = (x, y, z)
        taken.append((x, y, rad))
        EXTRA.append({"ob": ob, "t": me.name[4], "side": side, "fallen": fallen})
    for k in range(r.choice([0, 1, 2, 3, 4, 6, 9])):
        kind = r.random()
        if kind < 0.45:
            sx, sy, sz = r.uniform(0.5, 3.5), r.uniform(0.5, 3.5), r.uniform(0.08, 1.2)
            x, y = spot(half + 0.3 + 0.7 * max(sx, sy), half + 5.0 + 0.7 * max(sx, sy))
            ob = NS["mesh_obj"]("clt_box", NS["box"](0, 0, 0, sx, sy, sz), smooth=False, mat=mat())
            ob.location = (x, y, zt + sz / 2)
            ob.rotation_euler = (0, 0, r.uniform(0, math.pi))
        elif kind < 0.65:
            rad, h = r.uniform(0.25, 0.7), r.uniform(0.15, 1.3)
            x, y = spot(half + 0.3 + rad, half + 4.5)
            bpy.ops.mesh.primitive_cylinder_add(vertices=24, radius=rad, depth=h, location=(x, y, zt + h / 2))
            ob = bpy.context.active_object
            ob.name = "clt_cyl"
            ob.data.materials.append(mat())
        elif kind < 0.85:
            sx, sy = r.uniform(2, 7), r.uniform(2, 7)
            v = r.uniform(0.7, 0.95)
            m = NS["flat_mat"]("paper", (v, v, v * r.uniform(0.9, 1.0)), 0.8) if r.random() < 0.6 else mat()
            ob = NS["mesh_obj"]("clt_sheet", NS["box"](0, 0, 0, sx, sy, 0.012), smooth=False, mat=m)
            ob.location = (r.uniform(-8, 8), r.uniform(-8, 8), zt + 0.006 + 0.002 * k)
            ob.rotation_euler = (0, 0, r.uniform(0, math.pi))
        else:  # a cable along one side of the board
            sg, rad = r.choice([-1, 1]), r.uniform(0.04, 0.11)
            P = [np.array([sg * r.uniform(half + 0.3, half + 3.5), b]) for b in (-r.uniform(2, 8), r.uniform(-2, 2), r.uniform(2, 8))]
            if r.random() < 0.5:
                P = [q[::-1] for q in P]
            col = r.choice([(0.02, 0.02, 0.02), (0.85, 0.85, 0.85), (0.7, 0.05, 0.05), (0.3, 0.3, 0.3)]) if r.random() < 0.8 else NS["hsv_to_rgb"](r.random(), 0.8, 0.6)
            m = NS["flat_mat"]("cable", col, 0.4)
            T = np.linspace(0, 1, 9)[:, None]
            C = (1 - T) ** 2 * P[0] + 2 * (1 - T) * T * P[1] + T ** 2 * P[2]
            for q0, q1 in zip(C[:-1], C[1:]):
                NS["capsule"]((q0[0], q0[1], zt + rad), (q1[0], q1[1], zt + rad), rad, rad, m, 8)
            for o in bpy.data.objects:  # capsule() names its parts like occluders; these are not occluders
                if o.name.startswith("occ_"):
                    o.name = "clt_cable"


def hook(rnd, pieces_meta):
    LAST[:] = pieces_meta
    EXTRA.clear()
    VERTS.clear()
    r = random.Random(rnd.random())
    displace(r, pieces_meta)
    u = r.random()
    n = r.choice([1, 1, 1, 2, 2, 3, 4]) if u < A.p_fallen else (r.randint(5, 12) if u < A.p_fallen + A.p_messy else 0)
    if n and pieces_meta:
        feet = {id(p): footprint(p["ob"], False) for p in pieces_meta}
        for i in r.sample(range(len(pieces_meta)), min(n, len(pieces_meta))):
            topple(r, pieces_meta[i], feet)
    clutter(random.Random(r.random()), pieces_meta)


def pick_meshes(lib, source, rnd_p):
    sets = {(name, sid): by_type for name, pool in lib.items() for sid, by_type in pool.items()}
    keys = sorted(sets)
    have = {t: [k for k in keys if t in sets[k]] for t in NS["TYPES"]}
    full = [k for k in keys if len(sets[k]) == 6]
    out = {}
    primary = rnd_p.choice(full) if rnd_p.random() < A.p_full else None
    for t in NS["TYPES"]:
        use = primary if primary is not None and rnd_p.random() > 0.1 else rnd_p.choice(have[t])
        out[t] = rnd_p.choice(sets[use][t])
    return out


def piece_colors(rnd):
    hsv, lum = NS["hsv_to_rgb"], NS["lum"]
    for _ in range(50):
        m = rnd.random()
        if m < 0.5:  # cream or white against black or dark brown
            a = hsv(rnd.uniform(0.05, 0.14), rnd.uniform(0.02, 0.35), rnd.uniform(0.75, 1.0))
            b = hsv(rnd.uniform(0, 1), rnd.uniform(0.0, 0.5), rnd.uniform(0.02, 0.2))
        elif m < 0.8:  # a light side against a saturated colour (white-red, yellow-blue, ...)
            a = hsv(rnd.random(), rnd.uniform(0.0, 0.6), rnd.uniform(0.7, 1.0))
            b = hsv(rnd.random(), rnd.uniform(0.3, 1.0), rnd.uniform(0.05, 0.5))
        else:  # light wood against dark wood
            a = hsv(rnd.uniform(0.07, 0.12), rnd.uniform(0.25, 0.6), rnd.uniform(0.6, 0.9))
            b = hsv(rnd.uniform(0.02, 0.08), rnd.uniform(0.5, 0.9), rnd.uniform(0.1, 0.35))
        if lum(a) - lum(b) > 0.2:
            break
    return a, b


def sample_camera(rnd, W, H):
    """Every camera frames the board closely: the board corners and the points a king's height above them reach 75 to 100% of the way from
    the image centre to the nearest edge, so everything standing on the board is inside the image and little of the image is table.
    Elevation (90 = straight down): --p_top of the images 72 to 90, --p_low of them 22 to 45 (a player's photo, a side camera), the rest
    45 to 72 (the rig's "overhead" camera sits at 54 to 61). Seen from above the board is turned by any multiple of 90 degrees."""
    u = rnd.random()
    top = u < A.p_top
    el = math.radians(rnd.uniform(72, 90) if top else (rnd.uniform(22, 45) if u < A.p_top + A.p_low else rnd.uniform(45, 72)))
    az = rnd.uniform(0, 2 * math.pi)
    fx = (W / 2) / math.tan(math.radians(rnd.uniform(40, 100)) / 2)
    tgt = Vector((rnd.uniform(-0.6, 0.6), rnd.uniform(-0.6, 0.6), rnd.uniform(0.0, 0.8)))
    fill = rnd.uniform(0.45, 0.75) if el > math.radians(35) and rnd.random() < A.p_wide else rnd.uniform(0.75, 1.0)  # no wide frames from low down: the far pieces get too small
    dirv = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
    if top:
        roll = rnd.choice([0, 0.5, 1, 1.5]) * math.pi + rnd.gauss(0, math.radians(6))
    else:
        roll = rnd.gauss(0, math.radians(4)) if rnd.random() < 0.85 else rnd.uniform(-0.45, 0.45)
    K = np.array([[fx, 0, W / 2], [0, fx, H / 2], [0, 0, 1.0]])
    pts = np.array([[x, y, z] for x in (-4, 4) for y in (-4, 4) for z in (0.0, 1.8)], float)

    def pose(dist):
        C = tgt + dirv * dist
        z = (tgt - C).normalized()
        up = Vector((0, 0, 1)) if abs(z.z) < 0.999 else Vector((math.sin(az), -math.cos(az), 0))
        x = z.cross(up).normalized()
        y = z.cross(x)
        c, s = math.cos(roll), math.sin(roll)
        x, y = x * c + y * s, -x * s + y * c
        return C, np.array([x[:], y[:], z[:]])

    def extent(dist):
        C, R = pose(dist)
        P = (pts - np.array(C[:])) @ R.T
        if (P[:, 2] < 0.3).any():
            return 9.9
        uv = P @ K.T
        uv = uv[:, :2] / uv[:, 2:3]
        return max(np.abs(uv[:, 0] - W / 2).max() / (W / 2), np.abs(uv[:, 1] - H / 2).max() / (H / 2))

    lo, hi = 1.5, 200.0
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if extent(mid) > fill else (lo, mid)
    C, R = pose(hi)
    return K, R, -R @ np.array(C[:]), C, el


def exact(ob, K, R, t):
    """Labels from the mesh: tight box, base centre and top of the axis (image px and board units)."""
    V = verts(ob)
    M = np.array(ob.matrix_world)
    uv, z = NS["project"](K, R, t, V @ M[:3, :3].T + M[:3, 3])
    ax = np.array([[0, 0, 0], [0, 0, float(V[:, 2].max())]]) @ M[:3, :3].T + M[:3, 3]
    auv, _ = NS["project"](K, R, t, ax)
    return dict(tight=[float(uv[:, 0].min()), float(uv[:, 1].min()), float(uv[:, 0].max()), float(uv[:, 1].max())], base=auv[0].tolist(), top=auv[1].tolist(),
                base_w=ax[0].tolist(), top_w=ax[1].tolist(), behind=bool(z.min() <= 0.05))


def render_one(idx, fen, a, assets, lib=None):
    rec = ORIG(idx, fen, a, assets, lib)
    bpy.context.view_layer.update()
    K, R, t = np.array(rec["K"]), np.array(rec["R"]), np.array(rec["t"])
    for p, m in zip(rec["pieces"], LAST):
        p.update(exact(m["ob"], K, R, t), fallen=bool(m.get("fallen")), off=False)
    rec["n_fallen"] = sum(p["fallen"] for p in rec["pieces"])
    for e in EXTRA:
        rec["pieces"].append(dict(exact(e["ob"], K, R, t), f=None, r=None, t=e["t"], side=e["side"], fallen=e["fallen"], off=True))
    rec["n_off"] = len(EXTRA)
    rec["web"] = 2
    return rec


NS = {"__name__": "blender_render", "__file__": A.renderer, "DENOISER": DENOISER, "SIZES": SIZES, "HOOK": hook}
exec(compile(src, A.renderer, "exec"), NS)
if A.tiers:
    load0 = NS["load_meshlibs"]

    def load_meshlibs(specs):
        lib = load0(specs)
        for pool in lib.values():
            for sid in list(pool):
                pool[sid] = {t: [e for e in es if e.get("tier", "A") in A.tiers] for t, es in pool[sid].items()}
                pool[sid] = {t: es for t, es in pool[sid].items() if es}
                if not pool[sid]:
                    del pool[sid]
        return lib

    NS["load_meshlibs"] = load_meshlibs
ORIG = NS["render_one"]
NS.update(pick_meshes=pick_meshes, piece_colors=piece_colors, render_one=render_one, sample_camera=sample_camera)
sys.argv = sys.argv[: sys.argv.index("--") + 1] + ["--fens", A.fens, "--out", A.out, "--assets", A.assets, "--start", str(A.start), "--n", str(A.n), "--seed", str(A.seed),
                                                   "--samples", str(A.samples), "--p_occ", str(A.p_occ), "--piece_source", "web"]
for k, d in enumerate(A.lib):
    sys.argv += ["--meshlib", f"web{k}={d}"]
NS["main"]()
