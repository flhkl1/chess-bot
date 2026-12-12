# ruff: noqa: E741
"""Wrist-camera renders of the rig's own set (42 mm walnut and maple folding board, the 76 mm-king wooden set of lib_set42), on top of
src/pieces/yolo/canon/synth/render_web.py and through it src/pieces/blender_render.py (neither file is edited).

  blender -b -P render_set42.py -- --web REPO/src/pieces/yolo/canon/synth/render_web.py --looks looks_rel.json [render_web.py's arguments]

What differs from render_web.py:
  - pieces: heights of this set (king 76 mm on 42 mm squares, the other types by the ratios measured on the product picture), wood or
    lacquer in maple and walnut tones (--p_set_pieces of the images; the rest keep render_web's colours and materials);
  - board (--p_set_board of the images): walnut and maple squares with grain, a walnut border of about half a square, a thin light inlay
    line around the playing area, the folding seam between ranks 4 and 5; the rest keep render_web's boards;
  - camera: the wrist camera as the loop uses it. Each image takes one REAL look of 2026-12-06 (camera pose relative to the piece it
    looked at: hover, pre-grasp, final), puts it over a piece of the scene (or an empty square), turns it about the vertical by any angle
    and jitters it. 1280 x 720, fx 439, fy 480 (the undistorted frames' own intrinsics: the pixels are not square), close things out of
    focus as in the real frames;
  - no jaws: they are pasted from real frames afterwards (compose.py), with the blur, the colour cast and the shadows.
The scene's unit is one square, as in render_web.py.
"""
import argparse
import json
import math
import random
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:]
ap = argparse.ArgumentParser()
ap.add_argument("--web", required=True)
ap.add_argument("--looks", required=True)
ap.add_argument("--square_mm", type=float, default=42.0)
ap.add_argument("--king_mm", type=float, default=76.0)
ap.add_argument("--rel", default="Q=0.866,B=0.743,N=0.695,R=0.537,P=0.488", help="heights as shares of the king's")
ap.add_argument("--p_set_board", type=float, default=0.75)
ap.add_argument("--p_set_pieces", type=float, default=0.8)
ap.add_argument("--p_empty", type=float, default=0.12, help="share of looks at an empty square")
ap.add_argument("--p_dof", type=float, default=0.85)
ap.add_argument("--mix", default="hover=0.34,pre=0.26,final=0.40", help="shares of the three kinds of look")
ap.add_argument("--p_shadow", type=float, default=0.8, help="share of images with the gripper's own shadow (an unseen gripper and forearm around the camera)")
ap.add_argument("--p_lamp", type=float, default=0.5, help="share of images with one more small lamp overhead (hard shadows, as at the rig)")
ap.add_argument("--replay", action="store_true", help="image i = real look i as measured: no jitter, no turn, the scene's one piece moved to "
                "where the real one stood. For laying the render over the real frame (check_replay.py)")
S_ARGS, rest = ap.parse_known_args(argv)
sys.argv = sys.argv[: sys.argv.index("--") + 1] + rest

LOOKS = json.load(open(S_ARGS.looks))
K_REAL = np.array(LOOKS["K"], float)
KIND = {"hover": "hover", "hoverT": "hover", "hoverin": "hover", "d": "hover", "post": "hover", "pre": "pre", "final": "final", "finalchk": "final"}
POOL = {}
for l in LOOKS["looks"]:
    if l["grp"] in KIND and l["jaw_deg"] > 10:
        POOL.setdefault(KIND[l["grp"]], []).append(l)
MIX = {k: float(v) for k, v in (kv.split("=") for kv in S_ARGS.mix.split(","))}
REPLAY = [l for l in LOOKS["looks"] if l["grp"] in KIND and l["jaw_deg"] > 10]
REPLAY_I = [0]
SQ = S_ARGS.square_mm / 1000.0

src = open(S_ARGS.web).read().rstrip()
assert src.endswith('NS["main"]()'), "render_web.py no longer ends with the call to main"
src = src[: -len('NS["main"]()')]
assert src.count("SWAPS = [\n") == 1, "render_web.py's SWAPS list not found"
src = src.replace("SWAPS = [\n", "SWAPS = EXTRA_SWAPS + [\n")
EXTRA_SWAPS = [
    ("    wfr = rnd.choice([0.0, 0.0, rnd.uniform(0.05, 0.4), rnd.uniform(0.3, 1.2)])\n", "    wfr = SET42_BORDER(rnd)\n"),
    ("    th = rnd.choice([0.03, rnd.uniform(0.1, 0.6)])\n", "    th = rnd.uniform(0.25, 0.65)\n"),
    ("    Hk = rnd.uniform(1.35, 2.1)\n", "    Hk = SET42_HK(rnd)\n"),
    ('    kind = rnd.choices(["plastic", "lacquer", "metal", "wood", "glass", "matte"], [3, 2, 1, 2, 0.7, 1.5])[0]\n',
     '    kind = rnd.choices(["plastic", "lacquer", "metal", "wood", "glass", "matte"], SET42_KINDS())[0]\n'),
]
G = {"__name__": "render_web", "__file__": S_ARGS.web, "EXTRA_SWAPS": EXTRA_SWAPS}
exec(compile(src, S_ARGS.web, "exec"), G)
NS = G["NS"]
G["SIZES"][:] = [(1280, 720)]
NS["HEIGHT_REL"].update({k: float(v) for k, v in (kv.split("=") for kv in S_ARGS.rel.split(","))})
MODE = {}
STATE = {}


def set42_border(rnd):
    """The first random choice of an image: which board and which pieces it gets."""
    r = random.Random(rnd.random())
    MODE.clear()
    MODE.update(board=r.random() < S_ARGS.p_set_board, pieces=r.random() < S_ARGS.p_set_pieces, r=r)
    return r.uniform(0.45, 0.75) if MODE["board"] else r.choice([0.0, r.uniform(0.05, 0.4), r.uniform(0.3, 1.2)])


def set42_hk(rnd):
    return S_ARGS.king_mm / S_ARGS.square_mm * rnd.uniform(0.96, 1.04)


def set42_kinds():
    return [0.3, 2.5, 0.0, 3.0, 0.0, 1.5] if MODE.get("pieces") else [3, 2, 1, 2, 0.7, 1.5]


WEB_COLORS = NS["piece_colors"]


def piece_colors(rnd):
    if not MODE.get("pieces"):
        return WEB_COLORS(rnd)
    hsv = NS["hsv_to_rgb"]
    light = hsv(rnd.uniform(0.08, 0.115), rnd.uniform(0.25, 0.5), rnd.uniform(0.7, 0.93))      # maple, boxwood
    dark = hsv(rnd.uniform(0.03, 0.08), rnd.uniform(0.5, 0.9), rnd.uniform(0.14, 0.6))         # walnut stain; the rig's is mid brown
    return light, dark


WEB_BOARD = NS["board_material"]


def board_material(rnd, assets, texs):
    if not MODE.get("board"):
        return WEB_BOARD(rnd, assets, texs)
    r = MODE["r"]
    m, nd, lk = NS["new_mat"]("board")
    bsdf = nd["Principled BSDF"]
    hsv = NS["hsv_to_rgb"]
    dark = hsv(r.uniform(0.035, 0.085), r.uniform(0.45, 0.8), r.uniform(0.22, 0.6))
    light = hsv(r.uniform(0.085, 0.12), r.uniform(0.25, 0.48), r.uniform(0.72, 0.93))
    frame = [c * r.uniform(0.8, 1.1) for c in dark]
    inlay = [min(1.0, c * r.uniform(0.9, 1.1)) for c in light]
    g0, gw = r.uniform(0.0, 0.1), r.uniform(0.03, 0.07)
    tc = nd.new("ShaderNodeNewGeometry")
    sep = nd.new("ShaderNodeSeparateXYZ")
    lk.new(tc.outputs["Position"], sep.inputs[0])

    def mth(op, a=None, b=None):
        n = nd.new("ShaderNodeMath")
        n.operation = op
        for i, v in enumerate((a, b)):
            if v is None:
                continue
            if isinstance(v, (int, float)):
                n.inputs[i].default_value = v
            else:
                lk.new(v, n.inputs[i])
        return n.outputs[0]

    def rgb(c):
        n = nd.new("ShaderNodeRGB")
        n.outputs[0].default_value = (*c, 1)
        return n.outputs[0]

    def mix(fac, a, b, blend="MIX"):
        n = nd.new("ShaderNodeMix")
        n.data_type = "RGBA"
        n.blend_type = blend
        if isinstance(fac, (int, float)):
            n.inputs[0].default_value = fac
        else:
            lk.new(fac, n.inputs[0])
        lk.new(a, n.inputs[6])
        lk.new(b, n.inputs[7])
        return n.outputs[2]

    fx = mth("FLOOR", mth("ADD", sep.outputs[0], 4.0))
    fy = mth("FLOOR", mth("ADD", sep.outputs[1], 4.0))
    par = mth("MODULO", mth("ADD", fx, fy), 2.0)
    far = mth("MAXIMUM", mth("ABSOLUTE", sep.outputs[0]), mth("ABSOLUTE", sep.outputs[1]))
    inside = mth("LESS_THAN", far, 4.0)
    line = mth("MULTIPLY", mth("GREATER_THAN", far, 4.0 + g0), mth("LESS_THAN", far, 4.0 + g0 + gw))
    col = mix(par, rgb(dark), rgb(light))
    col = mix(inside, rgb(frame), col)
    col = mix(line, col, rgb(inlay))
    # grain: noise stretched along one direction, shifted from square to square so that no two squares carry the same lines
    cell = nd.new("ShaderNodeCombineXYZ")
    lk.new(mth("MULTIPLY", mth("MULTIPLY", fx, inside), r.uniform(5, 9)), cell.inputs[0])
    lk.new(mth("MULTIPLY", mth("MULTIPLY", fy, inside), r.uniform(11, 17)), cell.inputs[1])
    add = nd.new("ShaderNodeVectorMath")
    add.operation = "ADD"
    lk.new(tc.outputs["Position"], add.inputs[0])
    lk.new(cell.outputs[0], add.inputs[1])
    mp = nd.new("ShaderNodeMapping")
    along = r.choice([0, 1])
    s_long, s_cross = r.uniform(0.25, 0.8), r.uniform(9, 26)
    mp.inputs["Scale"].default_value = (s_long, s_cross, 1) if along == 0 else (s_cross, s_long, 1)
    mp.inputs["Rotation"].default_value = (0, 0, r.uniform(-0.06, 0.06))
    lk.new(add.outputs[0], mp.inputs[0])
    nz = nd.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 1.0
    nz.inputs["Detail"].default_value = 6.0
    nz.inputs["Roughness"].default_value = r.uniform(0.5, 0.75)
    lk.new(mp.outputs[0], nz.inputs["Vector"])
    ramp = nd.new("ShaderNodeMapRange")
    ramp.inputs["From Min"].default_value = 0.3
    ramp.inputs["From Max"].default_value = 0.7
    ramp.inputs["To Min"].default_value = r.uniform(0.62, 0.85)
    ramp.inputs["To Max"].default_value = r.uniform(1.0, 1.12)
    lk.new(nz.outputs["Fac"], ramp.inputs["Value"])
    wn = nd.new("ShaderNodeTexWhiteNoise")
    wn.noise_dimensions = "3D"
    lk.new(cell.outputs[0], wn.inputs["Vector"])
    tone = nd.new("ShaderNodeMapRange")
    tone.inputs["To Min"].default_value = r.uniform(0.86, 0.95)
    tone.inputs["To Max"].default_value = r.uniform(1.03, 1.1)
    lk.new(wn.outputs["Value"], tone.inputs["Value"])
    gr = nd.new("ShaderNodeCombineColor")
    f = mth("MULTIPLY", ramp.outputs[0], tone.outputs[0])
    for i in range(3):
        lk.new(f, gr.inputs[i])
    col = mix(1.0, col, gr.outputs[0], "MULTIPLY")
    if texs and r.random() < 0.3:                       # sometimes a wood photograph over it as well, as render_web's boards have
        it = nd.new("ShaderNodeTexImage")
        it.image = NS["load_img"](r.choice(texs))
        mp2 = nd.new("ShaderNodeMapping")
        s = r.uniform(0.1, 0.4)
        mp2.inputs["Scale"].default_value = (s, s, s)
        mp2.inputs["Rotation"].default_value = (0, 0, r.uniform(0, 6.28))
        lk.new(tc.outputs["Position"], mp2.inputs[0])
        lk.new(mp2.outputs[0], it.inputs[0])
        col = mix(r.uniform(0.2, 0.5), col, mix(1.0, col, it.outputs[0], "MULTIPLY"))
        bc = nd.new("ShaderNodeBrightContrast")
        bc.inputs["Bright"].default_value = 0.1
        lk.new(col, bc.inputs[0])
        col = bc.outputs[0]
    lk.new(col, bsdf.inputs["Base Color"])
    bsdf.inputs["Roughness"].default_value = r.uniform(0.18, 0.6)
    MODE.update(seam=r.random() < 0.85, seam_w=r.uniform(0.02, 0.07), seam_v=r.uniform(0.01, 0.1), seam_axis=r.choice([0, 0, 0, 1]))
    return m


def add_seam():
    bd = bpy.data.objects.get("board")
    if bd is None or not MODE.get("board") or not MODE.get("seam"):
        return
    half = float(max(abs(v.co.x) for v in bd.data.vertices))
    v = MODE["seam_v"]
    sx, sy = (2 * half, MODE["seam_w"]) if MODE["seam_axis"] == 0 else (MODE["seam_w"], 2 * half)
    NS["mesh_obj"]("hinge", NS["box"](0, 0, 0, sx, sy, 0.004), smooth=False, mat=NS["flat_mat"]("hinge", (v, v * 0.8, v * 0.6), 0.6))


def world_box(ob):
    bb = np.array([ob.matrix_world @ Vector(c) for c in ob.bound_box])
    return bb.min(0), bb.max(0)


def clear_around(C, keep):
    """Whatever the camera would sit inside (or nearly) goes under the table and out of the labels."""
    hidden = 0
    c = np.array(C)
    for ob in list(bpy.data.objects):
        if ob.type != "MESH" or ob.name in ("board", "table") or ob.name.startswith(("hinge", "shadow")) or ob is keep:
            continue
        lo, hi = world_box(ob)
        if (c > lo - 0.4).all() and (c < hi + 0.3).all():
            ob.location.z -= 100.0
            hidden += 1
    return hidden


def prism(p0, p1, w0, w1):
    """A square bar from p0 to p1, w0 and w1 wide at its ends."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = (p1 - p0) / np.linalg.norm(p1 - p0)
    a = np.cross(d, [0.3, 0.2, 1.0])
    a /= np.linalg.norm(a)
    b = np.cross(d, a)
    V = [tuple(p + (sa * a + sb * b) * w / 2) for p, w in ((p0, w0), (p1, w1)) for sa, sb in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return V, [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]


def add_gripper_shadow(r, Rcw, C):
    """The gripper and the forearm as bars around the camera, unseen by it: they only throw their shadow on the board and the pieces.
    Camera frame (x right, y down, z forward), mm: the jaw tips sit on the rays of their pixels about 60 to 70 mm out."""
    j = lambda s: np.array([r.gauss(0, s), r.gauss(0, s), r.gauss(0, s)])  # noqa: E731
    wrist = np.array([15.0, 60.0, -35.0]) + j(6)
    elbow = wrist + np.array([r.uniform(-60, 60), r.uniform(60, 200), r.uniform(-320, -160)])
    bars = [((-25, 58, 4), np.array([-5.0, 16.0, 68.0]) + j(3), 26, 9), ((62, 58, 4), np.array([44.0, 16.0, 60.0]) + j(3), 26, 9),
            (wrist + (0, 0, 55), wrist - (0, 0, 55), 78, 62), (wrist - (0, 0, 40), elbow, 46, 42)]
    if r.random() < 0.5:                                    # the cable that hangs from the wrist
        a = wrist + np.array([r.uniform(-30, 30), 10.0, -20.0])
        for _ in range(3):
            b = a + np.array([r.uniform(-70, 70), r.uniform(-10, 70), r.uniform(-110, -30)])
            bars.append((a, b, 5, 5))
            a = b
    for i, (p0, p1, w0, w1) in enumerate(bars):
        V, F = prism(np.asarray(p0, float) / 1000 / SQ, np.asarray(p1, float) / 1000 / SQ, w0 / 1000 / SQ, w1 / 1000 / SQ)
        ob = NS["mesh_obj"]("shadow%d" % i, ([tuple(Rcw @ np.array(v) + C) for v in V], F), smooth=False, mat=NS["flat_mat"]("shadow", (0.15, 0.15, 0.17), 0.7))
        ob.visible_camera = False
        ob.visible_glossy = False


def add_lamp(r):
    ld = bpy.data.lights.new("lamp", r.choice(["POINT", "SPOT"]))
    d, el, az = r.uniform(12, 30), math.radians(r.uniform(45, 85)), r.uniform(0, 2 * math.pi)
    ld.energy = r.uniform(0.08, 0.45) * d * d * 15
    ld.color = NS["hsv_to_rgb"](r.uniform(0.06, 0.13), r.uniform(0.0, 0.3), 1.0)
    ld.shadow_soft_size = r.uniform(0.08, 0.6)
    if ld.type == "SPOT":
        ld.spot_size = math.radians(r.uniform(50, 100))
    ob = bpy.data.objects.new("lamp", ld)
    bpy.context.scene.collection.objects.link(ob)
    ob.location = (d * math.cos(el) * math.cos(az), d * math.cos(el) * math.sin(az), d * math.sin(el))
    ob.rotation_euler = (Vector((r.uniform(-2, 2), r.uniform(-2, 2), 0)) - ob.location).to_track_quat("-Z", "Y").to_euler()


def rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    x, y, z = axis
    return np.array([[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
                     [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
                     [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]])


def look_camera(rnd, W, H):
    r = random.Random(rnd.random())
    add_seam()
    bpy.context.view_layer.update()
    kinds, w = zip(*sorted(MIX.items()))
    kind = r.choices(kinds, w)[0]
    look = r.choice(POOL[kind])
    if S_ARGS.replay:
        look = REPLAY[REPLAY_I[0] % len(REPLAY)]
        REPLAY_I[0] += 1
        kind = KIND[look["grp"]]
    standing = [p for p in G["LAST"] if not p.get("fallen") and abs(p["ob"].location.x) < 4 and abs(p["ob"].location.y) < 4 and p["ob"].location.z > -1]
    target_ob = None
    if standing and r.random() > S_ARGS.p_empty:
        p = r.choice(standing)
        target_ob = p["ob"]
        tgt = np.array([p["ob"].location.x, p["ob"].location.y, 0.0])
        what = p["t"]
    else:
        tgt = np.array([r.randint(0, 7) - 3.5 + r.uniform(-0.25, 0.25), r.randint(0, 7) - 3.5 + r.uniform(-0.25, 0.25), 0.0])
        what = "-"
    T = np.array(look["T_rel"], float)
    Rcw, C = T[:3, :3], T[:3, 3] / SQ                                  # camera to board, the piece at the origin; squares
    if S_ARGS.replay:
        tgt = np.array([look["piece_mm"][0] / 1000 / SQ, look["piece_mm"][1] / 1000 / SQ, 0.0])
        for p in G["LAST"]:
            p["ob"].location.z -= 100.0
        if standing:
            target_ob, what = standing[0]["ob"], standing[0]["t"]
            target_ob.location = (tgt[0], tgt[1], 0.0)
        bpy.context.view_layer.update()
        K = np.array([[K_REAL[0, 0], 0, W / 2], [0, K_REAL[1, 1], H / 2], [0, 0, 1.0]])
        C = C + tgt
        R = Rcw.T
        STATE.clear()
        STATE.update(look=look["file"], look_kind=kind, target=what, target_xy=tgt[:2].round(4).tolist(), cam_mm=round(float(C[2] * SQ * 1000), 1),
                     hidden=0, set_board=True, set_pieces=True, dof=False, focus=10.0, fstop=1.0, cxy=[float(K_REAL[0, 2]), float(K_REAL[1, 2])])
        return K, R, -R @ C, Vector(C.tolist()), math.asin(max(-1.0, min(1.0, -Rcw[2, 2])))
    # jitter: the loop's own scatter (a few mm sideways, the height by its tolerance and the sag), a small turn of the camera
    if kind == "hover" and r.random() < 0.4:                           # the same view from farther away, for looks higher than the rig's
        C = C * r.uniform(1.0, 1.7)
    C = C + np.array([r.gauss(0, 4e-3), r.gauss(0, 4e-3), 0.0]) / SQ
    C[2] = max(C[2] * r.uniform(0.88, 1.2) + r.gauss(0, 3e-3) / SQ, 0.036 / SQ)
    for ax in np.eye(3):
        Rcw = Rcw @ rot(ax, math.radians(r.gauss(0, 2.0)))
    yaw = rot((0, 0, 1), r.uniform(0, 2 * math.pi))
    Rcw, C = yaw @ Rcw, yaw @ C + tgt
    fs = r.uniform(0.97, 1.03)
    K = np.array([[K_REAL[0, 0] * fs, 0, W / 2], [0, K_REAL[1, 1] * fs, H / 2], [0, 0, 1.0]])
    R = Rcw.T
    shadow, lamp = r.random() < S_ARGS.p_shadow, r.random() < S_ARGS.p_lamp
    if lamp:
        add_lamp(r)
    STATE.clear()
    STATE.update(shadow=shadow, lamp=lamp, look=look["file"], look_kind=kind, target=what, target_xy=tgt[:2].round(4).tolist(), cam_mm=round(float(C[2] * SQ * 1000), 1),
                 hidden=clear_around(C, target_ob), set_board=bool(MODE.get("board")), set_pieces=bool(MODE.get("pieces")),
                 dof=r.random() < S_ARGS.p_dof, focus=r.uniform(5.0, 20.0), fstop=math.exp(r.uniform(math.log(0.3), math.log(1.6))))
    if shadow:
        add_gripper_shadow(r, Rcw, C)
    return K, R, -R @ C, Vector(C.tolist()), math.asin(max(-1.0, min(1.0, -Rcw[2, 2])))


WEB_CAM = NS["set_blender_camera"]


def set_blender_camera(K, R, t, W, H, C):
    ob = WEB_CAM(K, R, t, W, H, C)
    sc = bpy.context.scene
    sc.render.pixel_aspect_x = float(K[1, 1] / K[0, 0])              # fy / fx = 1.092: each pixel is wider than tall
    sc.render.pixel_aspect_y = 1.0
    ob.data.clip_start = 0.02
    if STATE.get("dof"):
        ob.data.dof.use_dof = True
        ob.data.dof.focus_distance = STATE["focus"]
        ob.data.dof.aperture_fstop = STATE["fstop"]
    return ob


WEB_RENDER_ONE = G["render_one"]


NEAR = 0.03                                             # squares: 1.3 mm in front of the lens


def cut_labels(rec):
    """Boxes for a camera this close. render_web.py drops a piece as "behind" when any of its vertices is behind the camera plane: from
    the wrist that is the tall piece right in front of the jaws, the one the loop is after (its head rises past the lens). And the box
    around ALL of a piece's projection, cut at the frame, is far too wide for a piece that leaves the frame next to the lens.
    So every piece also gets the box around the part of its mesh that is in front of the lens AND inside the frame (vis_box), and the
    share of its vertices there (vis_frac); a keypoint behind the lens is marked absent. compose.py labels from these."""
    K, R, t = np.array(rec["K"]), np.array(rec["R"]), np.array(rec["t"])
    W, H = rec["W"], rec["H"]
    obs = [m["ob"] for m in G["LAST"]] + [e["ob"] for e in G["EXTRA"]]
    assert len(obs) == len(rec["pieces"]), (len(obs), len(rec["pieces"]))
    for p, ob in zip(rec["pieces"], obs):
        M = np.array(ob.matrix_world)
        V = G["verts"](ob)
        cam = (V @ M[:3, :3].T + M[:3, 3]) @ R.T + t
        front = cam[:, 2] > NEAR
        uv = cam[front] @ K.T
        uv = uv[:, :2] / uv[:, 2:3]
        uv = uv[(uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)]
        p["vis_frac"] = round(len(uv) / len(V), 4)
        p["vis_box"] = [float(uv[:, 0].min()), float(uv[:, 1].min()), float(uv[:, 0].max()), float(uv[:, 1].max())] if len(uv) >= 10 else None
        if p.get("behind"):
            p.update(behind=p["vis_box"] is None, cut=round(float(1 - front.mean()), 3))
            for k in ("base", "top"):
                if (R @ np.array(p[k + "_w"]) + t)[2] <= NEAR:
                    p[k] = [-1e6, -1e6]


def render_one(idx, fen, a, assets, lib=None):
    rec = WEB_RENDER_ONE(idx, fen, a, assets, lib)
    cut_labels(rec)
    rec["pieces"] = [p for p in rec["pieces"] if p.get("base_w", [0, 0, 0])[2] > -10]
    rec.update(set42=1, square_mm=S_ARGS.square_mm, **STATE)
    return rec


NS.update(SET42_BORDER=set42_border, SET42_HK=set42_hk, SET42_KINDS=set42_kinds, piece_colors=piece_colors, board_material=board_material,
          sample_camera=look_camera, set_blender_camera=set_blender_camera, render_one=render_one, Matrix=Matrix)
NS["main"]()
