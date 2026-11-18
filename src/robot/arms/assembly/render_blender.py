#!/usr/bin/env python3
"""Presentation renders of the stock vs long (+140/+150) SO-101 (Blender 4.2 Cycles on CPU + PIL annotation).

Two stages per image: Blender renders a raw PNG and a JSON of projected anchor points; then plain Python (PIL) draws the labels.
Run from the repo root (BL = blender 4.2.3, PY = python with numpy/PIL/mujoco/scipy; TMP is any scratch dir). Cycles CPU, 48 samples, 1600x1000 (top: 2000x1000):

  python src/robot/arms/assembly/reach_pose.py e8 190        # once: so101_long_reach_e8.ply
  python src/robot/arms/assembly/anchors.py                  # once: anchors_long_{ready,stretched}.json
  # zsh: use $=M; modes: "compare stretched", "compare ready", "board", "labels stretched", "top" (top needs --res 2000x1000)
  for M in "compare stretched" "compare ready" "board" "labels stretched" "top"; do
    $BL -b -P src/robot/arms/assembly/render_blender.py -- $M --tmp $TMP --samples 48 --res 1600x1000
    $PY src/robot/arms/assembly/render_blender.py annotate $M --tmp $TMP
  done
Outputs go to src/robot/arms/media/: render_stock_vs_long.png (stretched), render_stock_vs_long_ready.png, render_long_over_board.png,
render_labelled_links.png, render_compare_board_top.png.
"""
import json, math, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MEDIA = HERE.parent / "media"
try:
    import bpy, bmesh
    from mathutils import Vector
    from bpy_extras.object_utils import world_to_camera_view
    IN_BLENDER = True
except ImportError:
    IN_BLENDER = False

S = 0.057; BOARD_TOP = 0.0235
OUT = {"stretched": "render_stock_vs_long.png", "ready": "render_stock_vs_long_ready.png"}


def parse(argv):
    a = dict(mode=argv[0], pose=None, tmp="/tmp", samples=48, res="1600x1000", cpus=4)
    rest = argv[1:]
    if rest and not rest[0].startswith("--"): a["pose"] = rest.pop(0)
    for i in range(0, len(rest), 2): a[rest[i][2:]] = rest[i + 1]
    a["W"], a["H"] = map(int, a["res"].split("x")); a["samples"] = int(a["samples"]); a["cpus"] = int(a["cpus"])
    return a


def name_of(a):
    return {"compare": f"compare_{a['pose']}", "board": "board", "labels": "labels", "top": "top"}[a["mode"]]


# ------------------------------------------------------------------ Blender stage
def mat_vc(name="vc", rough=0.45):
    m = bpy.data.materials.new(name); m.use_nodes = True
    nt = m.node_tree; bs = nt.nodes["Principled BSDF"]
    col = nt.nodes.new("ShaderNodeAttribute"); col.attribute_name = "Col"
    nt.links.new(col.outputs["Color"], bs.inputs["Base Color"]); bs.inputs["Roughness"].default_value = rough
    return m


def mat_flat(name, rgb, rough=0.4, spec=0.5):
    m = bpy.data.materials.new(name); m.use_nodes = True; bs = m.node_tree.nodes["Principled BSDF"]
    bs.inputs["Base Color"].default_value = (*rgb, 1); bs.inputs["Roughness"].default_value = rough
    bs.inputs["Specular IOR Level"].default_value = spec
    return m


def load_ply(path, mat, loc=(0, 0, 0), flat_boxes=False):
    bpy.ops.wm.ply_import(filepath=str(path), forward_axis="Y", up_axis="Z")
    o = bpy.context.selected_objects[0]; o.data.materials.append(mat)
    if flat_boxes: bpy.ops.object.shade_auto_smooth(angle=math.radians(35))
    else: bpy.ops.object.shade_smooth()
    o.location = loc
    return o


def world_bounds(o):
    bpy.context.view_layer.update()
    pts = [o.matrix_world @ Vector(c) for c in o.bound_box]
    return [min(p[i] for p in pts) for i in range(3)], [max(p[i] for p in pts) for i in range(3)]


def setup(a, bg=0.88, ground=0.84):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene; sc.render.engine = "CYCLES"; sc.cycles.device = "CPU"
    sc.cycles.samples = a["samples"]; sc.cycles.use_denoising = True; sc.cycles.denoiser = "OPENIMAGEDENOISE"
    sc.render.threads_mode = "FIXED"; sc.render.threads = a["cpus"]
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = a["W"], a["H"], 100
    sc.view_settings.view_transform = "Standard"
    w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (bg, bg, bg * 1.02, 1); w.node_tree.nodes["Background"].inputs[1].default_value = 1.0
    bpy.ops.mesh.primitive_plane_add(size=20, location=(0, 0, -0.0015)); g = bpy.context.object
    g.data.materials.append(mat_flat("ground", (ground,) * 3, rough=0.9, spec=0.0))
    sun = bpy.data.lights.new("sun", "SUN"); sun.energy = 3.0; sun.angle = math.radians(14)
    so = bpy.data.objects.new("sun", sun); sc.collection.objects.link(so); so.rotation_euler = (math.radians(38), math.radians(8), math.radians(-35))
    return sc


def camera(sc, target, az, el, dist, ortho=None, lens=35):
    cd = bpy.data.cameras.new("cam"); co = bpy.data.objects.new("cam", cd); sc.collection.objects.link(co); sc.camera = co
    if ortho: cd.type = "ORTHO"; cd.ortho_scale = ortho
    else: cd.lens = lens
    t = Vector(target); az, el = math.radians(az), math.radians(el)
    co.location = t + dist * Vector((math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el)))
    co.rotation_euler = (t - co.location).to_track_quat("-Z", "Y").to_euler()
    return co


def project(sc, cam, p):
    bpy.context.view_layer.update()
    v = world_to_camera_view(sc, cam, Vector(p)); return [v.x * sc.render.resolution_x, (1 - v.y) * sc.render.resolution_y]


def render(sc, a, proj):
    raw = Path(a["tmp"]) / f"{name_of(a)}_raw.png"
    sc.render.filepath = str(raw); sc.render.image_settings.file_format = "PNG"; sc.render.image_settings.color_mode = "RGB"
    bpy.ops.render.render(write_still=True)
    (Path(a["tmp"]) / f"{name_of(a)}.json").write_text(json.dumps(proj))


def mode_compare(a):
    ply = lambda arm: HERE / f"so101_{arm}_{a['pose']}.ply"
    sc = setup(a); vc = mat_vc()
    if a["pose"] == "stretched":  # stock behind (+y), long in front; one side view
        stock = load_ply(ply("stock"), vc, (0, 0.34, 0)); long_ = load_ply(ply("long"), vc, (0, 0, 0))
        cam = camera(sc, (0.39, 0.17, 0.11), 0, 32, 4, ortho=1.16)
    else:  # side by side
        stock = load_ply(ply("stock"), vc, (-0.22, 0, 0)); long_ = load_ply(ply("long"), vc, (0.22, 0, 0))
        cam = camera(sc, (0.0, 0, 0.31), 0, 10, 4, ortho=1.32)
    proj = {}
    for k, o in (("stock", stock), ("long", long_)):
        lo, hi = world_bounds(o)
        proj[k] = dict(reach_mm=(hi[0] - lo[0]) * 1000, height_mm=hi[2] * 1000,
                       x0=project(sc, cam, (lo[0], lo[1] - 0.06, 0)), x1=project(sc, cam, (hi[0], lo[1] - 0.06, 0)),
                       top=project(sc, cam, ((lo[0] + hi[0]) / 2, 0, hi[2])), foot=project(sc, cam, ((lo[0] + hi[0]) / 2, lo[1] - 0.06, 0)),
                       xc=(lo[0] + hi[0]) / 2, tip_top=project(sc, cam, (hi[0], (lo[1] + hi[1]) / 2, hi[2])), zmax=project(sc, cam, (lo[0], (lo[1] + hi[1]) / 2, hi[2])))
    render(sc, a, proj)


# --- chess pieces (lathe profiles; r, z as fractions of piece height; base radius 0.225 h => base diameter 45 % of height)
PROFILES = {
    "p": [(0, 0), (.225, 0), (.225, .07), (.17, .12), (.09, .30), (.07, .50), (.13, .55), (.07, .60), (0, .60)],
    "r": [(0, 0), (.225, 0), (.225, .08), (.17, .14), (.12, .20), (.11, .70), (.16, .76), (.19, .78), (.19, 1.0), (0, 1.0)],
    "n": [(0, 0), (.225, 0), (.225, .09), (.16, .16), (.12, .35), (0, .35)],
    "b": [(0, 0), (.225, 0), (.225, .07), (.16, .13), (.09, .30), (.07, .52), (.13, .56), (.09, .60), (.12, .68), (.12, .80), (.05, .94), (.0, .94)],
    "q": [(0, 0), (.225, 0), (.225, .06), (.16, .11), (.09, .30), (.07, .60), (.14, .66), (.10, .72), (.17, .86), (.19, .92), (.10, .93), (0, .93)],
    "k": [(0, 0), (.225, 0), (.225, .06), (.16, .11), (.09, .30), (.07, .60), (.14, .66), (.10, .72), (.16, .84), (.12, .86), (.06, .86), (0, .86)],
}
HEIGHT = {"p": .050, "r": .055, "n": .060, "b": .070, "q": .085, "k": .095}


def lathe(profile, h, mat):
    bm = bmesh.new(); vs = [bm.verts.new((r * h, 0, z * h)) for r, z in profile]
    es = [bm.edges.new((vs[i], vs[i + 1])) for i in range(len(vs) - 1)]
    bmesh.ops.spin(bm, geom=vs + es, cent=(0, 0, 0), axis=(0, 0, 1), angle=2 * math.pi, steps=40)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6); bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new("piece"); bm.to_mesh(me); bm.free()
    o = bpy.data.objects.new("piece", me); bpy.context.scene.collection.objects.link(o); o.data.materials.append(mat)
    for p in o.data.polygons: p.use_smooth = True
    return o


def prim(kind, loc, mat, parent, scale=(1, 1, 1), rot=(0, 0, 0), size=1.0):
    if kind == "sphere": bpy.ops.mesh.primitive_uv_sphere_add(radius=size, location=loc, segments=24, ring_count=12)
    else: bpy.ops.mesh.primitive_cube_add(size=size, location=loc)
    o = bpy.context.object; o.scale = scale; o.rotation_euler = rot; o.data.materials.append(mat); o.parent = parent
    bpy.ops.object.shade_smooth() if kind == "sphere" else None
    return o


def make_piece(kind, mat, facing):
    h = HEIGHT[kind]; o = lathe(PROFILES[kind], h, mat); P = lambda x, y, z: (x * h, y * h, z * h)
    if kind == "p": prim("sphere", P(0, 0, .67), mat, o, size=.115 * h)
    elif kind == "r":
        for i in range(4):  # crenellations
            ang = i * math.pi / 2 + math.pi / 4
            prim("cube", P(.155 * math.cos(ang), .155 * math.sin(ang), 1.0 + .0), mat, o, scale=(.07 * h, .07 * h, .09 * h), rot=(0, 0, ang))
    elif kind == "n":  # neck leaning forward (+y before rotation), head, snout, ears
        prim("cube", P(0, .03, .55), mat, o, scale=(.20 * h, .20 * h, .50 * h), rot=(math.radians(-12), 0, 0), size=1.0)
        prim("cube", P(0, .17, .80), mat, o, scale=(.16 * h, .36 * h, .17 * h), rot=(math.radians(-20), 0, 0))
        prim("cube", P(-.05, -.02, .94), mat, o, scale=(.04 * h, .06 * h, .12 * h)); prim("cube", P(.05, -.02, .94), mat, o, scale=(.04 * h, .06 * h, .12 * h))
    elif kind == "b": prim("sphere", P(0, 0, .97), mat, o, size=.04 * h)
    elif kind == "q": prim("sphere", P(0, 0, .98), mat, o, size=.06 * h)
    elif kind == "k":
        prim("cube", P(0, 0, .97), mat, o, scale=(.05 * h, .05 * h, .22 * h)); prim("cube", P(0, 0, 1.0 - .04), mat, o, scale=(.17 * h, .05 * h, .05 * h))
    o.rotation_euler = (0, 0, facing)
    return o


def board_objects(border=0.025):
    ext = 8 * S + 2 * border
    bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, BOARD_TOP / 2)); s = bpy.context.object; s.scale = (ext, ext, BOARD_TOP)
    s.data.materials.append(mat_flat("slab", (0.20, 0.11, 0.06), 0.5))
    bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, BOARD_TOP + 0.0003)); fr = bpy.context.object; fr.scale = (ext, ext, 0.0006)  # border tone
    fr.data.materials.append(mat_flat("border", (0.62, 0.45, 0.27), 0.45))
    bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, BOARD_TOP + 0.0005)); ln = bpy.context.object; ln.scale = (8 * S + 0.003, 8 * S + 0.003, 0.0010)  # thin dark line at the playing-area edge
    ln.data.materials.append(mat_flat("line", (0.12, 0.07, 0.04), 0.5))
    light, dark = mat_flat("light", (0.80, 0.68, 0.50), 0.35), mat_flat("dark", (0.30, 0.17, 0.09), 0.35)
    for i in range(8):
        for j in range(8):
            bpy.ops.mesh.primitive_cube_add(size=1, location=((i - 3.5) * S, (j - 3.5) * S, BOARD_TOP + 0.0006))
            q = bpy.context.object; q.scale = (S, S, 0.0012); q.data.materials.append(dark if (i + j) % 2 == 0 else light)  # a1 (i=j=0) is dark


def mode_board(a):
    sc = setup(a, bg=0.88, ground=0.80); board_objects()
    white, black = mat_flat("white", (0.93, 0.89, 0.76), 0.3), mat_flat("black", (0.045, 0.04, 0.04), 0.3)
    back = "rnbqkbnr"
    for i in range(8):
        for rank, kind, mat, fac in ((0, back[i], white, 0), (1, "p", white, 0), (7, back[i], black, math.pi), (6, "p", black, math.pi)):
            o = make_piece(kind, mat, fac); o.location = ((i - 3.5) * S, (rank - 3.5) * S, BOARD_TOP)
    load_ply(HERE / "so101_long_reach_e8.ply", mat_vc("arm"))
    cam = camera(sc, (0.0, 0.0, 0.08), -62, 30, 1.3, lens=38)
    render(sc, a, {"e8": project(sc, cam, (0.5 * S, 3.5 * S, 0.19)), "e8_board": project(sc, cam, (0.5 * S, 3.5 * S, BOARD_TOP))})


def mode_labels(a):
    sc = setup(a); load_ply(HERE / f"so101_long_{a['pose']}.ply", mat_vc())
    cam = camera(sc, (0.37, 0.0, 0.09), 22, 20, 4, ortho=1.0)
    anc = json.loads((HERE / f"anchors_long_{a['pose']}.json").read_text())
    render(sc, a, {k: project(sc, cam, v) for k, v in anc.items()})


def mode_top(a):
    sc = setup(a); load_ply(HERE / "compare_ready_57mm_board.ply", mat_vc("c", 0.5), flat_boxes=True)
    camera(sc, (0, -0.08, 0.0), 0, 90, 4, ortho=1.7)  # use --res 1600x800
    render(sc, a, {})


# ------------------------------------------------------------------ PIL stage
def annotate(a):
    from PIL import Image, ImageDraw, ImageFont
    n = name_of(a); im = Image.open(Path(a["tmp"]) / f"{n}_raw.png").convert("RGB"); pr = json.loads((Path(a["tmp"]) / f"{n}.json").read_text())
    W, H = im.size; k = W / 1600
    F = lambda s, b=True: ImageFont.truetype(f"/usr/share/fonts/truetype/dejavu/DejaVuSans{'-Bold' if b else ''}.ttf", int(s * k))
    d = ImageDraw.Draw(im); INK = (35, 38, 45); ORANGE = (230, 90, 10)

    def text(xy, s, f, fill=INK, anchor="mm", box=False):
        if box:
            l, t, r, b = d.textbbox(xy, s, font=f, anchor=anchor); d.rounded_rectangle((l - 12 * k, t - 8 * k, r + 12 * k, b + 8 * k), 8 * k, fill=(255, 255, 255), outline=fill, width=max(1, int(2 * k)))
        d.text(xy, s, font=f, fill=fill, anchor=anchor)

    def line(p, q, fill=INK, w=2): d.line([tuple(p), tuple(q)], fill=fill, width=max(1, int(w * k)))

    def arrow(p, q, fill=INK, w=3):
        line(p, q, fill, w); ang = math.atan2(q[1] - p[1], q[0] - p[0]); r = 11 * k
        d.polygon([tuple(q), (q[0] - r * math.cos(ang - .4), q[1] - r * math.sin(ang - .4)), (q[0] - r * math.cos(ang + .4), q[1] - r * math.sin(ang + .4))], fill=fill)

    if a["mode"] == "compare":
        for key, title in (("stock", "Stock SO-101"), ("long", "Long SO-101 (upper arm +140, forearm +150 mm)")):
            p = pr[key]
            if a["pose"] == "stretched":
                up = key == "stock"  # stock line goes above its arm, long line below its arm
                y = p["zmax"][1] - 70 * k if up else (p["x0"][1] + p["x1"][1]) / 2 + 22 * k
                arrow((p["x0"][0] + 4, y), (p["x1"][0], y), INK); arrow((p["x1"][0] - 4, y), (p["x0"][0], y), INK)
                for x in (p["x0"][0], p["x1"][0]): line((x, y - 14 * k), (x, y + 14 * k))
                text(((p["x0"][0] + p["x1"][0]) / 2, y + (-32 if up else 30) * k), f"horizontal reach {p['reach_mm']:.0f} mm", F(26), INK, box=True)
                text((p["x0"][0] + 2, y + (-78 if up else 78) * k), title, F(26, False), INK, anchor="lm")
            else:
                x, ytop = p["top"][0], p["top"][1]
                text((x, p["foot"][1] + 46 * k), title.split(" (")[0], F(30), INK)
                text((x, p["foot"][1] + 80 * k), f"height {p['height_mm']:.0f} mm", F(24, False), INK)
                if key == "stock": line((p["top"][0] - 120 * k, ytop), (p["top"][0] + 120 * k, ytop), (120, 120, 120), 2)
                else: line((p["top"][0] - 120 * k, ytop), (p["top"][0] + 120 * k, ytop), (120, 120, 120), 2)
        if a["pose"] == "ready":
            text((W / 2, 60 * k), "Ready pose (every move starts and ends here); long arm: upper arm +140 mm, forearm +150 mm", F(26, False), INK)
        else:
            dr = pr["long"]["reach_mm"] - pr["stock"]["reach_mm"]; text((W / 2, 60 * k), f"Stretched pose: the long arm reaches {dr:.0f} mm further", F(30), INK)
        out = MEDIA / OUT[a["pose"]]
    elif a["mode"] == "labels":
        def callout(anchor, box_xy, lines, colour, fills=None):
            p = pr[anchor]; line(box_xy, p, colour, 3); d.ellipse((p[0] - 7 * k, p[1] - 7 * k, p[0] + 7 * k, p[1] + 7 * k), fill=colour)
            f1, f2 = F(28), F(22, False); w = max(d.textlength(lines[0], font=f1), d.textlength(lines[1], font=f2) if len(lines) > 1 else 0) + 28 * k; h = (64 if len(lines) > 1 else 44) * k
            x0, y0 = box_xy[0] - w / 2, box_xy[1] - h / 2 if box_xy[1] < H / 2 else box_xy[1] - h / 2
            d.rounded_rectangle((x0, y0, x0 + w, y0 + h), 10 * k, fill=(255, 255, 255), outline=colour, width=int(3 * k))
            d.text((box_xy[0], y0 + (22 if len(lines) > 1 else 22) * k), lines[0], font=f1, fill=colour, anchor="mm")
            if len(lines) > 1: d.text((box_xy[0], y0 + 48 * k), lines[1], font=f2, fill=INK, anchor="mm")
        xs = lambda key: pr[key][0]
        callout("upper_arm", (xs("upper_arm") - 20 * k, 150 * k), ["Upper arm 282 mm", "stock 142 mm  (+140 mm)"], ORANGE)
        callout("forearm", (xs("forearm") + 20 * k, 150 * k), ["Forearm 281 mm", "stock 131 mm  (+150 mm)"], ORANGE)
        G = (60, 80, 100)
        callout("base", (xs("base") + 20 * k, H - 150 * k), ["Base + shoulder pan", "unchanged"], G)
        callout("wrist", (xs("wrist") - 20 * k, H - 150 * k), ["Wrist (flex + roll)", "unchanged"], G)
        callout("gripper", (xs("gripper") + 60 * k, H - 260 * k), ["Gripper", "unchanged"], G)
        text((W / 2, 52 * k), "Long SO-101: only two printed links change (orange)", F(32), INK)
        out = MEDIA / "render_labelled_links.png"
    elif a["mode"] == "board":
        text((W / 2, 52 * k), "Long SO-101 reaching e8: 57 mm squares, 25 mm border, pan axis 75 mm behind the playing area", F(24), INK)
        out = MEDIA / "render_long_over_board.png"
    else:
        text((W * 0.25, 50 * k), "stock arm, 57 mm board", F(28), INK); text((W * 0.75, 50 * k), "long arm, 57 mm board", F(28), INK)
        out = MEDIA / "render_compare_board_top.png"
    im.save(out, optimize=True); print("wrote", out, out.stat().st_size // 1024, "kB")


if __name__ == "__main__":
    if IN_BLENDER:
        a = parse(sys.argv[sys.argv.index("--") + 1:])
        {"compare": mode_compare, "board": mode_board, "labels": mode_labels, "top": mode_top}[a["mode"]](a)
    elif sys.argv[1] == "annotate":
        annotate(parse(sys.argv[2:]))
