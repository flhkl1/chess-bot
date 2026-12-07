"""Blender (Workbench + Freestyle outline) renderer for the manual.  blender -b -P bl_render.py -- job.json
job = {res:[w,h], samples, frames:[{out, cam:{target,az,el,dist,ortho}, objs:[{id|prim,..., M:[4x4 m], col, alpha}]}]}.
LEGO look: flat colours, studio light + cavity, black Freestyle outline, white (or transparent) background."""
import bpy, bmesh, json, sys, math, os
from mathutils import Matrix, Vector
job = json.load(open(sys.argv[sys.argv.index("--")+1]))
sc = bpy.context.scene
bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene
sc.render.engine = "BLENDER_WORKBENCH"; W, H = job["res"]; sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = W, H, 100
sc.render.film_transparent = job.get("transparent", False)
sh = sc.display.shading; sh.light = "STUDIO"; sh.studio_light = "paint.sl" if "paint.sl" in [s.name for s in bpy.context.preferences.studio_lights] else sh.studio_light
sh.color_type = "OBJECT"; sh.show_cavity = True; sh.cavity_type = "BOTH"; sh.cavity_ridge_factor = 0.6; sh.cavity_valley_factor = 0.9
sh.show_object_outline = False; sh.show_specular_highlight = False; sh.background_type = "VIEWPORT"; sh.background_color = (1, 1, 1)
sc.display.render_aa = "8"; sc.world = bpy.data.worlds.new("w"); sc.world.color = (1, 1, 1)
sc.view_settings.view_transform = "Standard"
sc.render.use_freestyle = True; sc.render.line_thickness_mode = "ABSOLUTE"; sc.render.line_thickness = job.get("line", 1.6)
vl = sc.view_layers[0]; vl.use_freestyle = True
ls = vl.freestyle_settings.linesets.new("outline") if not vl.freestyle_settings.linesets else vl.freestyle_settings.linesets[0]
ls.select_silhouette = True; ls.select_border = True; ls.select_crease = True; vl.freestyle_settings.crease_angle = math.radians(job.get("crease", 38))
if ls.linestyle is None: ls.linestyle = bpy.data.linestyles.new("ls")
ls.linestyle.color = (0.05, 0.05, 0.07); ls.linestyle.thickness = job.get("line", 1.6)
cam_d = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cam_d); sc.collection.objects.link(cam); sc.camera = cam
cam_d.type = "ORTHO"; cam_d.clip_start = 0.01; cam_d.clip_end = 50

meshes = {}
def stl(path):
    if path not in meshes:
        before = set(bpy.data.objects.keys()); bpy.ops.wm.stl_import(filepath=path)
        o = [bpy.data.objects[k] for k in bpy.data.objects.keys() if k not in before][0]
        meshes[path] = o.data; bpy.data.objects.remove(o)
    return meshes[path]
mats = {}
def objcol(o, col):
    o.color = (*col[:3], 1)
def tube(p0, p1, r, seg=24):
    p0, p1 = Vector(p0), Vector(p1); L = (p1-p0).length; me = bpy.data.meshes.new("c"); bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r, depth=L); bm.to_mesh(me); bm.free()
    return me, Matrix.Translation((p0+p1)/2)@(Vector((0, 0, 1)).rotation_difference((p1-p0).normalized())).to_matrix().to_4x4()
def coil(p0, p1, R, r, turns, hook=True, seg=10):
    import numpy as np
    p0, p1 = Vector(p0), Vector(p1); ax = (p1-p0).normalized(); L = (p1-p0).length
    u = ax.orthogonal().normalized(); v = ax.cross(u)
    n = int(turns*28); pts = []
    for i in range(n+1):
        t = i/n; a = 2*math.pi*turns*t; pts.append(p0+ax*(L*t)+u*(R*math.cos(a))+v*(R*math.sin(a)))
    me = bpy.data.meshes.new("coil"); bm = bmesh.new(); rings = []
    for i, p in enumerate(pts):
        d = (pts[min(i+1, n)]-pts[max(i-1, 0)]).normalized(); a = d.orthogonal().normalized(); b = d.cross(a)
        rings.append([bm.verts.new(p+a*(r*math.cos(2*math.pi*k/seg))+b*(r*math.sin(2*math.pi*k/seg))) for k in range(seg)])
    for i in range(n):
        for k in range(seg): bm.faces.new((rings[i][k], rings[i][(k+1) % seg], rings[i+1][(k+1) % seg], rings[i+1][k]))
    bm.to_mesh(me); bm.free(); return me, Matrix.Identity(4)
def make(ob):
    if "prim" in ob:
        if ob["prim"] == "cyl": me, M = tube(ob["p0"], ob["p1"], ob["r"]); mw = M
        elif ob["prim"] == "coil": me, mw = coil(ob["p0"], ob["p1"], ob["R"], ob["r"], ob["turns"])
        elif ob["prim"] == "box":
            me = bpy.data.meshes.new("b"); bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1.0); bm.to_mesh(me); bm.free(); mw = Matrix(ob["M"])@Matrix.Diagonal((*ob["size"], 1))
        elif ob["prim"] == "mesh":   # raw verts/faces in metres
            me = bpy.data.meshes.new("m"); me.from_pydata(ob["v"], [], ob["f"]); me.update(); mw = Matrix.Identity(4)
        o = bpy.data.objects.new(ob.get("name", "p"), me); o.matrix_world = mw
    else:
        me = stl(ob["stl"]); o = bpy.data.objects.new(ob["id"], me)
        M = Matrix(ob["M"]); s = ob.get("scale", 1.0); o.matrix_world = M@Matrix.Diagonal((s, s, s, 1))
    sc.collection.objects.link(o); objcol(o, ob.get("col", (0.8, 0.8, 0.8)))
    if "prim" not in ob or ob["prim"] in ("coil", "mesh"): bpy.ops.object.select_all(action="DESELECT")
    for p in o.data.polygons: p.use_smooth = False
    return o
for fr in job["frames"]:
    rr = fr.get("res", job["res"]); sc.render.resolution_x, sc.render.resolution_y = rr
    made = [make(ob) for ob in fr["objs"]]
    c = fr["cam"]; az, el, d = math.radians(c["az"]), math.radians(c["el"]), c["dist"]; t = Vector(c["target"])
    cam.location = t+Vector((d*math.cos(el)*math.cos(az), d*math.cos(el)*math.sin(az), d*math.sin(el)))
    cam.rotation_euler = (t-cam.location).to_track_quat("-Z", "Y").to_euler(); cam_d.ortho_scale = c["ortho"]
    if c.get("roll"): cam.rotation_euler.rotate_axis("Z", math.radians(c["roll"]))
    sc.render.filepath = fr["out"]; os.makedirs(os.path.dirname(fr["out"]), exist_ok=True); bpy.ops.render.render(write_still=True)
    for o in made: bpy.data.objects.remove(o)
