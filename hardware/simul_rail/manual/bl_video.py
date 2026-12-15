"""Blender (Workbench + Freestyle outline) animation renderer: scene objects are built once, each frame sets offsets/visibility/camera.
 blender -b -P bl_video.py -- shot.json     shot = {res, line, objs:[{id,stl|prim..,M,scale,col}], frames:[{out, cam, off:{id:[dx,dy,dz]}, hide:[ids]}]}"""
import bpy, bmesh, json, sys, math, os
from mathutils import Matrix, Vector
job = json.load(open(sys.argv[sys.argv.index("--")+1]))
bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene
sc.render.engine = "BLENDER_WORKBENCH"; W, H = job["res"]; sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = W, H, 100
sc.render.film_transparent = False
sh = sc.display.shading; sh.light = "STUDIO"; sh.studio_light = "paint.sl" if "paint.sl" in [s_.name for s_ in bpy.context.preferences.studio_lights] else sh.studio_light; sh.color_type = "OBJECT"; sh.show_cavity = True; sh.cavity_type = "BOTH"; sh.cavity_ridge_factor = 0.6; sh.cavity_valley_factor = 0.9
sh.show_object_outline = not job.get("freestyle", True); sh.show_specular_highlight = False; sh.background_type = "VIEWPORT"; sh.background_color = (1, 1, 1)
sc.display.render_aa = "5"; sc.world = bpy.data.worlds.new("w"); sc.world.color = (1, 1, 1); sc.view_settings.view_transform = "Standard"
sc.render.use_freestyle = job.get("freestyle", True); sc.render.line_thickness_mode = "ABSOLUTE"; sc.render.line_thickness = job.get("line", 2.0)
vl = sc.view_layers[0]; vl.use_freestyle = job.get("freestyle", True); ls = vl.freestyle_settings.linesets.new("outline")
ls.select_silhouette = True; ls.select_border = True; ls.select_crease = True; vl.freestyle_settings.crease_angle = math.radians(38)
if ls.linestyle is None: ls.linestyle = bpy.data.linestyles.new("ls")
ls.linestyle.color = (0.05, 0.05, 0.07); ls.linestyle.thickness = job.get("line", 2.0)
cam_d = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cam_d); sc.collection.objects.link(cam); sc.camera = cam; cam_d.type = "ORTHO"; cam_d.clip_start = 0.01; cam_d.clip_end = 50
sc.render.image_settings.file_format = "PNG"; sc.render.image_settings.compression = 15
meshes = {}
def stl(path):
    if path not in meshes:
        before = set(bpy.data.objects.keys()); bpy.ops.wm.stl_import(filepath=path); o = [bpy.data.objects[k] for k in bpy.data.objects.keys() if k not in before][0]; meshes[path] = o.data; bpy.data.objects.remove(o)
    return meshes[path]
def tube(p0, p1, r, seg=24):
    p0, p1 = Vector(p0), Vector(p1); L = (p1-p0).length; me = bpy.data.meshes.new("c"); bm = bmesh.new(); bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r, depth=L); bm.to_mesh(me); bm.free()
    return me, Matrix.Translation((p0+p1)/2)@(Vector((0, 0, 1)).rotation_difference((p1-p0).normalized())).to_matrix().to_4x4()
objs = {}; base = {}
for ob in job["objs"]:
    if "prim" in ob:
        if ob["prim"] == "mesh": me = bpy.data.meshes.new("m"); me.from_pydata(ob["v"], [], ob["f"]); me.update(); mw = Matrix.Identity(4)
        elif ob["prim"] == "box":
            me = bpy.data.meshes.new("b"); bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1.0); bm.to_mesh(me); bm.free(); mw = Matrix(ob["M"])@Matrix.Diagonal((*ob["size"], 1))
        o = bpy.data.objects.new(ob["id"], me)
    else:
        me = stl(ob["stl"]); o = bpy.data.objects.new(ob["id"], me); s = ob.get("scale", 1.0); mw = Matrix(ob["M"])@Matrix.Diagonal((s, s, s, 1))
    sc.collection.objects.link(o); o.color = (*ob["col"][:3], 1); mw_ = mw
    for p in o.data.polygons: p.use_smooth = False
    objs[ob["id"]] = o; base[ob["id"]] = mw_; o.matrix_world = mw_
n = 0
for fr in job["frames"]:
    for k, o in objs.items():
        off = fr.get("off", {}).get(k, (0, 0, 0)); o.matrix_world = Matrix.Translation(off)@base[k]; o.hide_render = k in fr.get("hide", ())
    c = fr["cam"]; az, el, d = math.radians(c["az"]), math.radians(c["el"]), c["dist"]; t = Vector(c["target"])
    cam.location = t+Vector((d*math.cos(el)*math.cos(az), d*math.cos(el)*math.sin(az), d*math.sin(el))); cam.rotation_euler = (t-cam.location).to_track_quat("-Z", "Y").to_euler(); cam_d.ortho_scale = c["ortho"]
    sc.render.filepath = fr["out"]; os.makedirs(os.path.dirname(fr["out"]), exist_ok=True); bpy.ops.render.render(write_still=True); n += 1
print("RENDERED", n)
