# ruff: noqa: SIM115
"""Blender: render a clay turntable (3 azimuths) of every mesh in a normalised library, for the quality gate.

  blender -b -P src/pieces/mesh_sheet.py -- --lib data/pieces/meshes/lib_tripo --out data/pieces/meshes/sheet_tripo
Writes <out>/<id>_<k>.png (k=0..2). Compose with src/pieces/mesh_sheet_compose.py.
"""

import argparse
import json
import math
import os
import sys

import bpy

argv = sys.argv[sys.argv.index("--") + 1 :]
ap = argparse.ArgumentParser()
ap.add_argument("--lib", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--height", type=float, default=1.0)
a = ap.parse_args(argv)
os.makedirs(a.out, exist_ok=True)
idx = json.load(open(os.path.join(a.lib, "index.json")))
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.render.engine = "CYCLES"
sc.cycles.samples = 12
sc.cycles.use_denoising = False
sc.cycles.device = "GPU"
prefs = bpy.context.preferences.addons["cycles"].preferences
prefs.compute_device_type = "OPTIX"
prefs.get_devices()
for d in prefs.devices:
    d.use = d.type == "OPTIX"
sc.render.resolution_x, sc.render.resolution_y = 200, 320
sc.render.image_settings.file_format = "PNG"
w = bpy.data.worlds.new("w")
w.use_nodes = True
w.node_tree.nodes["Background"].inputs[0].default_value = (0.9, 0.9, 0.9, 1)
w.node_tree.nodes["Background"].inputs[1].default_value = 1.0
sc.world = w
mat = bpy.data.materials.new("clay")
mat.use_nodes = True
mat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.55, 0.45, 0.35, 1)
mat.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.5
cam = bpy.data.objects.new("c", bpy.data.cameras.new("c"))
sc.collection.objects.link(cam)
sc.camera = cam
cam.data.lens = 70
sun = bpy.data.objects.new("s", bpy.data.lights.new("s", "SUN"))
sun.data.energy = 3
sun.rotation_euler = (math.radians(50), 0, math.radians(30))
sc.collection.objects.link(sun)
for m in idx:
    bpy.ops.wm.obj_import(filepath=os.path.join(a.lib, m["file"]), forward_axis="Y", up_axis="Z")
    ob = bpy.context.selected_objects[0]
    ob.data.materials.clear()
    ob.data.materials.append(mat)
    for p in ob.data.polygons:
        p.use_smooth = True
    ob.scale = (a.height,) * 3
    for k in range(3):
        ob.rotation_euler = (0, 0, math.radians(k * 120))
        cam.location = (0, -4.2 * a.height, 0.55 * a.height + 0.25)
        cam.rotation_euler = (math.radians(86), 0, 0)
        sc.render.filepath = os.path.join(a.out, f"{m['id']}_{k}.png")
        bpy.ops.render.render(write_still=True)
    bpy.data.objects.remove(ob, do_unlink=True)
