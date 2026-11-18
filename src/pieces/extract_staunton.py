# ruff: noqa: SIM115
"""Blender: pull one piece per type out of the Poly Haven chess_set (CC0) and Khronos ABeautifulGame (CC BY 4.0) models
and write them in the renderer's piece frame (z up, base at z=0, height 1, vertical axis at x=y=0, no materials).

  blender -b -P src/pieces/extract_staunton.py -- --poly data/pieces/meshes/polyhaven/chess_set.gltf \
      --khr data/pieces/meshes/khronos/ABeautifulGame.glb --out data/pieces/meshes/lib_staunton
"""

import argparse
import json
import os
import sys

import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1 :]
ap = argparse.ArgumentParser()
ap.add_argument("--poly", required=True)
ap.add_argument("--khr", required=True)
ap.add_argument("--out", required=True)
a = ap.parse_args(argv)
os.makedirs(a.out, exist_ok=True)
PICK = {
    "polyhaven_staunton": (
        a.poly,
        {
            "K": ["piece_king_white"],
            "Q": ["piece_queen_white"],
            "B": ["piece_bishop_white_01"],
            "R": ["piece_rook_white_01"],
            "N": ["piece_knight_white_01"],
            "P": ["piece_pawn_white_01"],
        },
        "CC0",
        "https://polyhaven.com/a/chess_set",
        "Riley Queen (Poly Haven)",
    ),
    "khronos_abeautifulgame": (
        a.khr,
        {
            "K": ["King_W"],
            "Q": ["Queen_W"],
            "B": ["Bishop_W1"],
            "R": ["Castle_W1"],
            "N": ["Knight_W1"],
            "P": ["Pawn_Body_W1", "Pawn_Top_W1"],
        },
        "CC BY 4.0",
        "https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/ABeautifulGame",
        "Moeen Sayed and Mujtaba Sayed (SideFX/ASWF), glTF conversion Ed Mackey",
    ),
}
index = []
for sid, (path, pick, lic, url, author) in PICK.items():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=path)
    for t, names in pick.items():
        bpy.ops.object.select_all(action="DESELECT")
        objs = [bpy.data.objects[n] for n in names]
        # bake world transform, drop everything else, join
        keep = []
        for o in objs:
            c = o.copy()
            c.data = o.data.copy()
            bpy.context.scene.collection.objects.link(c)
            c.parent = None
            c.matrix_world = o.matrix_world
            keep.append(c)
        for c in keep:
            c.select_set(True)
        bpy.context.view_layer.objects.active = keep[0]
        bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
        if len(keep) > 1:
            bpy.ops.object.join()
        ob = bpy.context.view_layer.objects.active
        ob.data.materials.clear()
        bb = [Vector(c) for c in ob.bound_box]
        mn = Vector([min(v[i] for v in bb) for i in range(3)])
        mx = Vector([max(v[i] for v in bb) for i in range(3)])
        # glTF import is already z-up in Blender; centre xy, base at z=0, height 1
        h = mx.z - mn.z
        for v in ob.data.vertices:
            v.co = Vector(
                ((v.co.x - (mn.x + mx.x) / 2) / h, (v.co.y - (mn.y + mx.y) / 2) / h, (v.co.z - mn.z) / h)
            )
        mid = f"{sid}_{t}0"
        bpy.ops.object.select_all(action="DESELECT")
        ob.select_set(True)
        bpy.ops.wm.obj_export(
            filepath=os.path.join(a.out, mid + ".obj"),
            export_selected_objects=True,
            export_materials=False,
            export_uv=False,
            forward_axis="Y",
            up_axis="Z",
        )
        rad = max((Vector((v.co.x, v.co.y, 0)).length for v in ob.data.vertices if v.co.z < 0.1), default=0.2)
        index.append(
            {
                "id": mid,
                "set": sid,
                "type": t,
                "file": mid + ".obj",
                "base_radius": rad,
                "n_faces": len(ob.data.polygons),
                "source": url,
                "license": lic,
                "author": author,
            }
        )
json.dump(index, open(os.path.join(a.out, "index.json"), "w"), indent=1)
print("EXTRACTED", len(index))
