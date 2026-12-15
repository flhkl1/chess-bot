"""Add per-region modifier volumes (box meshes with slicer overrides) to a kit plate 3MF (OrcaSlicer / Bambu Studio flavour) and strip the
sliced G-code and thumbnails, so the project opens in Bambu Studio / OrcaSlicer with the modifiers visible and is re-sliced there.

  python add_modifiers_3mf.py in.3mf out.3mf spec.json [--filament-from other.3mf]

spec.json: {"object_offset": null | [dx, dy, dz],
            "boxes": [{"name": "ear root", "min": [x, y, z], "max": [x, y, z], "settings": {"wall_loops": "8", "sparse_infill_density": "40%"}}, ...],
            "object_settings": {"wall_loops": "4"}}
Box coordinates are in the coordinate frame of the plate's source STL (the file in stl/long_arm/ etc.), not in plate coordinates: the script
applies the same placement as the part itself (source_offset of the part's volume matrix), so the boxes stay registered after Orca's arrangement.
"""
import json, re, shutil, sys, zipfile, pathlib
import numpy as np


def box_object(lo, hi, off, uuid, oid):
    lo = np.array(lo, float) - off; hi = np.array(hi, float) - off
    v = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]       # index = 4*ix + 2*iy + iz
    tri = [(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4), (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]
    vs = "\n".join(f'     <vertex x="{x:.6f}" y="{y:.6f}" z="{z:.6f}"/>' for x, y, z in v)
    ts = "\n".join(f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in tri)
    return f'''  <object id="{oid}" p:UUID="{uuid}" type="model">
   <mesh>
    <vertices>
{vs}
    </vertices>
    <triangles>
{ts}
    </triangles>
   </mesh>
  </object>
'''



def main():
    src, dst, spec = sys.argv[1:4]
    S = json.load(open(spec)); zin = zipfile.ZipFile(src)
    names = zin.namelist(); get = lambda n: zin.read(n).decode()
    ms = get("Metadata/model_settings.config"); mm = get("3D/3dmodel.model")
    off = np.array(S.get("object_offset") or [float(re.search(rf'source_offset_{a}" value="([^"]+)"', ms).group(1)) for a in "xyz"])
    drop = lambda n: n.endswith(".gcode") or n.endswith(".png") or n.endswith(".md5") or "statistics" in n or "slice_info" in n or n.endswith("filament_sequence.json") or n == "Metadata/plate_1.json"
    comp_tpl = re.search(r'<component [^>]*/>', mm).group(0)
    comps, parts, files, rels, frag = [], [], {}, [], []
    mesh_path = re.search(r'p:path="/?([^"]+)"', comp_tpl).group(1); main_id = len(S["boxes"]) + 2
    for i, b in enumerate(S["boxes"]):
        oid = i + 2; uid = f"0003{i:04d}-61cb-4c03-9d28-80fed5dfa1dc"
        frag.append(box_object(b["min"], b["max"], off, uid.replace("0003", "0004", 1), oid))
        c = re.sub(r'objectid="\d+"', f'objectid="{oid}"', comp_tpl); c = re.sub(r'p:UUID="[^"]*"', f'p:UUID="{uid}"', c); comps.append(c)
        mat = re.search(r'<metadata key="matrix" value="([^"]+)"/>', ms).group(1)
        st = "\n".join(f'      <metadata key="{k}" value="{v}"/>' for k, v in b["settings"].items())
        parts.append(f'''    <part id="{i + 2}" subtype="modifier_part">
      <metadata key="name" value="{b['name']}"/>
      <metadata key="matrix" value="{mat}"/>
      <metadata key="source_file" value="{b['name']}.stl"/>
      <metadata key="source_object_id" value="0"/>
      <metadata key="source_volume_id" value="{i + 1}"/>
      <metadata key="source_offset_x" value="{off[0]}"/>
      <metadata key="source_offset_y" value="{off[1]}"/>
      <metadata key="source_offset_z" value="{off[2]}"/>
{st}
      <mesh_stat edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>
    </part>''')
    mm = mm.replace(comp_tpl, comp_tpl + "\n    " + "\n    ".join(comps), 1)
    mm = re.sub(r'(<object id=")\d+(" p:UUID="00000001)', rf'\g<1>{main_id}\2', mm, count=1); mm = re.sub(r'(<item objectid=")\d+', rf'\g<1>{main_id}', mm, count=1)
    ms = ms.replace('<object id="2" auto_drop', f'<object id="{main_id}" auto_drop', 1).replace('<metadata key="object_id" value="2"/>', f'<metadata key="object_id" value="{main_id}"/>', 1)
    obj_set = "\n".join(f'    <metadata key="{k}" value="{v}"/>' for k, v in (S.get("object_settings") or {}).items())
    ms = re.sub(r'(<metadata key="extruder" value="1"/>)', r'\1\n' + obj_set, ms, count=1) if obj_set else ms
    ms = ms.replace("    </part>\n  </object>", "    </part>\n" + "\n".join(parts) + "\n  </object>", 1)
    ms = re.sub(r'\s*<metadata key="(gcode_file|thumbnail_file|thumbnail_no_light_file|top_file|pick_file)" value="[^"]*"/>', "", ms)
    rl = get("3D/_rels/3dmodel.model.rels").replace("</Relationships>", "\n".join(rels) + "\n</Relationships>")
    ct = get("[Content_Types].xml")
    with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as zo:
        for n in names:
            if drop(n):
                continue
            data = {"Metadata/model_settings.config": ms, "3D/3dmodel.model": mm, "3D/_rels/3dmodel.model.rels": rl}.get(n)
            if n == mesh_path:
                data = zin.read(n).decode().replace(" </resources>", "".join(frag) + " </resources>", 1)
            zo.writestr(n, data if data is not None else zin.read(n))
    print("wrote", dst, "boxes", len(S["boxes"]), "offset", off.round(2).tolist())


if __name__ == "__main__":
    main()
