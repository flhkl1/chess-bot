"""Build the PACKED Bambu X1C PLA projects (several parts per plate, per-object settings and modifier boxes) from the packing of tools/pack_plates.py, slice them with the
OrcaSlicer command line, and write the estimates and one top-view figure per plate.  The 3MF is written directly (Bambu/Orca flavour, the layout of the single-part projects of
build_project_3mfs.py): one object per part (mesh in its source-STL frame, a component transform restores the bbox-centre offset), a build item with rotation + translation from the
packing, object-level settings, modifier boxes as modifier parts of their own object, the project settings of the existing PLA project.
  python tools/build_packed_3mfs.py <orca AppRun> <work dir> [--option min|safe|all]  -> slicer/bambu_x1c_projects/PLA_packed/*.3mf, slicer/packing/{plates.json,estimates.json}, drawings/packing/*.png"""
import json, math, pathlib, re, shutil, subprocess, sys, zipfile
import numpy as np, trimesh
from shapely import affinity
ROOT = pathlib.Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "tools"))
import pack_plates as P
orca, work = sys.argv[1], pathlib.Path(sys.argv[2]); work.mkdir(parents=True, exist_ok=True)
option = sys.argv[sys.argv.index("--option") + 1] if "--option" in sys.argv else "all"
SPEC = json.load(open(ROOT / "tools/modifier_specs.json"))["plates"]
OBJ_SET = {"upper_arm": {"wall_loops": "5"}, "bracket": {"wall_loops": "5"}, "shoe_L": {"wall_loops": "6", "sparse_infill_density": "100%"}, "shoe_R": {"wall_loops": "6", "sparse_infill_density": "100%"}}
BOXES = {"upper_arm": SPEC["1_upper_arm_plus140"]["boxes"], "forearm": SPEC["1_forearm_plus150"]["boxes"]}
PLATES = {   # name -> parts
    "A_upper_arm": ["upper_arm", "camera_mount", "gauge_0", "gauge_tight_1"],
    "B_forearm": ["forearm", "bracket", "shoe_L", "shoe_R"],
    "G_gauges": ["gauge_0", "gauge_tight_1"],
    "A2_upper_arm_no_gauges": ["upper_arm", "camera_mount"]}
NUDGE = {"upper_arm": (-1.0, 4.0)}      # mm (x, y) added to the packed position of the upper arm (all upper-arm plates)
WANT = {"min": ["A_upper_arm", "B_forearm"], "safe": ["G_gauges", "A2_upper_arm_no_gauges", "B_forearm"]}
WANT["all"] = list(PLATES)
TPL = zipfile.ZipFile(ROOT / "slicer/bambu_x1c_projects/PLA/1_forearm_plus150.3mf")        # project settings, rels, content types
def mesh_xml(oid, uuid, verts, faces):
    vs = "\n".join(f'     <vertex x="{x:.6f}" y="{y:.6f}" z="{z:.6f}"/>' for x, y, z in verts); ts = "\n".join(f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in faces)
    return f'  <object id="{oid}" p:UUID="{uuid}" type="model">\n   <mesh>\n    <vertices>\n{vs}\n    </vertices>\n    <triangles>\n{ts}\n    </triangles>\n   </mesh>\n  </object>\n'
HEAD = '<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p">\n <metadata name="Application">BambuStudio-02.08.01.55</metadata>\n <metadata name="OrcaSlicer">2.5.1</metadata>\n <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
def box_mesh(lo, hi, off):
    lo = np.array(lo, float) - off; hi = np.array(hi, float) - off
    v = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    return v, [(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4), (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]
def write_3mf(pname, plate, out):
    res, objs_cfg, items, inst, files, rels = [], [], [], [], {}, []
    for i, pl in enumerate(plate):
        n = pl["name"]; m = trimesh.load(ROOT / P.PARTS[n]); off = (m.bounds[0] + m.bounds[1]) / 2; zmin = m.bounds[0][2]
        stem = f"{n}"; mp = f"3D/Objects/{stem}_{i + 1}.model"
        mid = 100 * (i + 1)                                                     # object ids inside the mesh files must be unique across ALL files (Orca resolves components by id)
        body = mesh_xml(mid, f"0001{i:04d}-81cb-4c03-9d28-80fed5dfa1dc", m.vertices - off, m.faces)
        comps = [f'    <component p:path="/{mp}" objectid="{mid}" p:UUID="0001{i:04d}-b206-40ff-9872-83e8017abed1" transform="1 0 0 0 1 0 0 0 1 {off[0]:.6f} {off[1]:.6f} {off[2]:.6f}"/>']
        parts = [f'    <part id="1" subtype="normal_part">\n      <metadata key="name" value="{n}"/>\n      <metadata key="matrix" value="1 0 0 {off[0]} 0 1 0 {off[1]} 0 0 1 {off[2]} 0 0 0 1"/>\n      <metadata key="source_file" value="{pathlib.Path(P.PARTS[n]).name}"/>\n      <metadata key="source_object_id" value="0"/>\n      <metadata key="source_volume_id" value="0"/>\n      <metadata key="source_offset_x" value="{off[0]}"/>\n      <metadata key="source_offset_y" value="{off[1]}"/>\n      <metadata key="source_offset_z" value="{off[2]}"/>\n      <mesh_stat edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n    </part>']
        for j, b in enumerate(BOXES.get(n, [])):
            lo_b = np.maximum(np.array(b["min"], float), m.bounds[0]); hi_b = np.minimum(np.array(b["max"], float), m.bounds[1])      # clipped to the part's bbox: Orca counts modifier volumes in its bed-boundary check
            v, t = box_mesh(lo_b, hi_b, off); body += mesh_xml(mid + j + 1, f"0003{i:02d}{j:02d}-61cb-4c03-9d28-80fed5dfa1dc", v, t)
            comps.append(f'    <component p:path="/{mp}" objectid="{mid + j + 1}" p:UUID="0003{i:02d}{j:02d}-62cb-4c03-9d28-80fed5dfa1dc" transform="1 0 0 0 1 0 0 0 1 {off[0]:.6f} {off[1]:.6f} {off[2]:.6f}"/>')
            st = "\n".join(f'      <metadata key="{k}" value="{x}"/>' for k, x in b["settings"].items())
            parts.append(f'    <part id="{j + 2}" subtype="modifier_part">\n      <metadata key="name" value="{b["name"]}"/>\n      <metadata key="matrix" value="1 0 0 {off[0]} 0 1 0 {off[1]} 0 0 1 {off[2]} 0 0 0 1"/>\n      <metadata key="source_file" value="{b["name"]}.stl"/>\n      <metadata key="source_object_id" value="0"/>\n      <metadata key="source_volume_id" value="{j + 1}"/>\n      <metadata key="source_offset_x" value="{off[0]}"/>\n      <metadata key="source_offset_y" value="{off[1]}"/>\n      <metadata key="source_offset_z" value="{off[2]}"/>\n{st}\n      <mesh_stat edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n    </part>')
        files[mp] = HEAD + ' <resources>\n' + body + ' </resources>\n <build/>\n</model>\n'
        rels.append(f' <Relationship Target="/{mp}" Id="rel-{i + 1}" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>')
        oid = 1000 + i
        res.append(f'  <object id="{oid}" p:UUID="0000{i:04d}-61cb-4c03-9d28-80fed5dfa1dc" type="model">\n   <components>\n' + "\n".join(comps) + '\n   </components>\n  </object>\n')
        a = math.radians(pl["angle"]); c, s = math.cos(a), math.sin(a); cx, cy = P.HULL[n].centroid.x, P.HULL[n].centroid.y
        tx = cx - (c * cx - s * cy) + pl["tx"]; ty = cy - (s * cx + c * cy) + pl["ty"]
        items.append(f'  <item objectid="{oid}" p:UUID="0000{i:04d}-b1ec-4553-aec9-835e5b724bb4" transform="{c:.9f} {s:.9f} 0 {-s:.9f} {c:.9f} 0 0 0 1 {tx:.6f} {ty:.6f} {-zmin:.6f}" printable="1"/>')
        os_ = "\n".join(f'    <metadata key="{k}" value="{x}"/>' for k, x in OBJ_SET.get(n, {}).items())
        objs_cfg.append(f'  <object id="{oid}" auto_drop="1">\n    <metadata key="name" value="{n}"/>\n    <metadata key="extruder" value="1"/>\n{os_}\n' + "\n".join(parts) + '\n  </object>')
        inst.append(f'    <model_instance>\n      <metadata key="object_id" value="{oid}"/>\n      <metadata key="instance_id" value="0"/>\n      <metadata key="identify_id" value="{100 + i}"/>\n    </model_instance>')
    model = HEAD + ' <resources>\n' + "".join(res) + ' </resources>\n <build p:UUID="2c7c17d8-22b5-4d84-8835-1976022ea369">\n' + "\n".join(items) + '\n </build>\n</model>\n'
    cfg = '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n' + "\n".join(objs_cfg) + '\n  <plate>\n    <metadata key="plater_id" value="1"/>\n    <metadata key="plater_name" value=""/>\n    <metadata key="locked" value="false"/>\n    <metadata key="filament_map_mode" value="Auto For Flush"/>\n' + "\n".join(inst) + '\n  </plate>\n  <assemble>\n  </assemble>\n</config>\n'
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", TPL.read("[Content_Types].xml")); z.writestr("_rels/.rels", '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n</Relationships>')
        z.writestr("3D/3dmodel.model", model); z.writestr("Metadata/model_settings.config", cfg); z.writestr("Metadata/project_settings.config", TPL.read("Metadata/project_settings.config"))
        z.writestr("3D/_rels/3dmodel.model.rels", '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n' + "\n".join(rels) + '\n</Relationships>')
        for k, v in files.items(): z.writestr(k, v)
def figure(pname, plate, est, out):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    f, ax = plt.subplots(figsize=(7.2, 7.2)); ax.add_patch(plt.Rectangle((0, 0), 256, 256, fill=False, lw=2)); ax.add_patch(plt.Rectangle((0, 0), 18, 28, color="0.8")); ax.add_patch(plt.Rectangle((P.MARGIN, P.MARGIN), 256 - 2 * P.MARGIN, 256 - 2 * P.MARGIN, fill=False, ls=":", lw=0.8))
    for pl, col in zip(plate, plt.cm.tab10.colors):
        x, y = pl["poly"].exterior.xy; ax.fill(x, y, color=col, alpha=0.55); ax.plot(x, y, color=col); c = pl["poly"].centroid; ax.text(c.x, c.y, pl["name"].replace("_", "\n"), ha="center", va="center", fontsize=8)
    ax.set_xlim(-5, 261); ax.set_ylim(-5, 261); ax.set_aspect("equal"); ax.set_xlabel("bed x (mm)"); ax.set_ylabel("bed y (mm)")
    ax.set_title(f"{pname}: {est}" + f"\nPLA, Bambu X1C 256 x 256; margin {P.MARGIN:g} mm, part spacing {P.SPACING:g} mm (hull-based)", fontsize=9); f.tight_layout(); f.savefig(out, dpi=110); plt.close(f)
dst = ROOT / "slicer/bambu_x1c_projects/PLA_packed"; dst.mkdir(parents=True, exist_ok=True); (ROOT / "drawings/packing").mkdir(parents=True, exist_ok=True); (ROOT / "slicer/packing").mkdir(parents=True, exist_ok=True)
est_f = ROOT / "slicer/packing/estimates.json"; est = json.load(open(est_f)) if est_f.exists() else {}; layout = {}
fl = str(ROOT / "tools/flatten_profile.py")
for pn in WANT[option]:
    plate = P.pack(PLATES[pn]); assert plate is not None, pn
    for pl in plate:                                                              # NUDGE: the tree-support brim at the arm's low tip reached y = -1.8 mm (off the bed) on the first release (print-prep check of the sliced G-code)
        dx, dy = NUDGE.get(pl["name"], (0.0, 0.0)); pl["tx"] += dx; pl["ty"] += dy; pl["poly"] = affinity.translate(pl["poly"], dx, dy); pl["grown"] = affinity.translate(pl["grown"], dx, dy)
    out = work / f"{pn}.3mf"; write_3mf(pn, plate, out); shutil.copy(out, dst / f"{pn}.3mf")
    v = work / "v" / pn; shutil.rmtree(v, ignore_errors=True); v.mkdir(parents=True)
    r = subprocess.run([orca, "--slice", "1", "--outputdir", str(v), "--export-statistics", str(out)], capture_output=True, text=True)
    g = list(v.glob("plate_*.gcode"))
    if not g: print(pn, "SLICE FAILED", r.stdout[-600:], r.stderr[-400:]); continue
    t = open(g[0], errors="ignore").read(); tm = re.search(r"total estimated time: ([^\n]+)", t).group(1); gm = float(re.search(r"filament used \[g\] = ([\d.]+)", t).group(1))
    st = json.load(open(str(g[0]).replace(".gcode", ".statistics.json"))); sup = sum(x.get("support_weight", 0) for x in st["objects"])
    xs = [float(m.group(1)) for m in re.finditer(r"^G1 X([\d.]+)", t, re.M)]; ys = [float(m.group(1)) for m in re.finditer(r"^G1 [^\n]*Y([\d.]+)", t, re.M)]
    est[pn] = {"parts": PLATES[pn], "time": tm, "filament_g": gm, "support_g": round(sup, 1)}; layout[pn] = [dict(name=p["name"], angle=p["angle"], tx=p["tx"], ty=p["ty"]) for p in plate]
    figure(pn, plate, f"{tm}, {gm:.0f} g", ROOT / f"drawings/packing/{pn}.png"); print(pn, tm, gm, "g, support", round(sup, 1), "bbox gcode", round(min(xs), 1), round(max(xs), 1), round(min(ys), 1), round(max(ys), 1), flush=True)
json.dump(est, open(est_f, "w"), indent=1); json.dump(layout, open(ROOT / "slicer/packing/plates.json", "w"), indent=1)
