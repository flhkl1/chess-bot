"""Independent check of the packed X1C plates (slicer/bambu_x1c_projects/PLA_packed/*.3mf): the print-day gate for #138/#140.
For every 3MF: (1) the parts are exactly the expected list (no dropped part, no slim fingertips), (2) every part mesh equals the current STL (triangle count and volume, so the #150 steel-pin holes are in),
(3) every part and modifier box lies inside the 256 x 256 bed, outside the X1C front-left exclusion box (0..18 x 0..28), (4) the parts' footprints stay GAP mm apart.
Optional second argument: the directory of sliced G-code (<plate>/plate_1.gcode as written by tools/build_packed_3mfs.py's work dir `v/`): every extrusion and travel move of the model (brim and supports included)
must stay inside MARGIN mm of the bed edge (start/end G-code of the printer is skipped: it parks the nozzle at y = -3 and 265 by design).  The first release failed exactly this (tree-support brim at y = -1.8 mm).
  python tools/verify_packed_plates.py [gcode dir]      exit code 1 on any failure.   Needs trimesh, shapely (the Python 3.12 venv of the kit)."""
import pathlib, re, sys, zipfile
import numpy as np, trimesh
from shapely.geometry import MultiPoint, box
from xml.etree import ElementTree as ET
ROOT = pathlib.Path(__file__).resolve().parents[1]
NS = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02", "p": "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"}
STL = {"Under_arm_SO101_plus150.stl": "stl/long_arm/Under_arm_SO101_plus150.stl", "Upper_arm_SO101_plus140_spring.stl": "stl/long_arm/Upper_arm_SO101_plus140_spring.stl",
       "Rotation_Pitch_SO101_springpost.stl": "stl/springs/Rotation_Pitch_SO101_springpost.stl", "Cclamp_shoe.stl": "stl/cclamp_shoe/Cclamp_shoe.stl",
       "wrist_hexnut_camera_mount.stl": "stl/optional/wrist_hexnut_camera_mount.stl", "Gauge_0.STL": "upstream/SO-ARM100/STL/Gauges/Gauge_0.STL", "Gauge_tight_1.STL": "upstream/SO-ARM100/STL/Gauges/Gauge_tight_1.STL"}
EXPECT = {"A_upper_arm": {"upper_arm", "camera_mount", "gauge_0", "gauge_tight_1"}, "B_forearm": {"forearm", "bracket", "shoe_L", "shoe_R"},
          "G_gauges": {"gauge_0", "gauge_tight_1"}, "A2_upper_arm_no_gauges": {"upper_arm", "camera_mount"}}
BED, EXCL, GAP, MARGIN = 256.0, box(0, 0, 18, 28), 8.0, 0.5
def parse(path):
    z = zipfile.ZipFile(path); model = ET.fromstring(z.read("3D/3dmodel.model")); cfg = ET.fromstring(z.read("Metadata/model_settings.config")); meshes = {}
    for n in z.namelist():
        if n.startswith("3D/Objects/"):
            for o in ET.fromstring(z.read(n)).iter("{%s}object" % NS["m"]):
                meshes[(n, o.get("id"))] = (np.array([[float(x.get(k)) for k in "xyz"] for x in o.iter("{%s}vertex" % NS["m"])]), np.array([[int(x.get(k)) for k in ("v1", "v2", "v3")] for x in o.iter("{%s}triangle" % NS["m"])]))
    objs = {o.get("id"): [(c.get("{%s}path" % NS["p"]).lstrip("/"), c.get("objectid"), np.array(c.get("transform").split(), float).reshape(4, 3)) for c in o.iter("{%s}component" % NS["m"])] for o in model.find("m:resources", NS)}
    srcs = {o.get("id"): [(p.get("subtype"), p.find("metadata[@key='source_file']").get("value"), p.find("metadata[@key='name']").get("value")) for p in o.findall("part")] for o in cfg.findall("object")}
    names = {o.get("id"): o.find("metadata[@key='name']").get("value") for o in cfg.findall("object")}
    items = [(i.get("objectid"), np.array(i.get("transform").split(), float).reshape(4, 3)) for i in model.find("m:build", NS)]
    return meshes, objs, srcs, names, items
def gcode_extent(path):
    ex = re.compile(r"([XY])(-?\d*\.?\d+)"); lo = [1e9, 1e9]; hi = [-1e9, -1e9]; on = False
    for ln in open(path, errors="ignore"):
        if ln.startswith("; FEATURE:"): on = ln[10:].strip() != "Custom"; continue
        if on and ln.startswith(("G0", "G1", "G2", "G3")):
            for a, v in ex.findall(ln): i = "XY".index(a); lo[i] = min(lo[i], float(v)); hi[i] = max(hi[i], float(v))
    return lo, hi
fails = []
def check(ok, msg):
    print(("  ok    " if ok else "  FAIL  ") + msg)
    if not ok: fails.append(msg)
gdir = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else None
for plate, want in EXPECT.items():
    f = ROOT / "slicer/bambu_x1c_projects/PLA_packed" / f"{plate}.3mf"; print("==", plate)
    meshes, objs, srcs, names, items = parse(f); got = set(); hulls = {}
    for oid, Mi in items:
        got.add(names[oid])
        for (path, mid, Mc), (sub, srcf, name) in zip(objs[oid], srcs[oid]):
            v, t = meshes[(path, mid)]; w = (v @ Mc[:3] + Mc[3]) @ Mi[:3] + Mi[3]; lo, hi = w.min(0), w.max(0)
            if sub == "normal_part":
                ref = trimesh.load(ROOT / STL[srcf]); mm = trimesh.Trimesh(w, t, process=False)
                check(len(t) == len(ref.faces) and abs(mm.volume - ref.volume) < 1e-3 * ref.volume, f"{name}: mesh equals {srcf} ({len(t)} triangles, {mm.volume / 1000:.1f} cm3)")
                hulls[name] = MultiPoint(w[:, :2]).convex_hull; check(lo[2] > -0.05, f"{name}: on the bed (z min {lo[2]:.2f})")
            check(lo[0] >= 0 and lo[1] >= 0 and hi[0] <= BED and hi[1] <= BED, f"{name} ({sub}): inside the bed, x [{lo[0]:.1f}, {hi[0]:.1f}] y [{lo[1]:.1f}, {hi[1]:.1f}]")
            if sub == "normal_part": check(not box(lo[0], lo[1], hi[0], hi[1]).intersection(EXCL).area or not hulls[name].intersects(EXCL), f"{name}: clear of the front-left exclusion box")
    check(got == want, f"parts = {sorted(got)} (expected {sorted(want)})")
    ns = list(hulls)
    for i in range(len(ns)):
        for j in range(i + 1, len(ns)): d = hulls[ns[i]].distance(hulls[ns[j]]); check(d >= GAP, f"gap {ns[i]} - {ns[j]} = {d:.1f} mm (>= {GAP:g})")
    if gdir:
        g = gdir / plate / "plate_1.gcode"
        if g.exists(): lo, hi = gcode_extent(g); check(lo[0] >= MARGIN and lo[1] >= MARGIN and hi[0] <= BED - MARGIN and hi[1] <= BED - MARGIN, f"G-code moves (brim and supports included) x [{lo[0]:.1f}, {hi[0]:.1f}] y [{lo[1]:.1f}, {hi[1]:.1f}] inside {MARGIN} mm of the bed edge")
        else: check(False, f"no G-code at {g}")
print("\nFAILED: %d" % len(fails) if fails else "\nall checks passed"); sys.exit(1 if fails else 0)
