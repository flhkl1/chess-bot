"""Build the ready-to-print Bambu Studio / OrcaSlicer 3MF projects for the Bambu X1C with the per-region modifier volumes and the material preset
(issue #32, materials study).  usage: build_project_3mfs.py <orca AppRun> <orca resources/profiles dir> <work dir> [material ...] [--plates p1,p2]

For every plate: (1) slice with the Orca CLI (arrangement on the bed, like slice_kit.py) with the material's flattened X1C profile, (2) add the box
modifier volumes (add_modifiers_3mf.py), strip the G-code and thumbnails, (3) re-slice the result as a validation (no error, estimate), (4) copy the
modifier project to slicer/bambu_x1c_projects/<material>/<plate>.3mf and write slicer/projects_estimates.json.
Process overrides per material (walls, infill) come from MATERIAL; modifier boxes are in the plate STL's own frame (PLATES below)."""
import json, re, subprocess, sys, pathlib, shutil, os
ROOT = pathlib.Path(__file__).resolve().parents[1]
args = [a for a in sys.argv[1:] if not a.startswith("--")]
orca, prof, work = args[0], pathlib.Path(args[1]), pathlib.Path(args[2]); mats = args[3:] or ["PLA", "ASA", "PAHT-CF"]
only = next((a.split("=", 1)[1].split(",") for a in sys.argv[1:] if a.startswith("--plates=")), None)
fl = str(ROOT / "tools/flatten_profile.py"); mod = str(ROOT / "tools/add_modifiers_3mf.py")
V, M, P = "BBL", "Bambu Lab X1 Carbon 0.4 nozzle", "0.20mm Standard @BBL X1C"
FILAMENT = {"PLA": "Bambu PLA Basic @BBL X1C", "ASA": "Bambu ASA @BBL X1C", "PAHT-CF": "Bambu PAHT-CF @BBL X1C", "PETG": "Bambu PETG HF @BBL X1C", "TPU": "Bambu TPU 95A HF @BBL X1C"}
# base process: 4 walls, 20% gyroid, tree supports at 45 deg (PRINT_SETTINGS.md); modifiers add walls / infill where the FE says layer adhesion governs
OV = {"wall_loops": "4", "sparse_infill_density": "20%", "sparse_infill_pattern": "gyroid", "enable_support": "1", "support_type": "tree(auto)", "support_threshold_angle": "45", "layer_height": "0.2", "curr_bed_type": "Textured PEI Plate"}      # Supernode X1C: textured PEI (SUPERNODE.md); ASA refuses the Cool Plate
MAT_OV = {"ASA": {"brim_type": "outer_only", "brim_width": "5"}, "PAHT-CF": {"brim_type": "outer_only", "brim_width": "5"}}      # warping on the 282 mm parts
SPEC = json.load(open(ROOT / "tools/modifier_specs.json"))
for mat in mats:
    flat = work / mat; flat.mkdir(parents=True, exist_ok=True)
    def fp(kind, name, out, ov=None): subprocess.run([sys.executable, fl, str(prof / V), kind, name, str(out)] + [f"{k}={x}" for k, x in (ov or {}).items()], check=True)
    fp("machine", M, flat / "machine.json"); fp("filament", FILAMENT[mat], flat / "filament.json")
    for pn, d in SPEC["plates"].items():
        if only and pn not in only: continue
        if mat not in d.get("materials", ["PLA", "ASA", "PAHT-CF", "PETG"]): continue
        o = flat / pn; shutil.rmtree(o, ignore_errors=True); o.mkdir()
        proc = flat / f"process_{pn}.json"; fp("process", P, proc, {**OV, **MAT_OV.get(mat, {}), **d.get("process", {})})
        stls = [str(ROOT / s) for s in d["stl"]]
        r = subprocess.run([orca, "--slice", "0", "--arrange", "1", "--allow-rotations", "--load-settings", f"{flat / 'machine.json'};{proc}", "--load-filaments", str(flat / "filament.json"),
                            "--outputdir", str(o), "--export-3mf", "base.3mf"] + stls, capture_output=True, text=True)
        if not (o / "base.3mf").exists(): print(mat, pn, "BASE FAILED", r.stdout[-300:], r.stderr[-300:]); continue
        spec = {"boxes": d.get("boxes", []), "object_settings": d.get("object_settings", {})}
        json.dump(spec, open(o / "spec.json", "w")); out = o / f"{pn}.3mf"
        subprocess.run([sys.executable, mod, str(o / "base.3mf"), str(out), str(o / "spec.json")], check=True, capture_output=True)
        v = work / "v" / mat / pn; shutil.rmtree(v, ignore_errors=True); v.mkdir(parents=True)
        r = subprocess.run([orca, "--slice", "1", "--outputdir", str(v), "--export-statistics", str(out)], capture_output=True, text=True)
        g = list(v.glob("plate_*.gcode"))
        if not g: print(mat, pn, "SLICE FAILED", r.stdout[-400:], r.stderr[-300:]); continue
        t = open(g[0], errors="ignore").read(); tm = re.search(r"total estimated time: ([^\n]+)", t).group(1); gm = float(re.search(r"filament used \[g\] = ([\d.]+)", t).group(1))
        st = json.load(open(str(g[0]).replace(".gcode", ".statistics.json"))); sup = sum(x.get("support_weight", 0) for x in st["objects"])
        dst = ROOT / "slicer/bambu_x1c_projects" / mat; dst.mkdir(parents=True, exist_ok=True); shutil.copy(out, dst / f"{pn}.3mf")
        est = json.load(open(ROOT / "slicer/projects_estimates.json")) if (ROOT / "slicer/projects_estimates.json").exists() else {}
        est[f"bambu_x1c/{mat}/{pn}"] = {"time": tm, "filament_g": gm, "support_g": round(sup, 1), "boxes": len(spec["boxes"]), "walls": d.get("process", {}).get("wall_loops", "4")}
        json.dump(est, open(ROOT / "slicer/projects_estimates.json", "w"), indent=1); print(mat, pn, tm, gm, "g", flush=True)
