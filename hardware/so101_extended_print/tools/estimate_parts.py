"""Per-part print time / filament estimate with OrcaSlicer CLI (profiles already flattened by slice_kit.py).
usage: estimate_parts.py <orca AppRun> <slice work dir (slice_kit.py's)> -> slicer/estimates_per_part.json"""
import json, subprocess, sys, pathlib, re
ROOT = pathlib.Path(__file__).resolve().parents[1]
orca, work = sys.argv[1], pathlib.Path(sys.argv[2])
files = sorted(list((ROOT/"stl/stock_oriented").glob("*.stl")) + list((ROOT/"stl/long_arm").glob("*.stl")) + list((ROOT/"stl/springs").glob("*.stl")) + list((ROOT/"stl/split").glob("*.stl")) + list((ROOT/"stl/superseded_extended_50mm").glob("*.stl")) + list((ROOT/"stl/optional").glob("*.stl"))
               + [ROOT/"upstream/SO-ARM100/STL/Gauges/Gauge_0.STL", ROOT/"upstream/SO-ARM100/STL/Gauges/Gauge_tight_1.STL"])
only = set(sys.argv[3:])  # optional: stems to (re)estimate; the rest of the existing JSON is kept
out = ROOT/"slicer/estimates_per_part.json"
est = json.load(open(out)) if only and out.exists() else {}
if only: files = [f for f in files if f.stem in only]
for pk in ("bambu_x1c", "prusa_mk3s"):
    d = work/pk
    for f in files:
        o = work/"single"/pk/f.stem; o.mkdir(parents=True, exist_ok=True)
        for g in o.glob("*.gcode"): g.unlink()
        r = subprocess.run([orca, "--slice", "0", "--arrange", "1", "--allow-rotations", "--load-settings", f"{d/'machine.json'};{d/'process.json'}",
                            "--load-filaments", str(d/"filament.json"), "--outputdir", str(o), "--export-statistics", str(f)], capture_output=True, text=True)
        g = list(o.glob("plate_1.gcode"))
        if not g: est.setdefault(f.stem, {})[pk] = {"error": "slice failed"}; print(pk, f.stem, "FAILED"); continue
        t = g[0].read_text()
        tm = (re.search(r"total estimated time: ([^\n]+)", t) or re.search(r"estimated printing time \(normal mode\) = ([^\n]+)", t)).group(1)
        gm = float(re.search(r"filament used \[g\] = ([\d.]+)", t).group(1))
        sup = json.load(open(o/"plate_1.statistics.json"))["objects"][0].get("support_weight", 0)
        est.setdefault(f.stem, {})[pk] = {"time": tm, "filament_g": gm, "support_g": round(sup, 1)}
        print(pk, f.stem, est[f.stem][pk]); g[0].unlink()
json.dump(est, open(out, "w"), indent=1)
