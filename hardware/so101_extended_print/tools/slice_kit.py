"""Slice every plate of the kit with the OrcaSlicer 2.5.1 CLI, for the two Supernode printers, and write
slicer/<printer>/<plate>.3mf plus slicer/estimates.json (print time, filament grams, support grams).
Needs the OrcaSlicer AppImage extracted (see slicer/README.md) and a checkout of OrcaSlicer's resources/profiles.
usage: slice_kit.py <orca AppRun> <orca resources/profiles dir> <work dir>"""
import json, subprocess, sys, pathlib, re, shutil, os
ROOT = pathlib.Path(__file__).resolve().parents[1]
orca, prof, work = sys.argv[1], pathlib.Path(sys.argv[2]), pathlib.Path(sys.argv[3]); work.mkdir(parents=True, exist_ok=True)
fl = str(ROOT/"tools/flatten_profile.py")
ST, NE, OP, UP = ROOT/"stl/stock_oriented", ROOT/"stl/long_arm", ROOT/"stl/optional", ROOT/"upstream/SO-ARM100/STL/Gauges"
LK = pathlib.Path(os.environ.get("LINKS_DIR", NE))   # final links: stl/long_arm (+125 mm per link); LINKS_DIR overrides
UPPER = sorted(LK.glob("Upper_arm*_spring.stl")) or sorted(LK.glob("Upper_arm*.stl")); UNDER = sorted(LK.glob("Under_arm*.stl"))   # the upper arm WITH the spring hook ear + pin
SHOULDER = sorted((ROOT/"stl/springs").glob("Rotation_Pitch*springpost.stl"))   # stock shoulder bracket + spring strut and pin
# plate name -> list of STL files
PLATES = {
 "1_upper_arm_plus140": UPPER,   # one link per plate (292 mm and 281 mm: diagonal on the bed, two do not share it). Print one for the follower, then one for the leader
 "1_forearm_plus150": UNDER,
 "1_shoulder_bracket_springpost": SHOULDER,   # reprint of the stock Rotation_Pitch with the spring strut; one per arm
 "0_fit_gauges": [UP/"Gauge_0.STL", UP/"Gauge_tight_1.STL"],
 "2_wrist_camera_mount": [OP/"wrist_hexnut_camera_mount.stl"],
 "3_stock_spare_a_base_and_pitch": [ST/"Base_SO101.stl", ST/"Rotation_Pitch_SO101.stl", ST/"Base_motor_holder_SO101.stl"],
 "3_stock_spare_b_wrist_and_jaw": [ST/"Wrist_Roll_Follower_SO101.stl", ST/"Wrist_Roll_Pitch_SO101.stl", ST/"Moving_Jaw_SO101.stl",
                                   ST/"Motor_holder_SO101_Base.stl", ST/"Motor_holder_SO101_Wrist.stl", ST/"WaveShare_Mounting_Plate_SO101.stl"],
 "3_stock_spare_c_stock_links": [ST/"Upper_arm_SO101.stl", ST/"Under_arm_SO101.stl"],
 }
# overhead camera mount parts: one plate each (X1C refuses to arrange the big base next to others)
for n in ("arm_base","cam_mount_bottom","cam_mount_middle","cam_mount_top"): PLATES[f"4_overhead_uvc32_{n}"] = [OP/f"overhead_uvc32_{n}.stl"]
for n in ("cam_mount_bottom","cam_mount_top"): PLATES[f"4_overhead_webcam_{n}"] = [OP/f"overhead_webcam_{n}.stl"]
OV = {"wall_loops": "4", "sparse_infill_density": "20%", "sparse_infill_pattern": "gyroid", "enable_support": "1",
      "support_type": "tree(auto)", "support_threshold_angle": "45", "layer_height": "0.2"}
# split links (two pieces + splice plates per link; each piece fits the MK3S+ straight)
SP = ROOT/"stl/split"
for key, tag in (("Upper_arm_SO101_plus140_spring", "upper"), ("Under_arm_SO101_plus150", "forearm")):
    PLATES[f"6_split_{tag}_A"] = [SP/f"{key}_split_A.stl"]; PLATES[f"6_split_{tag}_B"] = [SP/f"{key}_split_B.stl"]; PLATES[f"6_split_{tag}_plates"] = [SP/f"{key}_splice_plates.stl"]
LN = ROOT/"stl/candidates/leader_long_not_used"   # leader stays STOCK (user decision): these upright pieces are kept, not shipped
PLATES["9_leader_long_not_used_upper_B_yup"] = [LN/"Upper_arm_SO101_plus140_spring_split_B_yup.stl"]   # shoulder-end piece (horn prong + spring ear) standing on its cheek face (leader)
PLATES["9_leader_long_not_used_forearm_A_yup"] = [LN/"Under_arm_SO101_plus150_split_A_yup.stl"]   # elbow-end piece standing on its cheek face (leader; the hand load stays in the layer plane)
# per-plate process overrides: 6 perimeters in the spring-ear region (structural agent #53: layer-adhesion hot spot at the ear root)
PLATE_OV = {"1_upper_arm_plus140": {"wall_loops": "6"}, "6_split_upper_B": {"wall_loops": "6"},
            "9_leader_long_not_used_forearm_A_yup": {"wall_loops": "6", "brim_type": "outer_only", "brim_width": "5"},
            "9_leader_long_not_used_upper_B_yup": {"wall_loops": "6", "brim_type": "outer_only", "brim_width": "5"}}
PRINTERS = {
 "bambu_x1c": ("BBL", "Bambu Lab X1 Carbon 0.4 nozzle", "0.20mm Standard @BBL X1C", "Bambu PLA Basic @BBL X1C"),
 "prusa_mk3s": ("Prusa", "Prusa MK3S 0.4 nozzle", "0.20mm Standard @MK3S 0.4", "Generic PLA @Prusa MK4"),
}
def flat(v, kind, name, out, ov=None):
    subprocess.run([sys.executable, fl, str(prof/v), kind, name, str(out)] + [f"{k}={x}" for k, x in (ov or {}).items()], check=True)
only = sys.argv[4:]   # optional plate-name prefixes to (re)slice, e.g. 1_; the rest of estimates.json is kept
out_json = ROOT/"slicer/estimates.json"
est = json.load(open(out_json)) if only and out_json.exists() else {}
if only: PLATES = {k: v for k, v in PLATES.items() if k.startswith(tuple(only))}
for pk, (v, m, p, f) in PRINTERS.items():
    d = work/pk; d.mkdir(exist_ok=True)
    flat(v, "machine", m, d/"machine.json"); flat(v, "process", p, d/"process.json", OV); flat(v, "filament", f, d/"filament.json")
    for pn, files in PLATES.items():
        o = d/pn; shutil.rmtree(o, ignore_errors=True); o.mkdir()
        # --arrange 1 lays the objects out on the bed; orientation is left as exported (--orient not given)
        proc = d/"process.json"
        if pn in PLATE_OV: proc = d/f"process_{pn}.json"; flat(v, "process", p, proc, {**OV, **PLATE_OV[pn]})
        r = subprocess.run([orca, "--slice", "0", "--arrange", "1", "--allow-rotations", "--load-settings", f"{d/'machine.json'};{proc}",
                            "--load-filaments", str(d/"filament.json"), "--outputdir", str(o), "--export-3mf", f"{pn}.3mf",
                            "--export-statistics"] + [str(x) for x in files], capture_output=True, text=True)
        g = list(o.glob("plate_*.gcode"))
        if not g:
            print(pk, pn, "FAILED", r.stdout[-300:], r.stderr[-300:]); est[f"{pk}/{pn}"] = {"error": "slice failed"}; continue
        plates = []
        for gc in sorted(g):
            t = open(gc).read(); 
            tm = (re.search(r"total estimated time: ([^\n]+)", t) or re.search(r"estimated printing time \(normal mode\) = ([^\n]+)", t)).group(1)
            gm = float(re.search(r"filament used \[g\] = ([\d.]+)", t).group(1))
            st = json.load(open(str(gc).replace(".gcode", ".statistics.json")))
            sup = sum(x.get("support_weight", 0) for x in st["objects"])
            plates.append({"time": tm, "filament_g": gm, "support_g": round(sup, 1),
                           "objects": [x["name"] for x in st["objects"]]})
        est[f"{pk}/{pn}"] = {"plates": plates, "files": [x.name for x in files]}
        (ROOT/"slicer"/pk).mkdir(parents=True, exist_ok=True)
        if pn[0] in "0126":  # only the must-print / test / wrist-mount plates are shipped (3MFs are 1-11 MB each); rerun the script for the others
            shutil.copy(o/f"{pn}.3mf", ROOT/"slicer"/pk/f"{pn}.3mf")
        print(pk, pn, plates)
    shutil.copy(d/"process.json", ROOT/"slicer"/pk/"process_flattened.json")
json.dump(est, open(out_json, "w"), indent=1)
