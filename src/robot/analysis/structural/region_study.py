"""Per-region strength study (issue #32): perimeters and infill vs minimum safety factor in each region, ASA, same load cases.
Runs: STRUCT_WALLS=n STRUCT_INFILL_E=x run_fe.py --mat ASA_TDS --tag {w4,w6,w8,i40,w6i40} (2.4 mm bricks).  Writes results/structural/materials/region_study.json and prints a markdown table.
SF = min over the cases (sustained = static far / horizontal / scan-worst, transient = the five servo-stall cases) of min(in-plane p1 SF, interlayer SF) in the region."""
import json
from common import RESULTS
TAGS = [("w4", "4 walls, 20% (baseline)"), ("w6", "6 walls, 20%"), ("w8", "8 walls, 20%"), ("i40", "4 walls, 40%"), ("w6i40", "6 walls, 40%")]
SUST = ("static_far_spring", "static_horiz_spring", "static_scanworst_spring", "static_scanworst_fore_spring")
REG = {"horn_end": "yoke / horn holes", "pocket_end": "servo pocket end", "rails": "long span", "transition": "transitions incl. spring-ear root"}
out = {}
rows = []
for link in ("upper", "fore"):
    for tag, lab in TAGS:
        p = RESULTS / "fe" / f"{link}_e140_150_{tag}_ASA_TDS.json"
        if not p.exists() and tag == "w4":      # the material-study run (tag mat) is the same configuration: 4 walls, 20% gyroid, 2.4 mm bricks
            p = RESULTS / "fe" / f"{link}_e140_150_mat_ASA_TDS.json"
        if not p.exists():
            continue
        d = json.loads(p.read_text()); r = {}
        for kind, cs in (("sustained", SUST), ("transient", [n for n in d["cases"] if n.startswith("stall")])):
            for rn in REG:
                v = [min(d["cases"][n]["regions"][rn]["sf_inplane_p1"], d["cases"][n]["regions"][rn]["sf_layer"]) for n in cs if n in d["cases"] and rn in d["cases"][n]["regions"]]
                r[f"{kind}_{rn}"] = min(v) if v else None
        r["sag_rot_mrad"] = (d["cases"]["static_far_spring"].get("distal_rel_rotation_mrad") or [None, None])[1]
        out[f"{link}/{tag}"] = r
for link in ("upper", "fore"):
    print(f"\n{link}: min SF (sustained / transient) per region")
    print("| variant | " + " | ".join(REG.values()) + " | far-pose rotation (mrad) |"); print("|---|" + "---|" * (len(REG) + 1))
    for tag, lab in TAGS:
        r = out.get(f"{link}/{tag}")
        if r:
            print(f"| {lab} | " + " | ".join(f"{r[f'sustained_{k}']:.1f} / {r[f'transient_{k}']:.1f}" for k in REG) + f" | {r['sag_rot_mrad']:.2f} |")
(RESULTS / "materials").mkdir(parents=True, exist_ok=True); (RESULTS / "materials" / "region_study.json").write_text(json.dumps(out, indent=1))
