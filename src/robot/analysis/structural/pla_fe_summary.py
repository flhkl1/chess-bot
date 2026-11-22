"""Summary of the PLA FE runs with PLA masses (tag plam) against the old-mass PLA_TDS runs (tag mat): safety factors per link and region, creep-adjusted hot index at 30/38/45 C, bracket.
  python pla_fe_summary.py -> results/structural/materials/pla_fe_summary.json (printed table)"""
import json, sys
sys.argv = sys.argv[:1]
from common import RESULTS, MAT
import materials_study as MS
out = {}
for link in ("upper", "fore"):
    rows = {}
    for tag in ("mat", "plam"):
        d = json.loads((RESULTS / "fe" / f"{link}_e140_150_{tag}_PLA_TDS.json").read_text())
        stall = [n for n in d["cases"] if n.startswith("stall")]
        r = dict(transient=MS.min_sf(d, stall), sustained_short=MS.min_sf(d, MS.SUSTAINED), sustained_short_hot=MS.min_sf(d, MS.SUSTAINED, regions=MS.HOT_REGIONS))
        for T in (23, 30, 38, 45, 55):
            r[f"hot_index_{T}C"] = round(r["sustained_short_hot"][0] * MS.creep_fraction("PLA_TDS", T) / 0.35, 2)
        c = d["cases"]["static_far_spring"]
        r["far_rot_mrad"] = (c.get("distal_rel_rotation_mrad") or [None, None])[1]
        rows[tag] = {k: (round(v[0], 2), v[1]) if isinstance(v, tuple) else v for k, v in r.items()}
    out[link] = rows
b = {}
for tag, f in (("v2 (old masses)", "bracket_e140_150_v2.json"), ("octpin", "bracket_e140_150_octpin.json"), ("plam (PLA masses)", "bracket_e140_150_plam.json")):
    d = json.loads((RESULTS / "fe" / f).read_text())["cases"]; al = MAT["PLA"]; sus, tra = [], []
    for n, c in d.items():
        if n == "spring_design_100N": continue
        for rn, rg in c["regions"].items():
            sf = min(al["sy_xy"] / max(rg["p1_p999"], 1e-9), 1.0 / max(rg["layer_index_max"], 1e-9)); (sus if n.startswith(("operating", "static")) else tra).append((round(sf, 2), n, rn))
    b[tag] = dict(sustained=min(sus), transient=min(tra), hot_index_45C=round(min(sus)[0] * MS.creep_fraction("PLA_TDS", 45) / 0.35, 2), hot_index_38C=round(min(sus)[0] * MS.creep_fraction("PLA_TDS", 38) / 0.35, 2))
out["bracket"] = b
(RESULTS / "materials" / "pla_fe_summary.json").write_text(json.dumps(out, indent=1, default=float))
for k, v in out.items(): print(k, json.dumps(v, default=float))
