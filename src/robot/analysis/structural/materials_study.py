"""Print-material study for the long links (issue #32): aggregate the per-material CalculiX runs (run_fe.py --mat X_TDS --tag mat)
into one table: stiffness (TCP sag), safety factors (sustained / transient), heat margin at the servo pockets, creep.

  python materials_study.py            -> results/structural/materials/materials_table.json, materials_table.md

Inputs: results/structural/fe/{fore,upper}_e140_150_mat_<MAT>.json (same load cases, same honest FDM shell/infill model as the PLA study;
only the material constants change, taken from the Bambu Lab technical data sheets: see MATERIALS.md for the table and the sources).

Models that are NOT FE (stated, labelled "estimate" in the table):
  * TCP sag: the doc's hand-beam sag (3.29 mm at the worst of 128 grasp poses, E_xy = 3200 MPa reference) scales with 1/E_xy of the material;
    the FE distal rotation of the two links gives the cross-check (it includes the anisotropy, E_z and G_xz).
  * Heat: stress-free HDT limits are compared with the pocket-wall temperature scenarios (45 / 55 / 65 C; the real value is a test in the plan).
    Service limit for a sustained structural wall = HDT at 1.8 MPa - 10 K. (HDT 1.8 MPa is the conservative load; the plate stresses are 1-4 MPa.)
  * Creep: the long-term (1 year) sustained allowable is a fraction f of the short-term strength. PLA anchor points from docs/STRUCTURAL_VERIFICATION.md
    section 6: f = 0.35 at 23 C, 0.20 at 45 C (= Tg - 15 K).  Other materials use the same shape in (T - 23) / (Tg - 15 - 23); beyond that the
    fraction falls linearly to 0.10 at Tg.  Semi-crystalline CF nylons keep their crystalline skeleton above Tg, so their floor is 0.20, but
    their modulus falls (E retention below).  Tg of ABS / ASA is not on the Bambu sheets ("N/A"): taken as HDT(0.45 MPa) + 15 K, an estimate.
"""
from __future__ import annotations

import json
from pathlib import Path

from common import MAT, RESULTS

ORDER = ["PLA_TDS", "PETG_TDS", "ABS_TDS", "ASA_TDS", "PETGCF_TDS", "PAHTCF_TDS", "PA6CF_TDS"]
LABEL = {"PLA_TDS": "PLA", "PETG_TDS": "PETG", "ABS_TDS": "ABS", "ASA_TDS": "ASA", "PETGCF_TDS": "PETG-CF", "PAHTCF_TDS": "PAHT-CF", "PA6CF_TDS": "PA6-CF"}
# Bambu TDS: Tg (DSC), HDT 1.8 / 0.45 MPa (ISO 75); ABS / ASA Tg is "N/A" on the sheet
THERM = {"PLA_TDS": dict(tg=60, hdt18=54, hdt045=57), "PETG_TDS": dict(tg=68, hdt18=65, hdt045=69), "ABS_TDS": dict(tg=102, hdt18=84, hdt045=87),
         "ASA_TDS": dict(tg=115, hdt18=92, hdt045=100), "PETGCF_TDS": dict(tg=68, hdt18=68, hdt045=74), "PAHTCF_TDS": dict(tg=70, hdt18=170, hdt045=194),
         "PA6CF_TDS": dict(tg=68, hdt18=164, hdt045=186)}
SEMICRYST = {"PAHTCF_TDS", "PA6CF_TDS"}
SUSTAINED = ("static_far_spring", "static_horiz_spring", "static_scanworst_spring", "static_scanworst_fore_spring")
HOT_REGIONS = ("pocket_end", "horn_end")       # touch the servo
POCKET_T = (45, 55, 65)                        # pocket-wall temperature scenarios, C
SAG_PLA_REF_MM, E_REF = 3.29, MAT["PLA"]["E_xy"]   # docs/STRUCTURAL_VERIFICATION.md: hand-beam link compliance, worst of 128 poses, E_xy = 3200


def creep_fraction(mid: str, T: float) -> float:
    tg = THERM[mid]["tg"]; t_ref = tg - 15.0
    if T <= 23:
        return 0.35
    if T <= t_ref:
        return 0.35 - 0.15 * (T - 23) / (t_ref - 23)
    floor = 0.20 if mid in SEMICRYST else 0.10
    return max(floor, 0.20 - (0.20 - 0.10) * (T - t_ref) / 15.0) if mid not in SEMICRYST else 0.20


def e_retention(mid: str, T: float) -> float:
    """Modulus retention at T (estimate): amorphous polymers lose stiffness steeply above Tg - 15 K, semi-crystalline ones keep about 60% above Tg."""
    tg = THERM[mid]["tg"]
    if T <= tg - 30:
        return 1.0
    if T >= tg:
        return 0.6 if mid in SEMICRYST else 0.15
    x = (T - (tg - 30)) / 30.0
    return 1.0 - (1.0 - (0.6 if mid in SEMICRYST else 0.15)) * x * x


def load(link, mid):
    p = RESULTS / "fe" / f"{link}_e140_150_mat_{mid}.json"
    return json.loads(p.read_text()) if p.exists() else None


def min_sf(d, cases, regions=None, keys=("sf_inplane_p1", "sf_layer")):
    best = (1e9, None)
    for n in cases:
        if n not in d["cases"]:
            continue
        for rn, rg in d["cases"][n]["regions"].items():
            if regions is not None and rn not in regions:
                continue
            for k in keys:
                if rg[k] < best[0]:
                    best = (rg[k], f"{n}/{rn}/{k.replace('sf_', '')}")
    return best


def main():
    out = {}
    base = {l: load(l, "PLA_TDS") for l in ("fore", "upper")}
    doc_pla = {l: json.loads((RESULTS / "fe" / f"{l}_e140_150_v24_PLA.json").read_text()) for l in ("fore", "upper")}
    for mid in ORDER:
        m = MAT[mid]; th = THERM[mid]; row = dict(label=LABEL[mid], E_xy=m["E_xy"], E_z=m["E_z"], sy_xy=m["sy_xy"], sy_z=m["sy_z_nom"], **th, rho=m["rho"] * 1e9)
        row["sag_beam_mm"] = round(SAG_PLA_REF_MM * E_REF / m["E_xy"], 2)
        for l in ("fore", "upper"):
            d = load(l, mid)
            if d is None:
                continue
            stall = [n for n in d["cases"] if n.startswith("stall")]
            allc = list(d["cases"])
            row[f"{l}_transient_cold"] = min_sf(d, stall)
            row[f"{l}_sustained_cold_short"] = min_sf(d, SUSTAINED)
            # sustained with creep: allowable x creep fraction (strengths are short term; f anchors at PLA's 0.35 = 15.7 / 45 MPa)
            row[f"{l}_sustained_creep_rails_23C"] = (min_sf(d, SUSTAINED, regions=("rails", "transition"))[0] * creep_fraction(mid, 30) / 0.35, "")
            for T in POCKET_T:
                f = creep_fraction(mid, T)
                row[f"{l}_sustained_hot_{T}C"] = (min_sf(d, SUSTAINED, regions=HOT_REGIONS)[0] * f / 0.35, "")      # target 3: the doc's SF 3 on short-term strength IS the creep margin at 23 C (1/0.35 = 2.9), so the hot index rescales by f(T)/0.35
            # FE rotation ratio at the far static case (cross-check of the sag scaling)
            c = d["cases"]["static_far_spring"]; c0 = doc_pla[l]["cases"]["static_far_spring"]
            if c.get("distal_rel_rotation_mrad") and c0.get("distal_rel_rotation_mrad"):
                row[f"{l}_rot_ratio_vs_docPLA"] = round(abs(c["distal_rel_rotation_mrad"][1]) / abs(c0["distal_rel_rotation_mrad"][1]), 3)
        # shoulder bracket (holds the continuously loaded shoulder_lift servo; no per-material FE: PLA stresses rescaled by the allowables, estimate)
        b = json.loads((RESULTS / "fe" / "bracket_e140_150_v2.json").read_text())["cases"]; ratio_z = m["sy_z_nom"] / MAT["PLA"]["sy_z_nom"]
        sus, tra = [], []
        for n, c in b.items():
            if n == "spring_design_100N":      # 100 N overload design load: fails for every material (PLA layer SF 0.8); the spring is kept below 45 N instead
                continue
            for rn, rg in c["regions"].items():
                sf = min(m["sy_xy"] / max(rg["p1_p999"], 1e-9), ratio_z / max(rg["layer_index_max"], 1e-9))
                (sus if n.startswith("operating") or n.startswith("static") else tra).append((sf, n, rn))
        row["bracket_sustained_sf"] = min(sus) if sus else None; row["bracket_transient_sf"] = min(tra) if tra else None
        row["bracket_sustained_hot_55C"] = (min(sus)[0] * creep_fraction(mid, 55) / 0.35 if sus else None, "")
        row["service_limit_C"] = th["hdt18"] - 10
        row["hdt_margin_55C_K"] = th["hdt18"] - 55
        row["E_retention_55C"] = round(e_retention(mid, 55), 2)
        out[mid] = row
    d = RESULTS / "materials"; d.mkdir(parents=True, exist_ok=True)
    (d / "materials_table.json").write_text(json.dumps(out, indent=1, default=float))
    print(f"{'mat':8s} {'E_xy':>5s} {'sag':>5s} | fore: trans sust23 hot55 rotR | upper: trans sust23 hot55 rotR | limit hdt-55")
    for mid, r in out.items():
        def g(k):
            v = r.get(k); return v[0] if isinstance(v, tuple) or isinstance(v, list) else v
        print(f"{r['label']:8s} {r['E_xy']:5.0f} {r['sag_beam_mm']:5.2f} | " + " ".join(f"{g(l + k):6.1f}" if g(l + k) is not None else "   n/a" for l in ("fore", "upper") for k in ("_transient_cold", "_sustained_creep_rails_23C", "_sustained_hot_55C")) + f" | rot {r.get('fore_rot_ratio_vs_docPLA')} {r.get('upper_rot_ratio_vs_docPLA')} | {r['service_limit_C']} {r['hdt_margin_55C_K']}")


if __name__ == "__main__":
    main()
