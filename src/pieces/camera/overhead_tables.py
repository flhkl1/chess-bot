"""Markdown / CSV tables from overhead_validation.json. python overhead_tables.py VALIDATION.json OUT.csv > table.md"""
import csv
import json
import sys

R = json.load(open(sys.argv[1]))
rows = []
for r in R:
    c, m = r["checks"], r["metrics"]
    a = c["arm"] if isinstance(c["arm"], dict) else {}
    io = c.get("imaging_occlusion") or {}
    rows.append(dict(arm=r["arm"], square_mm=r["square_mm"], border_mm=r["border_mm"], base_dist_mm=r["base_dist_mm"], eye_x=r["eye_mm"][0], eye_y=r["eye_mm"][1], eye_z=r["eye_mm"][2],
                     tilt_deg=r["tilt_deg"], elev_centre_deg=r["elev_board_centre_deg"], offset_deg=r["azimuth_offset_deg"], dolly=r["dolly_factor"],
                     whole_board_in_frame=c["whole_board_in_frame"], tops_in_frame=c["tops_in_frame"], px_min=m["px_min"], px_ok=c["px_ok"], frac_in_band=m["frac_in_band"],
                     frac_over60=m["frac_over60"], elev_min=m["elev_min"], elev_max=m["elev_max"], lens_to_keepout=a.get("lens_to_keepout_mm"), pole=a.get("pole_mm"),
                     setback=a.get("setback_mm"), hidden_squares=io.get("hidden_squares"), height_ok=c["height_ok"], n_tradeoffs=len(r["tradeoffs"])))
with open(sys.argv[2], "w", newline="") as fh:
    w = csv.DictWriter(fh, list(rows[0])); w.writeheader(); w.writerows(rows)
print("| arm | square | border | lens (x, y, z) mm | tilt | elev / offset (deg) | px/sq min | squares in 45-60 deg | hidden by imaging-pose arm | lens to arm volume | stand setback | trade-offs |")
print("|---|---|---|---|---|---|---|---|---|---|---|---|")
for r in rows:
    print(f"| {r['arm']} | {r['square_mm']:g} | {r['border_mm']:g} | ({r['eye_x']:.0f}, {r['eye_y']:.0f}, {r['eye_z']:.0f}) | {r['tilt_deg']:.0f} | {r['elev_centre_deg']:.0f} / {r['offset_deg']:.0f} | {r['px_min']:.0f} | {100 * r['frac_in_band']:.0f}% | {r['hidden_squares']} | {r['lens_to_keepout']:.0f} | {r['setback']} | {r['n_tradeoffs']} |")
