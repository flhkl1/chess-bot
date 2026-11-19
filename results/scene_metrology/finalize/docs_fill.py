import json, sys
s=json.load(open("rep_final/summary.json")); D=s["dims"]; B=s["board"]; sg=s["sigma"]; bi=s["bias"]["held_out"]
names={"K":"king","Q":"queen","R":"rook","B":"bishop","N":"knight","P":"pawn"}
out=[]
out.append(f"**Bench**: {s['n_cases']} sim scenes (11 library sets x 7 board styles; two cameras rendered at 1280x720, estimated calibration +-0.5 deg / 1.5 mm, sensor noise 2.5/255, lighting varied, arm parked in its imaging pose). Errors are estimate minus truth, raw (no bias correction), the knight is scored as its envelope (body + head tip).\n")
out.append("| dimension | type | median abs err mm | 95th pct mm | bias mm | held-out median after bias correction | held-out 95th after correction |\n|---|---|---|---|---|---|---|")
for d in ("height","base_radius","max_radius","crown_radius"):
    for t in "KQRBNP":
        k=f"{d}/{t}"
        if k in D:
            b=bi[k]; out.append(f"| {d} | {names[t]} | {D[k]['median']:.2f} | {D[k]['p95']:.2f} | {D[k]['bias']:+.2f} | {b['corr_median']:.2f} | {b['corr_p95']:.2f} |")
out.append("")
out.append("| board quantity | n | median abs err mm | 95th pct mm |\n|---|---|---|---|")
for k,l in (("square_err","square size"),("thickness_err","thickness"),("border_err","border width"),("z_err","surface height"),("z_two_view_err","surface height, corners only (#35)"),("a1_err","a1 corner (frame error of the estimated calibration)")):
    out.append(f"| {l} | {B[k]['n']} | {B[k]['median']:.2f} | {B[k]['p95']:.2f} |")
out.append(f"\nBorder unknown on {B['border_missing']} scenes (frame the colour of the table / black on black).\n")
M=s["methods"]
out.append("| height error, median / 95th pct mm | A single view | B two views | joint silhouette fit |\n|---|---|---|---|")
for t in "KQRBNP":
    m=M[t]; out.append(f"| {names[t]} | {m['A_median']:.1f} / {m['A_p95']:.1f} | {m['B_median']:.1f} / {m['B_p95']:.1f} | {m['M_median']:.1f} / {m['M_p95']:.1f} |")
out.append(f"\n**Uncertainty calibration**: sigma_total(dim, type) = hypot(fit sigma, floor(dim, type)), floor = RMS error on a random half of the scenes; on the other half (20 random splits) {sg['test']['c1']*100:.0f} % of errors are inside 1 sigma (68 % ideal) and {sg['test']['c2']*100:.0f} % inside 2 sigma (95 % ideal); the 95th percentile of |z| is {sg['k95']:.2f}, so k = {round(sg['k95'],1)} sigma gives 95 % coverage.")
open("docs_tables.md","w").write("\n".join(out))
print("\n".join(out)[:3000])
