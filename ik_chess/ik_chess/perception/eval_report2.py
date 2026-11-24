import json, sys
rs = json.load(open(sys.argv[1]))
print("s    mw  planner hyp    kind      | bc0(mean)  declared  exact|decl (n,wrong) exact_all | views | path p50/p90 | total p50/p90")
for r in sorted(rs, key=lambda r: (r["kind"], r["cfg"]["s"], r["cfg"]["mw"], r["cfg"]["planner"], r["cfg"]["hyp"])):
    c = r["cfg"]; ex = "  n/a " if r["exact_declared"] is None else f"{100 * r['exact_declared']:5.1f}%"
    print(f"{c['s']:.1f} {c['mw']:.1f}   {c['planner']}     {c['hyp']:5s} {r['kind']:9s} | {r['mean_bc0']:.1e}   {100 * r['declared_frac']:4.0f}%   {ex} ({r['n_declared']:2d},{r['wrong_declared']}) {100 * r['exact_all']:5.1f}% | {r['median_views']:3.0f} | {r['path_p50']:5.1f}/{r['path_p90']:5.1f} | {r['total_p50']:5.1f}/{r['total_p90']:5.1f}")
