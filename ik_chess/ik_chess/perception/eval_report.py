"""Tables from a sim_eval grid JSON: exact-board rate AMONG DECLARED boards, declared rate, views and times, by (eta_fixed, eta_wrist, rho, kind, mitigation)."""
import json
import sys

rs = json.load(open(sys.argv[1]))
print("etaF etaW  rho  kind       mit | declared  exact|decl (n_decl, wrong) | views | path_s p50/p90 | total_s p50/p90")
for r in sorted(rs, key=lambda r: (r["cfg"]["eta_fixed"], r["kind"], r["mitigate"], r["cfg"]["rho"], r["cfg"]["eta_wrist"])):
    c = r["cfg"]
    ex = "  n/a " if r["exact_rate_declared"] is None else f"{100 * r['exact_rate_declared']:5.1f}%"
    print(f"{c['eta_fixed']:.2f} {c['eta_wrist']:.3f} {c['rho']:.1f}  {r['kind']:9s} {'yes' if r['mitigate'] else ' no'} | {100 * r['declared_frac']:5.0f}%   {ex} ({r['n_declared']:2d},{r['wrong_declared']}) | {r['median_views']:4.0f} | {r['path_s_p50']:5.1f}/{r['path_s_p90']:5.1f} | {r['total_s_p50']:5.1f}/{r['total_s_p90']:5.1f}")
