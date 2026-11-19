"""Spring-rate window check for the CREEYA 1.2 x 12 x 70 mm spring named in the kit (issue #104 / #32): rate 0.33-0.37 N/mm (wire formula) and a pull that
starts at 73.8 mm pin-centre distance (hooks bear on the pin faces, README) instead of the MuJoCo model's L0 = 70 mm at k = 0.302.
Reports, over the 128 grasp/carry poses of the 57 mm board (spring_signfix.squares), the shoulder_lift servo torque range, the smallest |tau|, the number
of poses with |tau| < 0.15 N.m (lash reversal risk), the peak spring force over lift -57..+60 deg, the far-corner torque, and the peak force at the
hard stop (lift -60 deg, where the spring is longest in the working range).  Then the effective free length (= pull start) that keeps k = 0.37 equivalent.
  python spring_window.py -> results/structural/spring_window.json"""
import json
import numpy as np
import cases as C, kin
from common import RESULTS
from loads import SPRING, State, evaluate, spring_for, urdf_for
from spring_signfix import squares, evaluate_variant

EXT = (140, 150)
c = C.Ctx(EXT); A = kin.Arm(urdf_for(EXT)); poses = squares(A); sp0 = spring_for(EXT)
rows = []
def run(k, L0, tag):
    r = evaluate_variant(c, poses, dict(sp0, k=k, L0=L0)); r.update(k=k, L0_pull_start=L0, tag=tag)
    hs = evaluate(c.m, c.d, State(q=dict(shoulder_lift=np.deg2rad(-60)), spring=True), dict(sp0, k=k, L0=L0))["spring_force_N"]; r["spring_N_at_-60deg"] = float(hs); rows.append(r)
    print(f"{tag:34s} k={k:.3f} L0={L0:5.1f}: tau [{r['tau_min']:+.2f},{r['tau_max']:+.2f}] min|tau|={r['min_abs']:.2f} n<0.15={r['n_small']:3d} pos/neg={r['n_pos']}/{r['n_neg']} peak {r['peak_spring_N']:.1f} N  @-60 {hs:.1f} N  far {r['far_corner_tau']:+.2f}", flush=True)
run(0.302, 70.0, "model (kit spec)")
for k in (0.30, 0.33, 0.37):
    run(k, 70.0, "hook centre-to-centre 70 (model)"); run(k, 73.8, "as bought: pull starts at 73.8")
for L0 in (76.0, 78.0, 80.0, 82.0, 85.0):
    run(0.37, L0, "k 0.37 + cord (longer L0)")
RESULTS.mkdir(parents=True, exist_ok=True); (RESULTS / "spring_window.json").write_text(json.dumps(rows, indent=1))
