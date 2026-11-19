"""Closed-form IK vs Kin.solve: agreement and speed. python scripts/ik_bench.py [N]   (through dibs, CPU only, ~1 GB)
A: N targets from FK of random joint vectors (reachable by construction), seed = truth + noise.
B: N targets on the board volume (random xy over both halves, z 2-12 cm, tilt 0-45 deg, random jaw heading), seed = a fixed home-ish pose:
   reachable or not is decided by the numeric solver; reports success agreement."""
import sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import LO, HI
from ik_chess.ik_closed import solve_closed_form, solve_tolerant
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
from test_ik_closed import _kin

N = int(sys.argv[1]) if len(sys.argv) > 1 else 10000
kin, w = _kin()
rng = np.random.default_rng(1)
OKN = lambda r: r is not None and r[1] < 6e-4 and r[2] < 2.0 and abs(r[3]) < 0.07
tc = tn = 0.0
st = dict(n=0, cf_none=0, cf_ok=0, num_ok=0, both_ok=0, cf_ok_num_fail=0, cf_fail_num_ok=0, big_dq=0, max_pos=0.0, limv=0, branch_diff=0)
dqs = []
for _ in range(N):
    q = rng.uniform(LO, HI) * np.array([0.8, 0.9, 0.9, 0.9, 0.9])
    p, a, j = kin.tilt_yaw(q)
    if p[2] < 0.02:
        continue
    rad = p[:2] - kin.pan_xy; rad /= np.linalg.norm(rad)
    tilt = float(np.degrees(np.arctan2(a[0] * rad[0] + a[1] * rad[1], -a[2])))
    if abs(tilt) > 80:
        continue
    yaw = float(np.arctan2(j[1], j[0])); seed = q + rng.normal(0, 0.15, 5)
    t = time.perf_counter(); rc = solve_closed_form(kin, p, yaw, tilt, seed); tc += time.perf_counter() - t
    t = time.perf_counter(); rn = kin.solve(p, yaw, tilt, seed, iters=60); tn += time.perf_counter() - t
    st["n"] += 1
    st["cf_none"] += rc is None
    okc, okn = OKN(rc), OKN(rn)
    st["cf_ok"] += okc; st["num_ok"] += okn; st["both_ok"] += okc and okn
    st["cf_ok_num_fail"] += okc and not okn; st["cf_fail_num_ok"] += (not okc) and okn
    if rc is not None:
        st["max_pos"] = max(st["max_pos"], rc[1] * 1000)
        st["limv"] += bool(np.any(rc[0] < LO - 1e-9) or np.any(rc[0] > HI + 1e-9))
    if okc and okn:
        dq = np.abs(rc[0] - rn[0]); dqs.append(dq.max()); st["big_dq"] += dq.max() > 0.05
        st["branch_diff"] += np.sign(rc[0][2]) != np.sign(rn[0][2])
print("A reachable:", st)
print(f"  closed {tc / st['n'] * 1e6:.0f} us/solve   numeric(60 iters) {tn / st['n'] * 1e6:.0f} us/solve   speedup x{tn / tc:.0f}   max |dq| vs numeric p99 {np.percentile(dqs, 99):.4f} max {max(dqs):.4f} rad")
# B: board volume
st = dict(n=0, cf_ok=0, num_ok=0, agree=0, cf_ok_num_fail=0, cf_fail_num_ok=0, big_dq=0)
seed = np.array([0.0, 0.2, 0.6, 1.0, 0.0])
tc = tn = 0.0
its = []
for _ in range(N):
    xy = kin.pan_xy + rng.uniform([-0.3, 0.05], [0.3, 0.60]) * 1.0
    p = [xy[0], xy[1], rng.uniform(0.02, 0.12)]
    yaw, tilt = float(rng.uniform(-np.pi, np.pi)), float(rng.uniform(0, 45))
    t = time.perf_counter(); rc = solve_tolerant(kin, p, yaw, tilt, seed); tc += time.perf_counter() - t
    t = time.perf_counter(); rn = kin.solve(p, yaw, tilt, seed, iters=60); tn += time.perf_counter() - t
    its.append(getattr(kin, '_cf_iters', 0))
    okc, okn = OKN(rc), OKN(rn)
    st["n"] += 1; st["cf_ok"] += okc; st["num_ok"] += okn; st["agree"] += okc == okn
    st["cf_ok_num_fail"] += okc and not okn; st["cf_fail_num_ok"] += (not okc) and okn
    if okc and okn:
        st["big_dq"] += np.abs(rc[0] - rn[0]).max() > 0.05
print("B board volume:", st)
print(f"  B timing: closed {tc / N * 1e6:.0f} us/solve, numeric {tn / N * 1e6:.0f} us/solve, speedup x{tn / tc:.1f}; fixed-point iterations mean {np.mean(its):.1f} max {max(its)}")
