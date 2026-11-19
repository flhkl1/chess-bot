"""Claim A: can the base lift out of the capture frame?  Rigid base (+ frame) on the plate; vertical interface forces only (the walls carry the horizontal load).
Feet nodes (contact patches of the stock base at y = 0.2 mm) push up (>= 0); lip nodes (lip x top face overlap) push the base DOWN (>= 0).
Equilibrium of base weight + arm wrench x SF.  Two lip-force distributions:
  LP   : minimum total lip force (the most favourable distribution, concentrated at the farthest lip point: a lower bound)
  RIGID: base tilts as a rigid body about its tipping line, lip nodes engaged in proportion to their distance (equal lip stiffness, gap ignored): the usual realistic spread.
Output: results/antitip_redteam2/frame_loads.json
"""
import json, sys, time
import numpy as np
from scipy.optimize import linprog
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent))
from rt2_common import *

t0 = time.time()
geo = base_geometry()
feet_n = grid_nodes(geo["feet"], 2.0)
lip_poly = geo["lip"].intersection(geo["top"])
lip_n = grid_nodes(lip_poly, 1.0)
print("feet nodes", len(feet_n), "feet area", round(geo["feet"].area), "| lip nodes", len(lip_n), "lip contact area (overlap with the flat top y=17.5)", round(lip_poly.area, 1), "mm2 (lip polygon", round(geo["lip"].area, 1), ")")
sets = load_sets()
Wb = BASE_KG * G
rb = np.array([0.0, 20.0, 27.5])          # base weight at the footprint centre (x, y, z): small anyway


def rhs(F, M, SF):
    """equilibrium right-hand side for the vertical interface forces: [sum Ry, sum z Ry, sum x Ry] (N, N.mm).  F, M (n,3) in STL axes about O_S."""
    F = SF * F; M = SF * M
    r = O_S[None, :]
    Mo = M + np.cross(r, F)                                  # moment of the arm wrench about the origin
    Fy = F[:, 1] - Wb
    Mo = Mo + np.cross(rb, [0, -Wb, 0])[None, :]
    # reactions R_i (up) at (x_i, 0, z_i): sum R = -Fy ; moment: (-z_i R_i, 0, x_i R_i) sums must cancel Mo_x and Mo_z
    return np.stack([-Fy, Mo[:, 0], -Mo[:, 2]], axis=1)       # sum R, sum z R = Mo_x, sum x R = -Mo_z


nodes = np.vstack([feet_n, lip_n]); nF, nL = len(feet_n), len(lip_n)
A_eq = np.vstack([np.ones(len(nodes)), nodes[:, 1], nodes[:, 0]])
A_eq[:, nF:] *= -1                                             # lip force L >= 0 acts down: R = -L
c = np.concatenate([np.zeros(nF), np.ones(nL)])


def lp(b, objective="total"):
    r = linprog(c, A_eq=A_eq, b_eq=b, bounds=(0, None), method="highs")
    return (r.fun, r.x) if r.status == 0 else (np.inf, None)


def rigid(b):
    """base rigid, tipping about the support-polygon edge it rotates about: solve with feet as compression-only springs and lips as tension-only springs
    (equal unit stiffness per node area, contact at start, gap neglected); small-rotation plane w(x, z) = w0 + a z + c x.  Newton on the 3 unknowns."""
    kf = 1.0 / 2.0 ** 2 * 2.0 ** 2; kl = 1.0
    X = np.stack([np.ones(len(nodes)), nodes[:, 1], nodes[:, 0]], axis=1)
    p = np.zeros(3)
    wts = np.concatenate([np.full(nF, 4.0), np.full(nL, 1.0)])      # node area (mm2): feet 2x2 mm, lip 1x1 mm
    kk = np.concatenate([np.full(nF, 1e3), np.full(nL, 1e3 * 0.15)]) * wts   # lip spring a bit softer than foot compression
    # tension-only lip (w < 0 = base moves up -> lip pushes down), compression-only foot (w > 0 = base moves down)
    def forces(p):
        w = X @ p
        R = np.where(np.arange(len(nodes)) < nF, np.maximum(w, 0.0), np.minimum(w, 0.0)) * kk   # +: up on the base from feet; - (down) from lips
        return R, w
    for it in range(200):
        R, w = forces(p)
        res = A_eq @ R * np.array([1, 1, 1]) * 0
        # direct residual with the signed reaction convention R (up positive): sum R, sum z R, sum x R
        res = np.array([R.sum(), (nodes[:, 1] * R).sum(), (nodes[:, 0] * R).sum()]) - b
        if np.abs(res).max() < 1e-6 * (1 + np.abs(b).max()): break
        act = np.where(np.arange(len(nodes)) < nF, w > 0, w < 0)
        Jm = (X[act] * kk[act][:, None]).T @ X[act] if act.any() else np.eye(3) * 1e-9
        # Jacobian of [sum R, sum zR, sum xR] wrt p
        Xs = np.stack([np.ones(act.sum()), nodes[act, 1], nodes[act, 0]], axis=1)
        J = (Xs * kk[act][:, None]).T @ Xs
        p = p - np.linalg.lstsq(J + 1e-9 * np.eye(3), res, rcond=None)[0]
    R, w = forces(p)
    L = -np.minimum(R[nF:], 0.0) if True else None
    return L, nodes[nF:]


def shear_bolt(F, M, SF):
    """max shear force on one lug bolt (N, no base-plate friction credit): F_h/4 + torque Mz about the pan axis shared by the 4 bolts (stiffness-equal) """
    d = BOLTS - np.array([0.0, 45.2]); r2 = (d ** 2).sum()
    Fh = SF * F[:, [0, 2]]; Mz = SF * M[:, 1]            # STL axes: horizontal = (x_s, z_s); vertical axis is y_s -> index 1
    best = 0.0
    for dx, dz in d:
        v = Fh / 4.0 + Mz[:, None] * np.stack([dz, -dx]) / r2
        best = max(best, float(np.hypot(v[:, 0], v[:, 1]).max()))
    return best


def analyse(name, F, M, SF, n_top=1500):
    d_SF = SF
    b = rhs(F, M, SF)
    # proxy for the needed lip force: horizontal moment about the footprint (large) -> take top by |M_xz| / pull
    prox = np.hypot(b[:, 1] - 27.5 * b[:, 0], b[:, 2])
    idx = np.argsort(-prox)[:n_top]
    # plus a spread over azimuth
    ang = np.arctan2(b[:, 2] - 0 * b[:, 0], b[:, 1] - 27.5 * b[:, 0]); bins = np.digitize(ang, np.linspace(-np.pi, np.pi, 37))
    extra = [np.where(bins == k)[0][np.argsort(-prox[bins == k])[:40]] for k in range(1, 38) if (bins == k).any()]
    idx = np.unique(np.concatenate([idx] + extra))
    tot = np.zeros(len(idx)); infeas = 0; zc = np.zeros(len(idx)); lipx = np.zeros(len(idx))
    rig_tot = np.zeros(len(idx)); rig_peak = np.zeros(len(idx)); side_lp = np.zeros(len(idx)); side_rig = np.zeros(len(idx)); bolt_lp = np.zeros(len(idx)); bolt_rig = np.zeros(len(idx))
    zr, zf = BOLTS[0][1], BOLTS[2][1]
    for j, i in enumerate(idx):
        f, x = lp(b[i])
        if x is None: tot[j] = np.inf; infeas += 1; continue
        tot[j] = f
        L = x[nF:]
        zc[j] = (L * lip_n[:, 1]).sum() / max(L.sum(), 1e-9)
        Lr, _ = rigid(b[i])
        def share(Lv):
            sh = {}
            for sgn in (-1, 1):
                m_ = np.sign(lip_n[:, 0]) == sgn
                sh[sgn] = Lv[m_].sum()
            # per bolt: beam share between the rear (z=-26) and front (z=76) lug of the same side
            bl = []
            for sgn in (-1, 1):
                m_ = np.sign(lip_n[:, 0]) == sgn
                wr = np.clip((zf - lip_n[m_, 1]) / (zf - zr), 0, 1)
                bl += [(Lv[m_] * wr).sum(), (Lv[m_] * (1 - wr)).sum()]
            return max(sh.values()), max(bl)
        side_lp[j], bolt_lp[j] = share(x[nF:]); side_rig[j], bolt_rig[j] = share(Lr)
        rig_tot[j] = Lr.sum(); rig_peak[j] = Lr.max() if len(Lr) else 0
    k = np.argmax(np.where(np.isfinite(tot), tot, -1))
    fin = tot[np.isfinite(tot)]
    return dict(n_samples=int(len(b)), n_lp=int(len(idx)), infeasible_lp=int(infeas), lip_total_LP_max_N=float(fin.max()) if len(fin) else None,
                lip_total_rigid_max_N=float(rig_tot.max()), lip_peak_node_rigid_N=float(rig_peak.max()),
                p99_total_LP_N=float(np.percentile(fin, 99)) if len(fin) else None, worst_b=b[idx[k]].tolist(), worst_lip_cz=float(zc[k]), one_lip_max_LP_N=float(side_lp.max()), one_lip_max_rigid_N=float(side_rig.max()), bolt_pull_max_LP_N=float(bolt_lp.max()), bolt_pull_max_rigid_N=float(bolt_rig.max()), shear=shear_bolt(F, M, d_SF)), idx, tot, rig_tot


res = {}
for env_name, ws in (("working set", True), ("envelope", False)):
    res[env_name] = {}
    for nm, d in sets.items():
        if ws is False and d["ws"] is None and nm not in ("e7-e5 trace", "AlphaZero trace", "rest pose + 30 N pushes"): pass
        F, M = sub(d, ws)
        if env_name == "envelope" and d["ws"] is None: continue
        r, *_ = analyse(nm, F, M, d["SF"])
        res[env_name][nm] = r
        print(f"{env_name:11s} | {nm:26s} SF {d['SF']}: total LP {r['lip_total_LP_max_N']:.0f} rigid {r['lip_total_rigid_max_N']:.0f} N | one lip LP {r['one_lip_max_LP_N']:.0f} rigid {r['one_lip_max_rigid_N']:.0f} | bolt pull LP {r['bolt_pull_max_LP_N']:.0f} rigid {r['bolt_pull_max_rigid_N']:.0f} N | shear/bolt {r['shear']:.0f} N | infeas {r['infeasible_lp']}   ({time.time()-t0:.0f}s)", flush=True)
json.dump(dict(feet_nodes=int(nF), lip_nodes=int(nL), lip_area_mm2=lip_poly.area, lip_polygon_area_mm2=geo["lip"].area, results=res), open(RES / "frame_loads.json", "w"), indent=1)
