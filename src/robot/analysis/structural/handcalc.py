"""Hand (Euler-Bernoulli + Timoshenko) beam calculations for each printed link and each load case, with the FDM shell/infill section properties.

Beam axis = print x. Loads per case from loads.evaluate (print frame): proximal wrench (F_prox, T_prox about P_prox), distal wrench on the link
(F_dist, T_dist about P_dist) and the link's own weight/inertia (F_own, T_own), represented as a uniform line load plus an end load at the servo pocket
that reproduce F_own and T_own exactly.  Section forces by integrating from the proximal end:
  M_y(x) (motion plane, about print y), V_z(x), M_z(x) (lateral), V_y(x), N(x).
Shell stress  sigma = M c / Iy_eff   (Iy_eff = E-weighted second moment, shell E = 1), interlaminar shear tau_xz = 1.5 V / A_eff.
Deflection / rotation at the distal axis from  theta' = M/(E Iy_eff), plus shear.
"""
from __future__ import annotations

import json

import numpy as np

import sections as SEC
from common import MAT, STL_LONG, stl_path
import trimesh


def section_table(link, ext, step=5.0):
    return SEC.scan(link, ext, step)


def beam(link, ext, w, mat=MAT["PLA"], tab=None, nx=400):
    """w = evaluate()[link]. Returns dict of the section-force envelope, stress and tip deflection (all at the beam stations)."""
    tab = tab or section_table(link, ext)
    xs_t = np.array([p["x"] for p in tab]); Iy = np.array([p["Iy_eff"] for p in tab]); Iz = np.array([p["Iz_eff"] for p in tab]); Ae = np.array([p["A_eff"] for p in tab])
    ct = np.array([p["c_top"] for p in tab]); cb = np.array([p["c_bot"] for p in tab]); wid = np.array([p["width"] for p in tab])
    Pp = np.asarray(w["P_prox"], float); Pd = np.asarray(w["P_dist"], float); xP, xD = Pp[0], Pd[0]
    x = np.linspace(xP, xD, nx); dx = x[1] - x[0]
    F = np.asarray(w["F_prox"], float); T = np.asarray(w["T_prox"], float)
    Fo = np.asarray(w["F_own"], float).copy(); To = np.asarray(w["T_own_about_Pp"], float).copy()
    Fs = Ps = None
    if w.get("spring_F_print") is not None:
        Fs = np.asarray(w["spring_F_print"], float); Ps = np.asarray(w["spring_P_print"], float)
        Fo = Fo - Fs; To = To - np.cross(Ps - Pp, Fs)               # the spring is a point load at the lug, not part of the own-mass field
    Lb = xD - xP
    q = np.zeros(3); Q = np.zeros(3)
    # own load = uniform q over the span + an end load Q at the servo pocket reproducing F_own and T_own (about Pp; lever of x only)
    for comp, sgn, Mi in ((2, -1.0, To[1]), (1, +1.0, To[2])):
        Qc, qc = np.linalg.solve(np.array([[1.0, Lb], [Lb, Lb * Lb / 2]]), np.array([Fo[comp], sgn * Mi])); q[comp] = qc; Q[comp] = Qc
    q[0] = Fo[0] / Lb
    tab_x = np.array([p["x"] for p in tab]); zc_t = np.array([p["zc"] for p in tab])
    Cz = np.interp(x, tab_x, zc_t); Cy = 0.5 * 67.3 if link == "upper" else 0.5 * 64.5      # section centroid (z from the raster, y mid-width)
    My = np.zeros(nx); Mz = np.zeros(nx); Vz = np.zeros(nx); Vy = np.zeros(nx); N = np.zeros(nx)
    for k, xs in enumerate(x):
        C = np.array([xs, Cy, Cz[k]])
        Ft = F.copy(); Mt = T + np.cross(Pp - C, F)
        sl = xs - xP                                                  # uniform own load on [xP, xs]: force q*sl at its midpoint
        fu = q * sl; Ft += fu; Mt += np.cross(np.array([xP + sl / 2, Cy, Cz[k]]) - C, fu)
        if Ps is not None and Ps[0] <= xs:
            Ft += Fs; Mt += np.cross(Ps - C, Fs)
        if xs >= xD - 1e-9:
            Ft += Q; Mt += np.cross(np.array([xD, Cy, Cz[k]]) - C, Q)
        My[k] = -Mt[1]; Mz[k] = -Mt[2]; Vz[k] = -Ft[2]; Vy[k] = -Ft[1]; N[k] = -Ft[0]
    Iyx = np.interp(x, xs_t, Iy); Izx = np.interp(x, xs_t, Iz); Aex = np.interp(x, xs_t, Ae)
    ctx = np.interp(x, xs_t, ct); cbx = np.interp(x, xs_t, cb); wx = np.interp(x, xs_t, wid)
    sig_y = np.abs(My) * np.maximum(ctx, cbx) / Iyx
    sig_z = np.abs(Mz) * (wx / 2) / Izx
    sig_N = np.abs(N) / Aex
    tau = 1.5 * np.sqrt(Vz ** 2 + Vy ** 2) / Aex
    sig_tot = sig_y + sig_z + sig_N
    # rotation and deflection of the distal point relative to the proximal tangent (shell E as reference: E_eff = E_xy)
    E = mat["E_xy"]
    th = np.cumsum(My / (E * Iyx)) * dx; defl = np.cumsum(th) * dx
    resid = dict(M_close_y=float(My[-1]) )
    k = int(np.argmax(sig_tot))
    return dict(sigma_max=float(sig_tot[k]), x_at_max=float(x[k]), sigma_bend_y=float(sig_y.max()), sigma_bend_z=float(sig_z.max()), tau_max=float(tau.max()),
                My_max=float(np.abs(My).max()), Mz_max=float(np.abs(Mz).max()), tip_rot_mrad=float(1e3 * th[-1]), tip_defl_mm=float(defl[-1]),
                min_Iy=float(Iyx.min()), x_min_Iy=float(x[np.argmin(Iyx)]),
                _arr=dict(x=x, My=My, Mz=Mz, Vz=Vz, Vy=Vy, N=N, Iy=Iyx, Iz=Izx, Ae=Aex, dx=dx))


if __name__ == "__main__":
    import sys
    from run_fe import wrench_cases
    from common import parse_ext, ext_tag, ext_of
    ext = parse_ext(sys.argv[1]) if len(sys.argv) > 1 else 125.0
    W = wrench_cases(ext)
    out = {}
    for link in ("upper", "fore"):
        tab = section_table(link, ext_of(link, ext))
        for n, o in W.items():
            r = beam(link, ext_of(link, ext), o[link], tab=tab); r.pop('_arr'); out[f"{link}/{n}"] = r
            print(f"{link:5s} {n:28s} sigma {r['sigma_max']:.2f} MPa (y {r['sigma_bend_y']:.2f} z {r['sigma_bend_z']:.2f}) tau {r['tau_max']:.2f} My {r['My_max']:.0f} Mz {r['Mz_max']:.0f} tip {r['tip_defl_mm']:.3f} mm rot {r['tip_rot_mrad']:.2f} mrad")
    from common import RESULTS
    (RESULTS).mkdir(parents=True, exist_ok=True); (RESULTS / f"handcalc_ext{ext_tag(ext)}.json").write_text(json.dumps(out, indent=1))
