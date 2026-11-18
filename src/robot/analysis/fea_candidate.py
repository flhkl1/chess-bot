#!/usr/bin/env python3
"""FEA of arbitrary link STLs (the print kit's lengthened candidates): long axis = x, joint axis = the 64-67 mm direction, bending direction = the 24 mm thickness.

  python fea_candidate.py --stl A.stl B.stl ... --which upper fore ... --mat PLA --h 3 --out results/arm_57mm/fea_cand

Proximal end (x min) is fixed over a 15 mm slab; the distal slab (15 mm) takes the load: `op` = force across the link (12 N upper arm, 7 N forearm: distal mass x 9.81 x 3 g)
plus the peak joint torque as a couple (1.4 / 0.3 N.m); `stall` = the proximal servo stalls (2.94 N.m couple) with the distal slab fixed. Also reports the weakest
cross-section along the span (area, second moment about the joint axis) and the beam-theory stress and tip deflection at that section for comparison.
Voxel hex model, stiffness x0.7 for infill, PLA E=3000 MPa nu=0.35 yield 45 (in layer) / 25 (across layers); PETG 1900 / 40 / 22.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.append(str(Path.home() / ".local/opt/fea"))
import numpy as np  # noqa: E402
import pyamg  # noqa: E402
import scipy.sparse.linalg as spla  # noqa: E402
import trimesh  # noqa: E402
from skfem import Basis, BilinearForm, ElementHex1, ElementVector, MeshHex, asm  # noqa: E402
from skfem.helpers import ddot, sym_grad, trace  # noqa: E402

MAT = {"PLA": dict(E=3000.0, nu=0.35, y_xy=45.0, y_z=25.0), "PETG": dict(E=1900.0, nu=0.38, y_xy=40.0, y_z=22.0)}
KNOCK = 0.7
LOADS = {"upper": dict(F=12.0, M=1400.0), "fore": dict(F=7.0, M=300.0)}
SLAB = 15.0


def voxels(stl, h):
    m = trimesh.load(stl)
    if m.extents.max() < 1.0:
        m.apply_scale(1000.0)
    vox = m.voxelized(pitch=h).fill()
    idx = np.argwhere(vox.matrix); origin = vox.transform[:3, 3]
    corners = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    allc = (idx[:, None, :] + corners[None]).reshape(-1, 3)
    uniq, inv = np.unique(allc, axis=0, return_inverse=True)
    return uniq * h + origin, inv.reshape(-1, 8), m, vox, idx, origin


def sections(vox, idx, origin, h):
    """area and I about the joint axis (y) per x slab, from voxel centres (mm^2, mm^4); bending is about y with the arm loaded along z."""
    c = idx * h + origin + h / 2
    xs = np.round((c[:, 0] - c[:, 0].min()) / h).astype(int)
    out = []
    for k in range(xs.max() + 1):
        sel = xs == k
        if not sel.any():
            continue
        A = sel.sum() * h * h
        z = c[sel, 2]; zc = z.mean()
        out.append((float(c[sel, 0].mean()), A, float(((z - zc) ** 2).sum() * h * h * h + sel.sum() * h * h * h ** 2 / 12 * 1)))
    return np.array(out)


def solve_case(P, T, mat, case, which):
    mesh = MeshHex(P.T.astype(float), T.T.astype(int))
    basis = Basis(mesh, ElementVector(ElementHex1()))
    E = mat["E"] * KNOCK; nu = mat["nu"]; lam = E * nu / ((1 + nu) * (1 - 2 * nu)); mu = E / (2 * (1 + nu))

    @BilinearForm
    def K(u, v, w):
        return lam * trace(sym_grad(u)) * trace(sym_grad(v)) + 2 * mu * ddot(sym_grad(u), sym_grad(v))
    A = asm(K, basis).tocsr()
    x = mesh.p[0]; xmin, xmax = x.min(), x.max()
    prox = x < xmin + SLAB; dist = x > xmax - SLAB
    L = LOADS[which]
    f = np.zeros(basis.N)
    loaded, fixed = (dist, prox) if case == "op" else (prox, dist)
    yc = mesh.p[1][loaded].mean(); xc = mesh.p[0][loaded].mean(); zc = mesh.p[2][loaded].mean()
    if case == "op":
        f[basis.nodal_dofs[2][loaded]] += -L["F"] / loaded.sum()            # force across the link (thickness direction z)
    M = L["M"] + L["F"] * 15.0 if case == "op" else 2940.0
    # couple about y: tangential forces in the x-z plane
    rx = mesh.p[0][loaded] - xc; rz = mesh.p[2][loaded] - zc; r2 = (rx ** 2 + rz ** 2).sum()
    f[basis.nodal_dofs[0][loaded]] += M * rz / r2
    f[basis.nodal_dofs[2][loaded]] += -M * rx / r2
    D = np.concatenate([basis.nodal_dofs[c][fixed] for c in range(3)])
    free = np.setdiff1d(np.arange(basis.N), D)
    Af = A[free][:, free]
    ml = pyamg.smoothed_aggregation_solver(Af, max_coarse=500)
    xf, info = spla.cg(Af, f[free], rtol=1e-8, maxiter=3000, M=ml.aspreconditioner())
    u = np.zeros(basis.N); u[free] = xf
    gu = basis.interpolate(u).grad; eps = 0.5 * (gu + gu.transpose(1, 0, 2, 3)); tr = eps[0, 0] + eps[1, 1] + eps[2, 2]
    sig = 2 * mu * eps + lam * tr * np.eye(3)[:, :, None, None]
    vm = np.sqrt(0.5 * ((sig[0, 0] - sig[1, 1]) ** 2 + (sig[1, 1] - sig[2, 2]) ** 2 + (sig[2, 2] - sig[0, 0]) ** 2) + 3 * (sig[0, 1] ** 2 + sig[1, 2] ** 2 + sig[0, 2] ** 2)).mean(1)
    cen = mesh.p[:, mesh.t].mean(1)
    far = (cen[0] > xmin + 25) & (cen[0] < xmax - 25)
    U = u[basis.nodal_dofs]
    tip = float(np.abs(U[2][dist]).mean()) if case == "op" else float(np.abs(U[2][prox]).mean())
    return dict(vm_peak_away=float(vm[far].max()), vm_p99_away=float(np.percentile(vm[far], 99)), tip_defl_z_mm=tip, converged=int(info == 0)), (cen, vm, U, mesh.p)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stl", nargs="+", required=True); ap.add_argument("--which", nargs="+", required=True)
    ap.add_argument("--mat", nargs="+", default=["PLA"]); ap.add_argument("--h", type=float, default=3.0); ap.add_argument("--out", default="results/arm_57mm/fea_cand")
    a = ap.parse_args(); out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    R = []
    for stl, which in zip(a.stl, a.which):
        P, T, m, vox, idx, origin = voxels(stl, a.h)
        sec = sections(vox, idx, origin, a.h)
        # weakest span section: smallest I away from the 35 mm end zones
        mid = sec[(sec[:, 0] > sec[:, 0].min() + 35) & (sec[:, 0] < sec[:, 0].max() - 35)]
        w = mid[np.argmin(mid[:, 2])]
        for mat in a.mat:
            r = dict(stl=Path(stl).name, which=which, mat=mat, length_mm=float(m.extents.max()), volume_cm3=float(m.volume / 1000), weakest_section=dict(x_mm=float(w[0]), area_mm2=float(w[1]), I_mm4=float(w[2])))
            for case in ("op", "stall"):
                res, fld = solve_case(P, T, MAT[mat], case, which)
                M = LOADS[which]["M"] + LOADS[which]["F"] * 15 if case == "op" else 2940.0
                Fz = LOADS[which]["F"] if case == "op" else 0.0
                Lx = m.extents.max(); Mmax = M + Fz * Lx
                c = (m.extents[2]) / 2
                res["beam_sigma_at_weakest_MPa"] = float(Mmax * c / w[2])
                res["sf_yield_xy"] = MAT[mat]["y_xy"] / res["vm_peak_away"]
                res["sf_beam"] = MAT[mat]["y_xy"] / max(res["beam_sigma_at_weakest_MPa"], 1e-9)
                r[case] = res
                np.savez_compressed(out / f"field_{Path(stl).stem}_{mat}_{case}.npz", cen=fld[0].astype(np.float32), vm=fld[1].astype(np.float32), U=fld[2].astype(np.float32), nodes=fld[3].astype(np.float32))
            R.append(r)
            print(r["stl"], mat, "weakest A", round(w[1]), "I", round(w[2]), "op vM", round(r["op"]["vm_peak_away"], 2), "tip", round(r["op"]["tip_defl_z_mm"], 2), "beam sigma", round(r["op"]["beam_sigma_at_weakest_MPa"], 2), flush=True)
    (out / "fea_cand.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
