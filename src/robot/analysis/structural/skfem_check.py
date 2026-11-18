"""Independent solve of one load case with scikit-fem (P2 tets, same mesh, same orthotropic per-element material, same nodal loads) against CalculiX.

  python skfem_check.py --link upper --du 140 --df 150 [--case stall_down] [--h 9]
Compares the displacement of the interface nodes and the regional peak stresses."""
from __future__ import annotations

import argparse
import json
import time

import numpy as np
import scipy.sparse.linalg as spla

import fe
import link_model as LM
import run_fe as RF
from common import MAT, RESULTS, SCRATCH, INFILL_E_FRAC


def C_matrix(mat):
    Ex = Ey = mat["E_xy"]; Ez = mat["E_z"]; nu = mat["nu"]; nz = nu * Ez / Ex
    Gxy = Ex / (2 * (1 + nu)); Gxz = mat["G_xz"]
    S = np.zeros((6, 6))                                   # Voigt order xx,yy,zz,yz,xz,xy (engineering shear)
    S[0, 0] = 1 / Ex; S[1, 1] = 1 / Ey; S[2, 2] = 1 / Ez
    S[0, 1] = S[1, 0] = -nu / Ex; S[0, 2] = S[2, 0] = -nz / Ex; S[1, 2] = S[2, 1] = -nz / Ey
    S[3, 3] = 1 / Gxz; S[4, 4] = 1 / Gxz; S[5, 5] = 1 / Gxy
    return np.linalg.inv(S)


def solve_skfem(L: LM.LinkModel, f, mat):
    """P2 tets, element-wise scaled orthotropic stiffness, same nodal loads and 3-2-1 supports. Returns nodal displacements (in L's node numbering)
    and per-element von Mises of the shell material (max over quadrature points)."""
    from skfem import MeshTet, Basis, ElementVector, ElementTetP2, asm, BilinearForm
    from scipy.spatial import cKDTree
    import pyamg
    corner = np.unique(L.tet4); remap = -np.ones(len(L.nodes), int); remap[corner] = np.arange(len(corner))     # skfem wants corner nodes only
    mesh = MeshTet(np.ascontiguousarray(L.nodes[corner].T), np.ascontiguousarray(remap[L.tet4].T))
    basis = Basis(mesh, ElementVector(ElementTetP2()))
    C = C_matrix(mat); s_el = fe.scale_of(L.f); nq = basis.X.shape[1]

    def eps(u):
        g = u.grad                                             # g[i, j] = d u_i / d x_j
        return [g[0, 0], g[1, 1], g[2, 2], g[1, 2] + g[2, 1], g[0, 2] + g[2, 0], g[0, 1] + g[1, 0]]

    @BilinearForm
    def K(u, v, w):
        eu, ev = eps(u), eps(v); out = 0
        for i in range(6):
            for j in range(6):
                if C[i, j] != 0.0:
                    out = out + C[i, j] * eu[j] * ev[i]
        return out * w["s"]
    A = asm(K, basis, s=np.tile(s_el[:, None], (1, nq)))
    # dof <-> node map: P2 dofs live on vertices (nodal_dofs) and edge midpoints (edge_dofs)
    nd, ed = basis.nodal_dofs, basis.edge_dofs
    locs = np.vstack([mesh.p.T, mesh.p[:, mesh.edges].mean(axis=1).T]); idx = np.hstack([nd, ed]).T          # (ndof_nodes, 3)
    d, k = cKDTree(L.nodes).query(locs); assert d.max() < 1e-3, d.max()
    F = np.zeros(basis.N)
    for c in range(3):
        F[idx[:, c]] = f[k, c]
    fixes, _ = L.supports(); lt = cKDTree(locs)
    D = np.array([idx[lt.query(L.nodes[n])[1], dd - 1] for n, dd in fixes])
    free = np.setdiff1d(np.arange(basis.N), D)
    Af = A[free][:, free].tocsr()
    ml = pyamg.smoothed_aggregation_solver(Af, max_coarse=2000)
    x, info = spla.cg(Af, F[free], rtol=1e-10, maxiter=6000, M=ml.aspreconditioner())
    u = np.zeros(basis.N); u[free] = x
    Un = np.zeros((len(L.nodes), 3))
    for c in range(3):
        Un[k, c] = u[idx[:, c]]
    # stresses at quadrature points: sigma = s_e * C eps (Voigt), shell value = sigma / s_e for elements with shell fraction
    uu = basis.interpolate(u); e = np.array([x_ for x_ in eps(uu)])                 # (6, nel, nq)
    sig = np.einsum("ij,jen->ien", C, e)                                           # shell-material stress (strain-based, E_shell scale 1)
    sxx, syy, szz, syz, sxz, sxy = sig
    vm = np.sqrt(0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2) + 3 * (sxy ** 2 + sxz ** 2 + syz ** 2)).max(1)
    return Un, vm, int(info)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--link", default="upper"); ap.add_argument("--du", type=float, default=140); ap.add_argument("--df", type=float, default=150)
    ap.add_argument("--case", default="stall_down"); ap.add_argument("--h", type=float, default=9.0); ap.add_argument("--hs", type=float, default=5.0); ap.add_argument("--hh", type=float, default=2.5)
    a = ap.parse_args(); mat = MAT["PLA"]; ext = (a.du, a.df)
    L = LM.LinkModel(a.link, ext, h=a.h, h_surface=a.hs, hs=a.hh, tag="xcheck", spring=False)
    W = RF.wrench_cases(ext); f, dg = L.build_loads(W[a.case][a.link], mat)
    t = time.time(); res, info = L.solve([f], mat, "xcheck_ccx", threads=2, full_u=(0,)); tc = time.time() - t
    ids, U = res[0]["U"]; Uc = np.zeros((len(L.nodes), 3)); Uc[ids] = U
    t = time.time(); Us, vm_s, cginfo = solve_skfem(L, f, mat); ts = time.time() - t
    # compare displacement fields
    dif = np.linalg.norm(Uc - Us, axis=1); ref = np.linalg.norm(Uc, axis=1)
    out = dict(case=a.case, nodes=len(L.nodes), tets=len(L.tet10), ccx_s=round(tc, 1), skfem_s=round(ts, 1), cg_info=int(cginfo),
               max_disp_ccx=float(ref.max()), max_disp_skfem=float(np.linalg.norm(Us, axis=1).max()), max_rel_diff_disp=float(dif.max() / ref.max()),
               rms_rel_diff_disp=float(np.sqrt((dif ** 2).mean()) / np.sqrt((ref ** 2).mean())))
    st = res[0]["st"]; sel = np.ones(len(L.tet10), bool)
    out["vm_p999_ccx_MPa"] = float(np.percentile(st["vm"][L.f > 0.02], 99.9)); out["vm_p999_skfem_MPa"] = float(np.percentile(vm_s[L.f > 0.02], 99.9))
    out["vm_p99_ccx_MPa"] = float(np.percentile(st["vm"][L.f > 0.02], 99)); out["vm_p99_skfem_MPa"] = float(np.percentile(vm_s[L.f > 0.02], 99))
    (RESULTS / "fe").mkdir(parents=True, exist_ok=True); (RESULTS / "fe" / f"xcheck_{a.link}.json").write_text(json.dumps(out, indent=1)); print(json.dumps(out, indent=1))
