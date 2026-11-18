#!/usr/bin/env python3
"""Linear-elastic FEA of the printed SO-101 link plates (gmsh tetrahedral mesh from the STL + scikit-fem, quadratic tets).

  PYTHONPATH=$HOME/.local/opt/fea python fea_links.py --stock <so101/assets> --ext 125 --out results/arm_57mm
  (tools installed with: uv pip install --python <venv python> --target ~/.local/opt/fea --link-mode copy gmsh scikit-fem meshio pyamg)

Geometry: the stock full-resolution plate (upper_arm_so101_v1.stl / under_arm_so101_v1.stl, mm) cut at its constant-section middle and
stretched by `ext` mm (same operation as the MJCF meshes), so the proximal/distal joint axes are known in the mesh frame:
  upper arm: shoulder_lift axis (x=+65.1, y=12), elbow axis (x=-47.5-ext, y=40)   [joint axes along z]
  forearm  : elbow axis (x=+64.85, y=-32),       wrist axis  (x=-70.05-ext, y=-37.2)
Joint interfaces are modelled as a disc of radius RH around the axis (the horn / servo-ear screw pattern): the proximal disc is fixed, loads are
applied on the distal disc. Load cases (in the motion plane, worst direction = across the link):
  op    operating: distal mass x 9.81 x 3 g (acceleration allowance) as a force across the link + the measured peak joint torque as a couple
  stall fault: the proximal servo stalls (12 V: 2.94 N.m) against an obstacle at the distal end: couple at the proximal disc, distal disc fixed
Materials (print kit: PLA, 4 walls, 20% gyroid; solid model with knockdowns): PLA E=3000 MPa, nu=0.35, yield 45 MPa in layer (XY), 25 MPa across layers (Z);
PETG E=1900 MPa, yield 40 / 22 MPa; stiffness x0.7 for infill. Von Mises is compared with the XY yield, and the stress component normal to the
layers (sigma_zz in print orientation = mesh y here, the 24 mm thickness: plates are printed flat) with the Z strength.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.append(str(Path.home() / ".local/opt/fea"))
import gmsh  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from skfem import Basis, ElementVector, asm, BilinearForm  # noqa: E402
from skfem.helpers import ddot, sym_grad, trace, eye  # noqa: E402

MAT = {"PLA": dict(E=3000.0, nu=0.35, y_xy=45.0, y_z=25.0), "PETG": dict(E=1900.0, nu=0.38, y_xy=40.0, y_z=22.0)}
KNOCK = 0.7
CUT = {"upper": 15.0, "fore": 11.0}
AXES = {"upper": ((65.085, 12.0), (-47.5, 40.0)), "fore": ((64.85, -32.0), (-70.05, -37.2))}   # (proximal, distal)
RH = 12.0


def plate_mesh(stock_dir: Path, which: str, ext: float, h: float, out: Path):
    """Voxel hex mesh (pitch h mm) of the stretched plate. (gmsh tet meshing of the 26-40k-triangle STL took > 5 min per plate, so the study
    uses voxels; gmsh is installed for the lp-mesh route.) Returns node coordinates, hex connectivity, (extents, volume)."""
    name = "upper_arm_so101_v1.stl" if which == "upper" else "under_arm_so101_v1.stl"
    m = trimesh.load(stock_dir / name); m.apply_scale(1000)
    v = m.vertices.copy(); v[v[:, 0] < CUT[which], 0] -= ext; m.vertices = v
    m.export(out / f"{which}_ext{int(ext)}.stl")
    vox = m.voxelized(pitch=h).fill()
    idx = np.argwhere(vox.matrix)                              # (n,3) voxel indices
    origin = vox.transform[:3, 3]
    corners = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    allc = (idx[:, None, :] + corners[None]).reshape(-1, 3)
    uniq, inv = np.unique(allc, axis=0, return_inverse=True)
    P = uniq * h + origin - 0.0
    T = inv.reshape(-1, 8)
    return P, T, (m.extents.round(1).tolist(), float(m.volume))


def run_case(P, T, mat, which, ext, case, loads):
    from skfem import MeshHex, ElementHex1
    import scipy.sparse.linalg as spla, pyamg
    mesh = MeshHex(P.T.astype(float), T.T.astype(int))
    basis = Basis(mesh, ElementVector(ElementHex1()))
    E = mat["E"] * KNOCK; nu = mat["nu"]; lam = E * nu / ((1 + nu) * (1 - 2 * nu)); mu = E / (2 * (1 + nu))

    @BilinearForm
    def K(u, v, w):
        return lam * trace(sym_grad(u)) * trace(sym_grad(v)) + 2 * mu * ddot(sym_grad(u), sym_grad(v))
    A = asm(K, basis).tocsr()
    prox, dist = AXES[which]
    dist = (dist[0] - ext, dist[1])
    nodes = mesh.p                                         # (3, nn)
    rp = np.hypot(nodes[0] - prox[0], nodes[1] - prox[1]) < RH
    rd = np.hypot(nodes[0] - dist[0], nodes[1] - dist[1]) < RH
    # the distal axis lies beyond the plate end (forearm) or off the plate in y (upper arm): the next servo / holder bolts to the end of the plate,
    # so the distal interface is the last slab of the plate (8 mm forearm, 20 mm upper arm, where the elbow servo sits)
    xmin = nodes[0].min(); slab = 8.0 if which == "fore" else 20.0
    rd = nodes[0] < xmin + slab
    dist = (xmin + slab / 2, dist[1]); loads = dict(loads); loads["M"] = loads["M"] + loads["F"] * (16.0 if which == "fore" else 15.0)
    nn = nodes.shape[1]
    dof = lambda comp, mask: basis.nodal_dofs[comp][mask]
    f = np.zeros(basis.N)
    loaded, fixed, centre = (rd, rp, dist) if case == "op" else (rp, rd, prox)
    if case == "op" and loads["F"]:
        f[dof(1, loaded)] += -loads["F"] / max(loaded.sum(), 1)
    if loads["M"]:
        rx = nodes[0, loaded] - centre[0]; ry = nodes[1, loaded] - centre[1]
        r2 = (rx ** 2 + ry ** 2).sum() + 1e-12
        f[dof(0, loaded)] += loads["M"] * (-ry) / r2
        f[dof(1, loaded)] += loads["M"] * (rx) / r2
    D = np.concatenate([basis.nodal_dofs[c][fixed] for c in range(3)])
    free = np.setdiff1d(np.arange(basis.N), D)
    Af = A[free][:, free]; bf = f[free]
    ml = pyamg.smoothed_aggregation_solver(Af, max_coarse=500)
    M_ = ml.aspreconditioner()
    xf, info = spla.cg(Af, bf, rtol=1e-8, maxiter=2000, M=M_)
    u = np.zeros(basis.N); u[free] = xf
    return mesh, basis, u, (prox, dist, rp, rd, None)


def stresses(basis, u, mat, rp, rd, dof_xyz):
    E = mat["E"] * KNOCK; nu = mat["nu"]; lam = E * nu / ((1 + nu) * (1 - 2 * nu)); mu = E / (2 * (1 + nu))
    gu = basis.interpolate(u).grad                       # (3,3,nel,nq)
    eps = 0.5 * (gu + gu.transpose(1, 0, 2, 3))
    tr = eps[0, 0] + eps[1, 1] + eps[2, 2]
    sig = 2 * mu * eps + lam * tr * np.eye(3)[:, :, None, None]
    vm = np.sqrt(0.5 * ((sig[0, 0] - sig[1, 1]) ** 2 + (sig[1, 1] - sig[2, 2]) ** 2 + (sig[2, 2] - sig[0, 0]) ** 2) + 3 * (sig[0, 1] ** 2 + sig[1, 2] ** 2 + sig[0, 2] ** 2))
    cen = basis.mesh.p[:, basis.mesh.t].mean(1)           # (3, nel)
    return vm.mean(1), np.abs(sig[1, 1]).mean(1), cen


def analyse(stock_dir, which, ext, matname, out, h=2.0, F=0.0, M=0.0, stall=2.94):
    P, T, info = plate_mesh(stock_dir, which, ext, h, out)
    mat = MAT[matname]; res = {"which": which, "ext_mm": ext, "mat": matname, "mesh": dict(nodes=int(len(P)), tets=int(len(T)), extents=info[0], volume_mm3=info[1])}
    for case, loads in (("op", dict(F=F, M=M)), ("stall", dict(F=0.0, M=stall * 1000.0))):
        mesh, basis, u, (prox, dist, rp, rd, comp_of) = run_case(P, T, mat, which, ext, case, loads)
        vm, szz, cen = stresses(basis, u, mat, rp, rd, basis.doflocs)
        # exclude elements near the supports/loads (singularities): further than 1.6 RH from both axes
        dx = np.hypot(cen[0] - prox[0], cen[1] - prox[1]); dd_ = np.hypot(cen[0] - dist[0], cen[1] - dist[1])
        far = (dx > 1.6 * RH) & (dd_ > 1.6 * RH)
        U = u[basis.nodal_dofs]                          # (3, nnodes)
        nodes = basis.mesh.p
        dmask = np.hypot(nodes[0] - dist[0], nodes[1] - dist[1]) < RH
        tipdef = np.abs(U[:, dmask]).mean(1) if dmask.any() else np.zeros(3)
        k = np.argsort(vm * far)[-5:][::-1]
        res[case] = dict(vm_peak_all=float(vm.max()), vm_peak_away=float(vm[far].max()), vm_p99_away=float(np.percentile(vm[far], 99)),
                         szz_peak_away=float(szz[far].max()), tip_defl_xyz_mm=[float(v) for v in U[:, dmask].mean(1)] if dmask.any() else None,
                         sf_yield_xy=float(mat["y_xy"] / vm[far].max()), sf_layer_z=float(mat["y_z"] / max(szz[far].max(), 1e-9)),
                         hot_spots=[dict(xy_mm=[float(cen[0, i]), float(cen[1, i])], vm=float(vm[i]), z=float(cen[2, i])) for i in k])
        res[f"_{case}_field"] = (cen.tolist(), vm.tolist(), U.tolist(), nodes.tolist())
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stock", required=True); ap.add_argument("--ext", type=float, nargs="+", default=[0, 50, 125])
    ap.add_argument("--mat", nargs="+", default=["PLA", "PETG"]); ap.add_argument("--h", type=float, default=2.0)
    ap.add_argument("--out", default="results/arm_57mm"); ap.add_argument("--keep-fields", action="store_true")
    ap.add_argument("--loads", default=None, help="json with F/M per plate: {'upper': {'F':..., 'M':...}, 'fore': {...}} in N and N.mm")
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    loads = json.loads(a.loads) if a.loads else {"upper": dict(F=12.0, M=1400.0), "fore": dict(F=7.0, M=300.0)}
    R = []
    for ext in a.ext:
        for which in ("upper", "fore"):
            for mat in a.mat:
                r = analyse(Path(a.stock), which, ext, mat, out, a.h, loads[which]["F"], loads[which]["M"])
                fields = {k: r.pop(k) for k in [k for k in r if k.startswith("_")]}
                if a.keep_fields:
                    for case in ("op", "stall"):
                        cen, vm, U, nodes = fields[f"_{case}_field"]
                        np.savez_compressed(out / f"field_{which}_{int(ext)}_{mat}_{case}.npz", cen=np.array(cen, np.float32), vm=np.array(vm, np.float32),
                                            U=np.array(U, np.float32), nodes=np.array(nodes, np.float32))
                R.append(r)
                print(which, ext, mat, "op sf", round(r["op"]["sf_yield_xy"], 1), "tip", r["op"]["tip_defl_xyz_mm"], "stall sf", round(r["stall"]["sf_yield_xy"], 1), flush=True)
    (out / "fea.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
