"""FE model of one printed link: mesh, shell fractions, interface node sets, load application (rigid / bearing distributions), solve, post-process."""
from __future__ import annotations

import json
import pickle
import time
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

import fe
import mesh as MS
from common import ARMS, MAT, SCRATCH, STL_LONG, to_print, stl_path, servo_pose, ext_of, ext_tag
from scipy.spatial.transform import Rotation as Rot

# horn pattern (print x, z) of the 4 screw holes, hole radius used for node selection, prong y ranges (horn side A / far side B)
HORN = {"upper": dict(axis=(11.95, 11.75), holes=[(7.0, 6.6), (17.0, 6.6), (7.0, 16.8), (17.0, 16.8)], prongA=(0.0, 17.5), prongB=(51.5, 67.4)),
        "fore": dict(axis=(12.0, 11.8), holes=[(7.0, 6.6), (17.0, 6.6), (7.0, 16.8), (17.0, 16.8)], prongA=(0.0, 12.0), prongB=(47.0, 57.0))}
HOLE_R = 3.3          # nodes within this radius (x,z) of a hole axis and on a boundary face are the hole wall (teardrop holes, d_eq 5.6)
EARS = {"upper": [(239.3, 7.0), (259.8, 7.0)], "fore": [(242.7, 6.6), (239.1, 6.8)]}   # servo ear screw holes (x, z) seen in the STL (partial)


def servo_points(link, ext):
    """Servo mesh vertices (mm) in the link's print frame."""
    sv = trimesh.load(ARMS / "assets/sts3215_03a_v1_lp.stl")
    pos, q = servo_pose(link, ext); A, c = to_print(link)
    R = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
    return ((sv.vertices @ R.T) + np.array(pos)) @ A.T + c, sv.faces


def refine_balls(link, hs=1.0):
    H = HORN[link]; balls = []
    for (x, z) in H["holes"]:
        for ya, yb in (H["prongA"], H["prongB"]):
            balls.append((x, (ya + yb) / 2, z, (yb - ya) / 2 + 2.0, hs))
    return balls


def boundary_hex(hexa):
    faces_loc = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    F = np.concatenate([hexa[:, fl] for fl in faces_loc])
    key = np.sort(F, axis=1)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    return F[cnt[inv] == 1]


def boundary(tet10):
    """Boundary faces (corner idx) and node weights (area shares: P2 face corners 0, mids 1/3) -> boundary node set, per-node boundary normal-free area."""
    faces_loc = [(0, 1, 2, 4, 5, 6), (0, 1, 3, 4, 8, 7), (1, 2, 3, 5, 9, 8), (0, 2, 3, 6, 9, 7)]   # corner a,b,c, mids ab, bc, ca
    allf = []
    for fl in faces_loc:
        allf.append(tet10[:, fl])
    F = np.concatenate(allf)
    key = np.sort(F[:, :3], axis=1)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    return F[cnt[inv] == 1]


class LinkModel:
    def __init__(self, link, ext=125.0, h=4.0, h_surface=2.0, hs=1.0, tag="base", extra_refine=(), cache=True, spring=False, vox_pitch=None, build_y_below_x=None):
        self.spring = spring; self.link = link; self.h = h; self.ext = ext; self.ext_l = ext_of(link, ext); self.stl = stl_path(link, self.ext_l, spring); self.tag = f"{link}_e{ext_tag(ext)}{('_sp' + ('v1' if spring == 'v1' else '')) if spring else ''}_{tag}"
        self.vox = vox_pitch; self.build_y_below_x = build_y_below_x
        if build_y_below_x:
            self.tag += "_yup"
        if vox_pitch:
            self.tag += f"_vox{vox_pitch:g}"
        cf = SCRATCH / f"mesh_{self.tag}.pkl"
        if cache and cf.exists():
            d = pickle.load(open(cf, "rb"))
        else:
            if vox_pitch:
                import vox
                V = vox.voxel_mesh(self.stl, vox_pitch, repair=(spring != 'yup'))
                M = dict(nodes=V["nodes"], tet4=V["hex8"], tet10=V["hex8"], seconds=0.0)
            else:
                M = MS.mesh_stl(self.stl, h, refine=list(refine_balls(link, hs)) + list(extra_refine), h_surface=h_surface)
            f = MS.shell_fraction(self.stl, M["nodes"], M["tet4"], flip=bool(spring) and spring not in ("yup",) or (spring == "yup" and link == "upper"), build_y_below_x=build_y_below_x)
            d = dict(M=M, f=f)
            pickle.dump(d, open(cf, "wb"))
        self._setup(d)
        self.A, self.c = to_print(link)

    def _setup(self, d):
        self.nodes = d["M"]["nodes"]; self.tet10 = d["M"]["tet10"]; self.tet4 = d["M"]["tet4"]; self.f = d["f"]
        self.node_area = np.zeros(len(self.nodes))
        if self.tet10.shape[1] == 8:
            self.bf = boundary_hex(self.tet10); P = self.nodes[self.bf[:, :3]]
            area = np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
            for k in range(4):
                np.add.at(self.node_area, self.bf[:, k], area / 4)
        else:
            self.bf = boundary(self.tet10)                       # (nf,6)
            P = self.nodes[self.bf[:, :3]]
            area = 0.5 * np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
            for k in (3, 4, 5):
                np.add.at(self.node_area, self.bf[:, k], area / 3)
        self.bnodes = np.unique(self.bf)
        self.boundary_node = np.zeros(len(self.nodes), bool); self.boundary_node[self.bnodes] = True

    # -- node sets -----------------------------------------------------
    def hole_nodes(self, x, z, y0, y1, r=HOLE_R):
        n = self.nodes
        sel = self.boundary_node & (np.hypot(n[:, 0] - x, n[:, 2] - z) < r) & (n[:, 1] >= y0 - 0.01) & (n[:, 1] <= y1 + 0.01)
        return np.where(sel)[0]

    def pocket_nodes(self, tol=None):
        tol = tol or (0.9 * self.vox if self.vox else 0.7)
        p, faces = servo_points(self.link, self.ext)
        S = trimesh.Trimesh(p, faces, process=False)
        d, _ = cKDTree(S.sample(300000)).query(self.nodes[self.bnodes])
        return self.bnodes[d < tol]

    def iface_nodes(self):
        return np.unique(np.concatenate([self.pocket_nodes()] + [self.hole_nodes(x, z, *HORN[self.link][p]) for (x, z) in HORN[self.link]["holes"] for p in ("prongA", "prongB")]))

    def mass_weights(self, mat):
        V, w = fe.lumped_volume_weights(self.nodes, self.tet10)
        s = fe.scale_of(self.f) * 1.0
        # mass shares: density of the printed element = rho * (solid fraction); use the stiffness scale as a proxy for solid fraction
        wm = np.zeros(len(self.nodes)); np.add.at(wm, self.tet10.ravel(), (w * s[:, None]).ravel())
        return wm

    # -- load distributions -------------------------------------------------
    @staticmethod
    def rigid(P, w, ref, F, M):
        """Nodal forces f_i = w_i (a + b x (P_i - ref)) with sum f = F and sum (P_i-ref) x f = M."""
        r = P - ref; W = w.sum()
        S = (w[:, None] * r).sum(0)
        # sum f = W a + (b x S)^T ... b x r summed: b x S ;  sum r x f = S x a + sum w r x (b x r)
        def cross_mat(v):
            return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        Cs = cross_mat(S)                                                      # b x S = -Cs b  (S x b = Cs b)
        J = sum(w[i] * (np.dot(r[i], r[i]) * np.eye(3) - np.outer(r[i], r[i])) for i in range(len(P))) if len(P) < 4000 else None
        if J is None:
            J = np.einsum("i,ij,ik->jk", w, r, r); J = np.trace(J) * np.eye(3) - J
        # unknown u=[a,b]: [W I, -Cs; Cs, J][a;b] = [F; M]   (since sum w r x (b x r) = J b, S x a = Cs a, sum w (b x r) = b x S = -Cs b)
        K = np.block([[W * np.eye(3), -Cs], [Cs, J]])
        u = np.linalg.solve(K, np.concatenate([F, M])); a, b = u[:3], u[3:]
        return w[:, None] * (a[None] + np.cross(b[None], r))

    def bearing(self, idx, centre, Fv):
        """Bearing load on a hole wall: in-plane (x,z) force Fv weighted by max(0, cos) toward the load, y component uniform (area weights)."""
        n = self.nodes[idx]; out = np.zeros((len(idx), 3)); a = np.maximum(self.node_area[idx], 1e-9)
        dx, dz = n[:, 0] - centre[0], n[:, 2] - centre[1]; rr = np.hypot(dx, dz) + 1e-9
        mag = np.hypot(Fv[0], Fv[2])
        if mag > 1e-12:
            w = np.maximum(0.0, (dx * Fv[0] + dz * Fv[2]) / (rr * mag)) * a
            if w.sum() <= 0:
                w = a
            out[:, 0] = Fv[0] * w / w.sum(); out[:, 2] = Fv[2] * w / w.sum()
        out[:, 1] = Fv[1] * a / a.sum()
        return out

    # -- assemble a load case --------------------------------------------------
    def build_loads(self, w, mat, horn_torque_on="A", dist_variant="pocket"):
        """w = loads.evaluate()[link]. Returns nodal forces (n,3) in N and a dict of diagnostics (equilibrium residual of the load set)."""
        H = HORN[self.link]; n = self.nodes; f = np.zeros((len(n), 3))
        Pp = np.asarray(w["P_prox"], float); Pd = np.asarray(w["P_dist"], float)
        F, T = np.asarray(w["F_prox"], float), np.asarray(w["T_prox"], float)
        # ---- proximal: forces on the two prongs (equilibrium of the moment couple), torque on the horn holes
        yA = 0.5 * sum(H["prongA"]) - Pp[1]; yB = 0.5 * sum(H["prongB"]) - Pp[1]
        def split(Ftot, M, sgn):
            Mm = M * sgn
            # FA + FB = Ftot ; yA FA + yB FB = Mm
            FB = (Mm - yA * Ftot) / (yB - yA); return Ftot - FB, FB
        FzA, FzB = split(F[2], T[0], +1); FxA, FxB = split(F[0], T[2], -1)
        FA = np.array([FxA, F[1], FzA]); FB = np.array([FxB, 0.0, FzB])
        sets = {}
        for key, (ya, yb) in (("A", H["prongA"]), ("B", H["prongB"])):
            sets[key] = [self.hole_nodes(x, z, ya, yb) for (x, z) in H["holes"]]
        ax = H["axis"]
        def horn_group(key, Ftot, torque):
            for (x, z), idx in zip(H["holes"], sets[key]):
                rho = np.array([x - ax[0], z - ax[1]]); r = np.linalg.norm(rho)
                tvec = np.array([rho[1], 0.0, -rho[0]]) / r                        # direction giving +T_y about the axis
                Fv = Ftot / 4.0 + tvec * (torque / (4 * r))
                f[idx] += self.bearing(idx, (x, z), Fv)
        if horn_torque_on == "A":
            horn_group("A", FA, T[1]); horn_group("B", FB, 0.0)
        else:                                                                       # torque shared 50/50 between the prongs
            horn_group("A", FA, 0.5 * T[1]); horn_group("B", FB, 0.5 * T[1])
        # ---- distal: wrench on the servo pocket lining (rigid distribution) or the ear screws
        pk = self.pocket_nodes()
        fd = self.rigid(n[pk], np.maximum(self.node_area[pk], 1e-9), Pd, np.asarray(w["F_dist"], float), np.asarray(w["T_dist"], float))
        f[pk] += fd
        # ---- own load: gravity/inertia (+ spring on the upper arm at its lug footprint)
        F_own = np.asarray(w["F_own"], float).copy(); T_own = np.asarray(w["T_own_about_Pp"], float).copy()
        if "spring_F_print" in w and w.get("spring_F_print") is not None:
            Fs = np.asarray(w["spring_F_print"], float); Ps = np.asarray(w["spring_P_print"], float)
            if self.spring:      # printed ear present: the hook pin bears on the ear surfaces within 9 mm of the anchor point
                foot = self.boundary_node & (np.linalg.norm(n - Ps, axis=1) < 9.0)
            else:                # plain plate: footprint of the lug on the plate surface
                foot = self.boundary_node & (np.hypot(n[:, 0] - Ps[0], n[:, 1] - Ps[1]) < 8.0) & (n[:, 2] > 12.0 if Ps[2] > 12 else n[:, 2] < 12.0)
            idx = np.where(foot)[0]
            if len(idx):
                f[idx] += self.rigid(n[idx], np.maximum(self.node_area[idx], 1e-9), Ps, Fs, np.zeros(3))
            F_own = F_own - Fs; T_own = T_own - np.cross(Ps - Pp, Fs)
        wm = self.mass_weights(mat)
        f += self.rigid(n, wm, Pp, F_own, T_own)
        # ---- equilibrium residual of the whole load set
        resF = f.sum(0); resM = np.cross(n - Pp, f).sum(0)
        return f, dict(resF=resF, resM=resM, n_pocket=int(len(pk)), n_horn=[[len(i) for i in sets[k]] for k in "AB"], FA=FA, FB=FB)

    def supports(self):
        """3-2-1 minimal constraints on three well-spread boundary nodes in the rail region."""
        n = self.nodes; c = self.nodes[self.bnodes]
        mid = np.array([n[:, 0].mean(), n[:, 1].mean(), n[:, 2].mean()])
        def pick(target):
            d = np.linalg.norm(c - target, axis=1); return self.bnodes[np.argmin(d)]
        x0, x1 = 0.35 * (n[:, 0].max()), 0.65 * (n[:, 0].max())
        a = pick(np.array([x0, 8.0, 0.0])); b = pick(np.array([x1, 8.0, 0.0])); cc = pick(np.array([x0, 58.0, 0.0]))
        return [(a, 1), (a, 2), (a, 3), (b, 2), (b, 3), (cc, 3)], (a, b, cc)

    def solve(self, loadlist, mat, name, threads=4, iterative=False, full_u=(0,)):
        """loadlist: list of nodal-force arrays -> one CalculiX run with one step each. Returns per-step results."""
        bins, fb = fe.bin_elements(self.f)
        fixes, nodes3 = self.supports()
        iface = self.iface_nodes()
        d = SCRATCH / "runs"; d.mkdir(exist_ok=True); inp = d / f"{self.tag}_{name}.inp"
        om = None
        if self.build_y_below_x:
            om = self.nodes[self.tet4].mean(1)[:, 0] < self.build_y_below_x
        fe.write_inp(inp, self.nodes, self.tet10, bins, fb, mat, loadlist, fixes, name=name, iface_nodes=iface, full_u=full_u, iterative=iterative, orient_mask=om)
        t, out = fe.run_ccx(inp, threads=threads)
        dat = inp.with_suffix(".dat")
        if not dat.exists():
            raise RuntimeError(out)
        steps = fe.parse_dat(dat, len(self.nodes), len(self.tet10))
        if not steps:
            raise RuntimeError('ccx produced no results: ' + out)
        s_el = fe.scale_of(self.f); res = []
        for st in steps:
            sst = fe.stresses(st["S"], s_el, self.f)
            if om is not None:                       # layer normal is y in the A pieces: map sigma_yy -> 'szz', tau_xy -> 'txz', tau_yz -> 'tyz'
                sst["szz"] = np.where(om, sst["syy_signed"], sst["szz"]); sst["txz"] = np.where(om, sst["txy"], sst["txz"]); sst["tyz"] = np.where(om, sst["tyz"], sst["tyz"])
            r = dict(st=sst, U=st.get("U"), tot=st.get("tot"))
            res.append(r)
        import os
        for ext in ((".frd", ".sta", ".cvg", ".12d") if os.environ.get("KEEP") else (".dat", ".frd", ".sta", ".cvg", ".12d", ".inp")):
            try:
                inp.with_suffix(ext).unlink()
            except FileNotFoundError:
                pass
        return res, dict(seconds=t, nodes3=nodes3, out=out, iface=iface)
