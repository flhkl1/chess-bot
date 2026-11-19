"""CalculiX FE of the printed base capture frame (issues #61, #32): wall layer adhesion, lips, lugs, under the base-joint load cases.

Model: voxel bricks (C3D8I) of the PRINT-orientation STL (lips on the bed, build direction +z), per-element FDM shell fraction (STRUCT_WALLS perimeters, default 6),
transversely isotropic material from the Bambu data sheets (common.MAT, --mat), 50% inter-layer knock-down in the layer criterion.
Loads (service frame, plan x / Y): the base is a rigid body pressing UP on the lips (tension-only), tipping about the extreme point of its outline opposite
the moment direction, so the lip pressure is p_i ~ M d_i (d_i = distance from that pivot along the moment direction) over the part of the lip that overlaps the flange's flat top;
the horizontal force F_h pushes on the inner wall faces on the side the force points to.  Supports: the bolt-head bearing annulus of each lug (the M5 head presses on
the 5 mm counterbore floor), all three directions.
  python frame_fe.py --stl <print stl> --tag base --mat ASA_TDS --vox 1.0
Outputs results/structural/fe/frame_<tag>_<mat>.json
"""
from __future__ import annotations
import argparse, json, pathlib, pickle, sys
import numpy as np, trimesh

import link_model as LM
import mesh as MS
from common import MAT, RESULTS, SCRATCH, LAYER_KD
REPO = pathlib.Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "hardware/so101_extended_print/tools")); _argv = sys.argv; sys.argv = sys.argv[:1]
import build_base_frame as BF
sys.argv = _argv


ORIENT = {   # service (x width, Y fore-aft, Z height) -> print axes: rows of R, print = R @ service
    "flip": np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float),     # lips on the bed (the kit's print orientation)
    "sideX": np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float),      # standing on a side face: build axis = service x (vertical load path lies in the layers)
    "sideY": np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float),      # standing on the front/rear face: build axis = service Y
    "up": np.eye(3),                                                  # service orientation, lugs on the bed
}


class Frame(LM.LinkModel):
    def __init__(self, stl, tag, vox_pitch=1.0, orient="flip"):
        self.link = "frame"; self.vox = vox_pitch; self.build_y_below_x = None; self.pitch = vox_pitch
        self.R = ORIENT[orient]; sv = trimesh.load(stl)                        # service-frame STL
        P = sv.vertices @ self.R.T; self.shift = -P.min(0); P = P + self.shift
        self.stl = SCRATCH / f"frame_print_{tag}_{orient}.stl"; trimesh.Trimesh(P, sv.faces, process=False).export(self.stl)
        self.tag = f"frame_{tag}_{orient}_vox{vox_pitch:g}"
        import os
        cf = SCRATCH / f"mesh_{self.tag}_w{os.environ.get('STRUCT_WALLS', '4')}.pkl"
        if cf.exists():
            d = pickle.load(open(cf, "rb"))
        else:
            import vox
            V = vox.voxel_mesh(self.stl, vox_pitch, repair=False)
            M = dict(nodes=V["nodes"], tet4=V["hex8"], tet10=V["hex8"])
            d = dict(M=M, f=MS.shell_fraction(self.stl, M["nodes"], M["tet4"])); pickle.dump(d, open(cf, "wb"))
        self._setup(d)

    def svc(self, P):                                     # print -> service (x, Y, Z)
        P = np.atleast_2d(P); return (P - self.shift) @ self.R

    def pvec(self, v):                                    # service vector -> print vector
        return self.R @ np.asarray(v, float)

    def supports(self):
        S = self.svc(self.nodes); fixes = []
        for (bx, bz) in BF.BOLTS:
            r = np.hypot(S[:, 0] - bx, S[:, 1] - bz); is_cl = any(abs(bx - c[0]) < 1e-6 and abs(bz - c[1]) < 1e-6 for c in BF.CLAMP_LUGS)
            zt, ro = (BF.H_CL, 6.5) if is_cl else (BF.FLOOR, BF.CBORE_D / 2 + 0.3)      # clamp lug: the washer under the steel clamp bears on the boss top; normal lug: bolt head on the counterbore floor
            sel = np.where((r > BF.HOLE_D / 2 - 0.3) & (r < ro) & (np.abs(S[:, 2] - zt) < 0.6 * self.pitch + 0.2) & self.boundary_node)[0]
            fixes += [(int(n), d) for n in sel for d in (1, 2, 3)]
        return fixes, tuple(n for n, _ in fixes[:3])

    def iface_nodes(self):
        return self.supports()[0][:3] and [fx[0] for fx in self.supports()[0][:3]]


def lip_loads(F, O, M, theta, pitch):
    """Nodal forces (print frame) from the rigid-base lip pressure for a moment M (N.m) about the horizontal axis whose lift direction in plan is theta."""
    from shapely import contains_xy
    S = F.svc(F.nodes); n = np.array([np.cos(theta), np.sin(theta)])
    flat = O.buffer(-2.6); lip = BF.LIP_T
    sel = np.where(F.boundary_node & (np.abs(S[:, 2] - (BF.FLANGE_TOP + BF.LIP_GAP)) < 0.55 * pitch + 0.1) & contains_xy(flat, S[:, 0], S[:, 1]))[0]
    sel = np.array([i for i in sel if (np.hypot(S[i, 0] - BF.AXIS[0], S[i, 1] - BF.AXIS[1]) >= BF.R_MIN - 0.5)])
    piv = (np.array(O.exterior.coords) @ n).min(); d = (S[sel, :2] @ n - piv) / 1000.0
    A = np.maximum(F.node_area[sel], 1e-9) * 1e-6
    k = (d ** 2 * A).sum(); Fi = M * d * A / k                      # N per node, sum d_i F_i = M
    f = np.zeros((len(F.nodes), 3)); f[sel] = np.outer(Fi, F.pvec([0, 0, 1]))      # the flange pushes the lip up in the service frame
    return f, dict(n_lip_nodes=int(len(sel)), lip_force_N=float(Fi.sum()), lip_area_mm2=float(A.sum() * 1e6))


def wall_loads(F, pocket, Fh, theta):
    S = F.svc(F.nodes); n = np.array([np.cos(theta), np.sin(theta)])
    from shapely.geometry import Point
    ext = pocket.exterior; sel = []
    for i in np.where(F.boundary_node & (S[:, 2] > 3.0) & (S[:, 2] < BF.FLANGE_TOP - 0.2))[0]:
        p = Point(S[i, 0], S[i, 1]); dd = ext.distance(p)
        if dd < 0.9 and pocket.contains(p):
            q = ext.interpolate(ext.project(p)); v = np.array([q.x - p.x, q.y - p.y]); 
            if np.linalg.norm(v) > 1e-9 and (v / np.linalg.norm(v)) @ n > 0.4:       # wall face on the side the force pushes toward
                sel.append(i)
    sel = np.array(sel, int); f = np.zeros((len(F.nodes), 3))
    if len(sel):
        A = np.maximum(F.node_area[sel], 1e-9); w = A / A.sum() * Fh
        f[sel] = np.outer(w, F.pvec([n[0], n[1], 0]))
    return f, dict(n_wall_nodes=int(len(sel)))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--stl", default=str(REPO / "hardware/so101_extended_print/stl/base_frame/Base_capture_frame_service.stl")); ap.add_argument("--orient", default="flip", choices=list(ORIENT)); ap.add_argument("--tag", default="base")
    ap.add_argument("--mat", default="ASA_TDS"); ap.add_argument("--vox", type=float, default=1.0); ap.add_argument("--threads", type=int, default=3); ap.add_argument("--ndir", type=int, default=8); ap.add_argument("--nolip", action="store_true")
    a = ap.parse_args(); mat = MAT[a.mat]
    F = Frame(a.stl, a.tag, a.vox, a.orient)
    base, O, pocket, ring, lip, body = BF.build()
    cases = []; loads = []; meta = {}
    for name, M, Fh in (("working", 9.5, 150.0), ("envelope", 29.2, 300.0)):
        for k in range(a.ndir):
            th = 2 * np.pi * k / a.ndir
            f1, m1 = (np.zeros((len(F.nodes), 3)), {}) if a.nolip else lip_loads(F, O, M, th, a.vox); f2, m2 = wall_loads(F, pocket, Fh, th)
            loads.append(f1 + f2); nm = f"{name}_{int(np.degrees(th))}"; cases.append(nm); meta[nm] = {**m1, **m2}
    res, info = F.solve(loads, mat, f"frame_{a.tag}_{a.orient}", threads=a.threads, full_u=(0,))
    S = F.svc(F.tet4.shape and F.nodes[F.tet4].mean(1)); bolt_r = np.min([np.hypot(S[:, 0] - bx, S[:, 1] - bz) for bx, bz in BF.BOLTS], axis=0)
    lipm = (S[:, 2] > BF.FLANGE_TOP + BF.LIP_GAP - 0.1) if not a.nolip else np.zeros(len(S), bool); bossm = (bolt_r < 14.0) & ~lipm; wallm = ~lipm & ~bossm
    rn = dict(wall=wallm, lug_boss=bossm) if a.nolip else dict(lips=lipm, wall=wallm, lug_boss=bossm)
    al = dict(inp=mat["sy_xy"], sz=mat["sy_z_nom"] * (1 - 0.5), tz=mat["tau_z_nom"] * (1 - 0.5))
    out = dict(orient=a.orient, mat=a.mat, vox=a.vox, walls=__import__("os").environ.get("STRUCT_WALLS", "4"), n_el=int(len(F.tet10)), cases={})
    for nme, r in zip(cases, res):
        st = r["st"]; ent = dict(meta[nme], regions={}, support_reaction=None if r["tot"] is None else np.round(r["tot"], 1).tolist())
        for g, mk in rn.items():
            p1 = np.percentile(st["p1"][mk], 99.9); szz = np.maximum(st["szz"][mk], 0); tau = np.maximum(st["txz"][mk], st["tyz"][mk])
            li = np.sqrt((szz / al["sz"]) ** 2 + (tau / al["tz"]) ** 2); li999 = np.percentile(li, 99.9)
            idxg = np.where(mk)[0]; top = idxg[np.argsort(li)[-3:]]; hot = np.round(S[top], 1).tolist()
            ent["regions"][g] = dict(p1_p999=float(p1), sf_inplane=float(al["inp"] / max(p1, 1e-9)), layer_index_p999=float(li999), sf_layer=float(1 / max(li999, 1e-9)), sf_layer_max=float(1 / max(li.max(), 1e-9)), hot_xyZ_service=hot)
        out["cases"][nme] = ent
    (RESULTS / "fe").mkdir(parents=True, exist_ok=True); (RESULTS / "fe" / f"frame_{a.tag}_{a.orient}_{a.mat}.json").write_text(json.dumps(out, indent=1, default=float))
    for grp in ("working", "envelope"):
        ks = [k for k in out["cases"] if k.startswith(grp)]
        print(grp, {g: (round(min(out["cases"][k]["regions"][g]["sf_inplane"] for k in ks), 2), round(min(out["cases"][k]["regions"][g]["sf_layer"] for k in ks), 2)) for g in rn}, "reaction", out["cases"][ks[0]]["support_reaction"], flush=True)


if __name__ == "__main__":
    main()
