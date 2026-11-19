"""FE of the printed robot base (stock Base_SO101, printed standing on a side face) for the overturning moment of the pan servo mount (issue #61, red-team finding 4, refs #53).

Print frame p (STL_STOCK/Base_SO101.stl, layers = x-y planes, z = build) -> assets mesh frame (R p + t, ICP fit, median 1.0 mm) -> MuJoCo base-body frame
(geom quat (.5,.5,.5,.5), pos from the MJCF), mm.  In the base frame the footprint is 87 (x) x 110 (y) mm, the pan axis is at x = 38.8 mm, the vertical (body z) is
print y... (all handled by the transforms).  The print z (build direction) is the BODY x (forward) direction.

Load: overturning moment M (work-set 9 N.m, envelope 29 N.m) about body y (tipping fore/aft) and body x (side), as a rigid distribution on the lining of the pan-servo pocket.
Supports (two variants): 'bottom' = the whole bottom face fixed (base glued to the plate: shows the pocket / wall stress), 'holes' = only the wall nodes of the round 5.2 mm
holes of the stock base fixed (bolt-only load path: shows the hole / ear stress).

  python base_fe.py --vox 1.5
"""
from __future__ import annotations

import argparse
import json
import pickle

import numpy as np
import trimesh
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

import fe
import link_model as LM
import mesh as MS
from common import ARMS, MAT, RESULTS, SCRATCH, STL_STOCK
import vox

POS = np.array([-0.00636471, -8.97657e-09, -0.0024]) * 1000
RQ = Rot.from_quat([0.5, 0.5, 0.5, 0.5]).as_matrix()
PAN_X = 38.8353
SERVO_POS = np.array([0.0263353, -8.97657e-09, 0.0437]) * 1000                   # pan servo in the base body frame (identity orientation)
HOLES = {"rear_L": (-14.1, 31.8), "rear_R": (-14.1, -31.8), "front_L": (55.8, 27.8), "front_R": (55.8, -27.8)}   # round 5.2 mm holes of the stock base (body x, y)


def _align():
    z = np.load(SCRATCH / "base_align.npz"); return z["R"], z["t"]


class BaseJoint(LM.LinkModel):
    def __init__(self, pitch=1.5, tag="b"):
        self.link = "base"; self.vox = pitch; self.stl = STL_STOCK / "Base_SO101.stl"; self.spring = False; self.build_y_below_x = None; self.ext = (125, 125)
        self.tag = f"base_{tag}_vox{pitch:g}"; cf = SCRATCH / f"mesh_{self.tag}.pkl"
        if cf.exists():
            d = pickle.load(open(cf, "rb"))
        else:
            V = vox.voxel_mesh(self.stl, pitch); M = dict(nodes=V["nodes"], tet4=V["hex8"], tet10=V["hex8"])
            d = dict(M=M, f=MS.shell_fraction(self.stl, M["nodes"], M["tet4"])); pickle.dump(d, open(cf, "wb"))
        self._setup(d); self.R, self.t = _align()

    def to_body(self, p):
        return (np.asarray(p) @ self.R.T + self.t) @ RQ.T + POS

    def from_body_pt(self, b):
        return ((np.asarray(b) - POS) @ RQ - self.t) @ self.R

    def from_body_vec(self, v):
        return (np.asarray(v) @ RQ) @ self.R

    def servo_nodes(self):
        sv = trimesh.load(ARMS / "assets/sts3215_03a_v1_lp.stl")
        b = sv.vertices * 1000.0 + SERVO_POS; p = self.from_body_pt(b)
        S = trimesh.Trimesh(p, sv.faces, process=False)
        d, _ = cKDTree(S.sample(300000)).query(self.nodes[self.bnodes]); return self.bnodes[d < 0.9 * self.vox]

    def bottom_nodes(self):
        b = self.to_body(self.nodes); zmin = b[:, 2].min()
        return np.where(self.boundary_node & (b[:, 2] < zmin + 1.2 * self.vox))[0]

    def hole_nodes_body(self, names):
        b = self.to_body(self.nodes); out = []
        for nm in names:
            x, y = HOLES[nm]; out.append(np.where(self.boundary_node & (np.hypot(b[:, 0] - x, b[:, 1] - y) < 3.6))[0])
        return np.unique(np.concatenate(out))

    def iface_nodes(self):
        return self.servo_nodes()

    def set_supports(self, nodes):
        self._sup = [(int(n), d) for n in nodes for d in (1, 2, 3)]

    def supports(self):
        return self._sup, tuple(self._sup[0][:1])


def run(a):
    mat = MAT["PLA"]; B = BaseJoint(a.vox)
    sv = B.servo_nodes(); ref_b = np.array([PAN_X, 0.0, SERVO_POS[2] + 10.0]); ref = B.from_body_pt(ref_b)
    print("nodes", len(B.nodes), "servo lining nodes", len(sv), flush=True)
    cases = {}
    for mname, M in (("work9", 9.0), ("env29", 29.0)):
        for ax, vec in (("My+", (0, 1, 0)), ("My-", (0, -1, 0)), ("Mx+", (1, 0, 0)), ("Mx-", (-1, 0, 0))):
            cases[f"{mname}_{ax}"] = np.array(vec, float) * M * 1000.0                    # N.mm in the base frame
    loads = []
    for n, Mb in cases.items():
        f = np.zeros((len(B.nodes), 3))
        f[sv] += B.rigid(B.nodes[sv], np.maximum(B.node_area[sv], 1e-9), ref, np.zeros(3), B.from_body_vec(Mb)); loads.append(f)
    b = B.to_body(B.nodes[B.tet4].mean(1)); cen_b = b
    out = {}
    for var, nodes in (("bottom", B.bottom_nodes()), ("holes_rear2", B.hole_nodes_body(["rear_L", "rear_R"])), ("holes_all4", B.hole_nodes_body(list(HOLES)))):
        if len(nodes) == 0:
            continue
        B.set_supports(nodes); print(var, "support nodes", len(nodes), flush=True)
        res, info = B.solve(loads, mat, f"base_{var}", threads=a.threads)
        pocket_d, _ = cKDTree(B.nodes[sv]).query(B.nodes[B.tet4].mean(1)); pocket = pocket_d < 6.0
        hn = B.hole_nodes_body(list(HOLES)); ear_d, _ = cKDTree(B.nodes[hn]).query(B.nodes[B.tet4].mean(1)); ears = ear_d < 8.0
        regs = dict(servo_pocket=pocket, hole_ears=ears & ~pocket, body=~(pocket | ears))
        o = {}
        for (n, _), r in zip(cases.items(), res):
            st = r["st"]; al_s, al_t = MAT["PLA"]["sy_z_nom"] * 0.5, MAT["PLA"]["tau_z_nom"] * 0.5; e = {}
            for rn, mk in regs.items():
                if not mk.any():
                    continue
                p1 = float(np.percentile(st["p1"][mk], 99.9)); li = float(np.sqrt((np.maximum(st["szz"][mk], 0) / al_s) ** 2 + (np.maximum(st["txz"][mk], st["tyz"][mk]) / al_t) ** 2).max())
                e[rn] = dict(p1_p999=p1, sf_inplane=45.0 / max(p1, 1e-9), layer_index=li, sf_layer=1 / max(li, 1e-9))
            o[n] = e
        out[var] = o
    (RESULTS / "fe").mkdir(parents=True, exist_ok=True)
    (RESULTS / "fe" / f"base_joint_v{a.vox:g}.json").write_text(json.dumps(out, indent=1, default=float))
    for var, o in out.items():
        for n, e in o.items():
            print(var, n, {k: (round(v["sf_inplane"], 1), round(v["sf_layer"], 1)) for k, v in e.items()}, flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--vox", type=float, default=1.8); ap.add_argument("--threads", type=int, default=3)
    run(ap.parse_args())
