"""Run the FE load cases of one link (one CalculiX run, one step per case) and write the per-case, per-region results.

  python run_fe.py --ext 125 --link upper --mat PLA --h 6 --hs 3 --hh 1.2 --tag prod [--leader]
Outputs results/structural/fe/<link>_e<ext>_<tag>_<mat>.json (+ npz of element fields in the scratch dir).
"""
from __future__ import annotations

import argparse
import json
import time

import mujoco
import numpy as np

import cases as C
import link_model as LM
from common import MAT, RESULTS, SCRATCH, LAYER_KD, STALL_NM, ext_tag
from loads import State, build_model, evaluate


def wrench_cases(ext, leader=False):
    """name -> loads.evaluate output (print-frame wrenches for both links). Follower: king payload, spring on; leader: no payload, hand forces."""
    c = C.Ctx(ext, payload=1e-6 if leader else 0.06); R = {}
    r, qf = C.far_pose(ext)
    if not leader:
        R["static_far_spring"] = c.ev(State(q=qf, spring=True)); R["static_far_nospring"] = c.ev(State(q=qf, spring=False))
        R["static_horiz_spring"] = c.ev(State(q=dict(shoulder_lift=np.pi / 2, elbow_flex=-np.pi / 2, wrist_flex=0.0), spring=True))
        b = C.static_scan(c, True)
        R["static_scanworst_spring"] = c.ev(b["shoulder_servo"][1]); R["static_scanworst_fore_spring"] = c.ev(b["elbow_servo"][1])
        for x in C.blocked_tcp(c, qf, True):
            R[f"stall_{x['name']}"] = x["o"]
        q_mid = dict(shoulder_lift=0.3, elbow_flex=-0.5, wrist_flex=0.2)
        for x in C.blocked_tcp(c, q_mid, True, directions={"lateral": (0, 1, 0)}):
            R["stall_lateral_mid"] = x["o"]
    else:
        for name, st, o in C.leader_cases(c, qf):
            R[f"hand20N_{name}"] = o
        R["static_far_spring"] = c.ev(State(q=qf, spring=True))
        # worst hand-force: a hand force in the plane at a bent pose
        q2 = dict(shoulder_lift=0.5, elbow_flex=-1.0, wrist_flex=0.0)
        for name, st, o in C.leader_cases(c, q2):
            R[f"hand20N_bent_{name}"] = o
    return R


def region_masks(L: LM.LinkModel, w):
    cen = L.nodes[L.tet4].mean(1)
    H = LM.HORN[L.link]; ax = np.array(H["axis"])
    horn = (np.hypot(cen[:, 0] - ax[0], cen[:, 2] - ax[1]) < 16.0) & (cen[:, 0] < 40.0)
    pk = L.pocket_nodes()
    from scipy.spatial import cKDTree
    dpk, _ = cKDTree(L.nodes[pk]).query(cen)
    pocket = dpk < 6.0
    xmax_pocket = L.nodes[pk, 0].min()
    rail = (~horn) & (~pocket) & (cen[:, 0] > 40.0) & (cen[:, 0] < xmax_pocket - 15.0)
    other = ~(horn | pocket | rail)
    return dict(horn_end=horn, rails=rail, pocket_end=pocket, transition=other)


def rigid_motion(P, U):
    """Least-squares rigid translation t (at centroid) and small rotation theta (rad) for displacements U at points P."""
    c = P.mean(0); r = P - c
    A = np.zeros((3 * len(P), 6)); b = U.ravel()
    for i, ri in enumerate(r):
        A[3 * i:3 * i + 3, :3] = np.eye(3)
        A[3 * i:3 * i + 3, 3:] = np.array([[0, ri[2], -ri[1]], [-ri[2], 0, ri[0]], [ri[1], -ri[0], 0]])
    s = np.linalg.lstsq(A, b, rcond=None)[0]
    return c, s[:3], s[3:]


def allowables(mat, kd):
    return dict(in_plane=mat["sy_xy"], sig_z=mat["sy_z_nom"] * (1 - kd), tau_z=mat["tau_z_nom"] * (1 - kd))


def summarize_step(L, res, masks, mat, kd):
    st = res["st"]; al = allowables(mat, kd); out = {}
    for rn, mk in masks.items():
        if not mk.any():
            continue
        d = {}
        for key in ("vm", "p1", "szz", "txz", "tyz"):
            v = st[key][mk]; d[key + "_max"] = float(v.max()); d[key + "_p999"] = float(np.percentile(v, 99.9))
        tau = np.maximum(st["txz"], st["tyz"])[mk]; sz = np.maximum(st["szz"][mk], 0)
        d["layer_index_max"] = float(np.sqrt((sz / al["sig_z"]) ** 2 + (tau / al["tau_z"]) ** 2).max())      # <1 passes the interlayer criterion
        d["sf_inplane_vm"] = float(al["in_plane"] / max(d["vm_p999"], 1e-9)); d["sf_inplane_p1"] = float(al["in_plane"] / max(d["p1_p999"], 1e-9))
        d["sf_layer"] = float(1.0 / max(d["layer_index_max"], 1e-9))
        out[rn] = d
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ext", type=float, default=125); ap.add_argument("--du", type=float); ap.add_argument("--df", type=float); ap.add_argument("--spring-stl", action="store_true"); ap.add_argument("--ear-v1", action="store_true"); ap.add_argument("--vox", type=float, default=None); ap.add_argument("--only", default=None); ap.add_argument("--iterative", action="store_true"); ap.add_argument("--yup", action="store_true"); ap.add_argument("--link", choices=["upper", "fore"], required=True)
    ap.add_argument("--mat", default="PLA"); ap.add_argument("--h", type=float, default=6.0); ap.add_argument("--hs", type=float, default=3.0)
    ap.add_argument("--hh", type=float, default=1.2); ap.add_argument("--tag", default="prod"); ap.add_argument("--leader", action="store_true")
    ap.add_argument("--threads", type=int, default=4); ap.add_argument("--kd", type=float, default=0.5)
    a = ap.parse_args()
    mat = MAT[a.mat]; t0 = time.time()
    ext = (a.du, a.df) if a.du is not None else a.ext
    L = LM.LinkModel(a.link, ext, h=a.h, h_surface=a.hs, hs=a.hh, tag=a.tag, spring=("yup" if a.yup else ("v1" if a.ear_v1 else a.spring_stl)), vox_pitch=a.vox, build_y_below_x=((140.4 if a.link == "fore" else 158.0) if a.yup else None))
    W = wrench_cases(ext, a.leader)
    names = [n for n in W if (a.only is None or n in a.only.split(","))]; loads = []; diag = {}
    for n in names:
        f, dg = L.build_loads(W[n][a.link], mat); loads.append(f)
        diag[n] = dict(resF=np.abs(dg["resF"]).max(), resM=np.abs(dg["resM"]).max())
        tot = np.abs(f).sum() + 1e-9
        if diag[n]["resF"] > 1e-2 * tot + 0.2:        # loads lost on empty node sets (mesh too coarse for the hole pattern) or inconsistent wrench
            raise RuntimeError(f"load set of case {n} not in equilibrium: residual {dg['resF']} N (sum |f| = {tot:.1f}); {dg['n_horn']}, pocket {dg['n_pocket']}")
    res, info = L.solve(loads, mat, f"{'ld' if a.leader else 'fo'}_{a.mat}", threads=a.threads, iterative=a.iterative)
    masks = region_masks(L, W[names[0]][a.link])
    iface_pk = L.pocket_nodes(); Hh = LM.HORN[a.link]
    hole_idx = np.unique(np.concatenate([L.hole_nodes(x, z, *Hh["prongA"]) for (x, z) in Hh["holes"]]))
    out = dict(link=a.link, ext=list(ext) if isinstance(ext, tuple) else a.ext, mat=a.mat, kd=a.kd, mesh=dict(nodes=int(len(L.nodes)), tets=int(len(L.tet10)), h=a.h, hs=a.hs, hh=a.hh,
               vol_weighted_shell_frac=float(np.average(L.f, weights=np.ones_like(L.f)))), solve_s=info["seconds"], cases={})
    for n, r in zip(names, res):
        Wl = W[n][a.link]
        entry = dict(wrench=dict(T_prox=np.round(Wl["T_prox"], 0).tolist(), F_prox=np.round(Wl["F_prox"], 1).tolist(), T_dist=np.round(Wl["T_dist"], 0).tolist(),
                                 F_dist=np.round(Wl["F_dist"], 1).tolist()), servo={k: round(v, 3) for k, v in W[n]["servo_torque"].items()},
                     equilibrium_residual=diag[n], regions=summarize_step(L, r, masks, mat, a.kd), support_reaction=None if r["tot"] is None else np.round(r["tot"], 3).tolist())
        if r["U"] is not None:
            ids, U = r["U"]; idmap = {int(i): U[k] for k, i in enumerate(ids)}
            if all(int(i) in idmap for i in iface_pk) and all(int(i) in idmap for i in hole_idx):
                c1, t1, th1 = rigid_motion(L.nodes[iface_pk], np.array([idmap[int(i)] for i in iface_pk]))
                c0, t0_, th0 = rigid_motion(L.nodes[hole_idx], np.array([idmap[int(i)] for i in hole_idx]))
                entry["distal_rel_rotation_mrad"] = (1e3 * (th1 - th0)).round(3).tolist(); entry["distal_trans_mm"] = (t1 - t0_).round(4).tolist()
                Pd = np.asarray(Wl["P_dist"], float)                  # displacement of the distal axis point relative to the proximal rigid-body motion
                entry["distal_pt_rel_mm"] = ((t1 + np.cross(th1, Pd - c1)) - (t0_ + np.cross(th0, Pd - c0))).round(4).tolist()
        out["cases"][n] = entry
    d = RESULTS / "fe"; d.mkdir(parents=True, exist_ok=True)
    (d / f"{a.link}_e{ext_tag(ext)}_{a.tag}_{a.mat}{'_leader' if a.leader else ''}.json").write_text(json.dumps(out, indent=1, default=float))
    # element fields of every case for plotting (scratch)
    cen = L.nodes[L.tet4].mean(1)
    np.savez_compressed(SCRATCH / f"fields_{L.tag}_{a.mat}{'_leader' if a.leader else ''}.npz", cen=cen.astype(np.float32), names=np.array(names),
                        vm=np.array([r["st"]["vm"] for r in res], np.float32), p1=np.array([r["st"]["p1"] for r in res], np.float32),
                        szz=np.array([r["st"]["szz"] for r in res], np.float32), txz=np.array([r["st"]["txz"] for r in res], np.float32))
    print("done", a.link, a.ext, a.tag, "seconds", round(time.time() - t0), "solve", round(info["seconds"]), flush=True)
    for n in names:
        rg = out["cases"][n]["regions"]; print(n, {k: (round(v["vm_p999"], 1), round(v["p1_p999"], 1), round(v["layer_index_max"], 2)) for k, v in rg.items()}, flush=True)


if __name__ == "__main__":
    main()
