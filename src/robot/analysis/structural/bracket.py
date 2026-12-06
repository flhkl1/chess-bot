"""FE of the shoulder bracket (Rotation_Pitch with the printed spring post, print-kit branch print-kit-springs) under the shoulder-joint reaction,
the spring base-hook force and its own weight.

Geometry: stl/springs/Rotation_Pitch_SO101_springpost.stl in its print orientation (layers along z). The assembled (world, q=0) mesh of the print kit gives the
rigid transform print -> world (48-rotation + ICP fit, median error < 0.5 mm): world = R p + t. Loads are computed in MuJoCo world coordinates and mapped
into the print frame. Supports: the pan-servo-horn flange (bottom face, within 25 mm of the pan axis), fixed. The lift servo sits in the pocket; the joint
wrench goes into the pocket lining (rigid distribution), the spring force into the post pin region.

  python bracket.py --du 140 --df 150 [--vox 1.5]
"""
from __future__ import annotations

import argparse
import json
import pickle
import time

import mujoco
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

import cases as C
import fe
import link_model as LM
import mesh as MS
from pathlib import Path
from common import ARMS, MAT, RESULTS, SCRATCH, SPRING_MEASURED, _kit_file
from loads import JOINTS, SPRING, State, build_model, evaluate, spring_for, spring_measured

PAN_XY = (38.8353, 0.0)
SERVO_IN_SHOULDER = ((-0.0303992, 0.000422241, -0.0417), (0.5, 0.5, 0.5, -0.5))


def regen_alignment():
    """Print -> world rigid transform of the springpost bracket (world = R p + t), regenerated from the kit's own two STLs (print orientation and assembled world orientation) with
    the 24 proper rotations of the axes followed by ICP; cached in SCRATCH/rp_align.npz (a 12-number result: the script makes it again whenever it is missing)."""
    import itertools
    pr = trimesh.load(_kit_file("stl/springs/Rotation_Pitch_SO101_springpost.stl")); wd = trimesh.load(_kit_file("stl/springs/world/Rotation_Pitch_SO101_springpost_world.stl"))
    best = None
    for perm in itertools.permutations(range(3)):
        for sg in itertools.product((1, -1), repeat=3):
            Rm = np.zeros((3, 3))
            for i in range(3):
                Rm[i, perm[i]] = sg[i]
            if np.linalg.det(Rm) < 0:
                continue
            T0 = np.eye(4); T0[:3, :3] = Rm; T0[:3, 3] = wd.centroid - Rm @ pr.centroid
            T, _, cost = trimesh.registration.icp(pr.sample(8000), wd, initial=T0, max_iterations=60, reflection=False, scale=False)
            if best is None or cost < best[0]:
                best = (cost, T)
    cost, T = best
    d = trimesh.proximity.ProximityQuery(wd).signed_distance(pr.sample(4000) @ T[:3, :3].T + T[:3, 3])
    print(f"alignment: cost {cost:.3f}, median |distance| {np.median(np.abs(d)):.2f} mm, 95 % {np.percentile(np.abs(d), 95):.2f} mm", flush=True)
    assert np.median(np.abs(d)) < 0.5, "alignment of the bracket failed"
    np.savez(SCRATCH / "rp_align.npz", R=T[:3, :3], t=T[:3, 3])


def frame_of(print_stl, world_stl, name):
    """Print -> world rigid transform of a bracket variant (same vertices in both files), cached as SCRATCH/align_<name>.npz."""
    f = SCRATCH / f"align_{name}.npz"
    if not f.exists():
        import itertools
        pr = trimesh.load(print_stl); wd = trimesh.load(world_stl); best = None
        for perm in itertools.permutations(range(3)):
            for sg in itertools.product((1, -1), repeat=3):
                Rm = np.zeros((3, 3))
                for i in range(3):
                    Rm[i, perm[i]] = sg[i]
                if np.linalg.det(Rm) < 0:
                    continue
                T0 = np.eye(4); T0[:3, :3] = Rm; T0[:3, 3] = wd.centroid - Rm @ pr.centroid
                T, _, cost = trimesh.registration.icp(pr.sample(8000), wd, initial=T0, max_iterations=60, reflection=False, scale=False)
                if best is None or cost < best[0]:
                    best = (cost, T)
        T = best[1]
        d = trimesh.proximity.ProximityQuery(wd).signed_distance(pr.sample(3000) @ T[:3, :3].T + T[:3, 3]); assert np.median(np.abs(d)) < 0.5, "alignment failed"
        np.savez(f, R=T[:3, :3], t=T[:3, 3])
    z = np.load(f); return z["R"], z["t"]


def frame():
    if not (SCRATCH / "rp_align.npz").exists():
        regen_alignment()
    z = np.load(SCRATCH / "rp_align.npz")
    return z["R"], z["t"]                       # world = R p + t


class Bracket(LM.LinkModel):
    def __init__(self, h=6.0, hs=3.0, vox_pitch=None, tag="b", stl=None, world_stl=None):
        self.link = "bracket"; self.build_y_below_x = None; self.vox = vox_pitch; self.stl = stl or _kit_file("stl/springs/Rotation_Pitch_SO101_springpost.stl")
        self.tag = f"bracket_{tag}" + (f"_vox{vox_pitch:g}" if vox_pitch else "")
        cf = SCRATCH / f"mesh_{self.tag}.pkl"
        if cf.exists():
            d = pickle.load(open(cf, "rb"))
        else:
            if vox_pitch:
                import vox
                V = vox.voxel_mesh(self.stl, vox_pitch); M = dict(nodes=V["nodes"], tet4=V["hex8"], tet10=V["hex8"])
            else:
                M = MS.mesh_stl(self.stl, h, h_surface=hs)
            d = dict(M=M, f=MS.shell_fraction(self.stl, M["nodes"], M["tet4"])); pickle.dump(d, open(cf, "wb"))
        self._setup(d); self.R, self.t = frame_of(stl, world_stl, tag) if world_stl else frame()

    def iface_nodes(self):
        return self.support_nodes()

    def to_print_pt(self, w):
        return (np.asarray(w) - self.t) @ self.R            # R^T (w - t)

    def to_print_vec(self, v):
        return np.asarray(v) @ self.R

    def servo_nodes(self, m, d):
        sv = trimesh.load(ARMS / "assets/sts3215_03a_v1_lp.stl"); pos, q = SERVO_IN_SHOULDER
        Rl = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix(); b = m.body("shoulder").id
        w = ((sv.vertices @ Rl.T) + pos) @ d.xmat[b].reshape(3, 3).T + d.xpos[b]
        p = self.to_print_pt(w * 1000.0)
        S = trimesh.Trimesh(p, sv.faces, process=False)
        dist, _ = cKDTree(S.sample(300000)).query(self.nodes[self.bnodes])
        return self.bnodes[dist < (0.9 * self.vox if self.vox else 0.7)]

    def support_nodes(self):
        wpts = self.nodes @ self.R.T + self.t
        sel = self.boundary_node & (wpts[:, 2] < wpts[:, 2].min() + 2.0) & (np.hypot(wpts[:, 0] - PAN_XY[0] * 1.0, wpts[:, 1] - PAN_XY[1]) < 25.0)
        return np.where(sel)[0]

    def supports(self):
        idx = self.support_nodes()
        return [(int(n), dd) for n in idx for dd in (1, 2, 3)], tuple(idx[:3])


CLEVIS = False          # redesign B: the spring force enters through the bolt holes of the two cheeks, not through a cantilever boss


def pin_nodes(B, Pw, Pp):
    if CLEVIS:
        wn = B.nodes @ B.R.T + B.t
        sel = B.boundary_node & (np.hypot(wn[:, 0] - Pw[0], wn[:, 2] - Pw[2]) <= 4.5) & (np.abs(wn[:, 1]) >= 8.0) & (np.abs(wn[:, 1]) <= 15.0)
        return np.where(sel)[0]
    return np.where(B.boundary_node & (np.linalg.norm(B.nodes - Pp, axis=1) < 9.0))[0]


PIN_OVERRIDE = None     # world mm: the base pin of a redesign variant (the force line stays the sim's)
SHIFT_MM = 0.0          # pin moved back by this much (spring fix A, #138): the force is applied at the displaced pin


def sheared_stl(shift_mm):
    """Print-frame STL of the springpost bracket with the strut leaning back so that the spring pin ends up shift_mm farther back (world -x): a smooth shear x -= shift * w(x, z) with
    w = clip((30 - x) / 10) * clip((z - 90) / 40) in world mm (only the strut, behind x = 30 and above the body at z = 90; the new junction is the transition zone z 90-130)."""
    R, t = frame()
    m = trimesh.load(_kit_file("stl/springs/Rotation_Pitch_SO101_springpost.stl"))
    w = m.vertices @ R.T + t
    wt = np.clip((30.0 - w[:, 0]) / 10.0, 0, 1) * np.clip((w[:, 2] - 90.0) / 40.0, 0, 1)
    w[:, 0] -= shift_mm * wt
    m.vertices = (w - t) @ R
    out = SCRATCH / "stl" / f"rp_shift{shift_mm:g}.stl"; out.parent.mkdir(parents=True, exist_ok=True); m.export(out)
    return out


def reaction_loads(ext, st: State, extra_spring_N=None):
    """World wrench on the bracket: -cfrc_int(upper_arm) about the lift axis point + the spring base reaction at the base hook + own weight.
    Returns dict(F_arm, T_arm, P_lift, F_spring, P_base, weight) in N, N.mm, mm (world)."""
    m = build_model(ext); d = mujoco.MjData(m); sp = spring_measured() if SPRING_MEASURED else spring_for(ext)
    o = evaluate(m, d, st, sp)
    b = m.body("upper_arm").id; jid = m.body_jntadr[b]; pj = d.xanchor[jid].copy()
    cf = d.cfrc_int[b]; ref = d.subtree_com[m.body_rootid[b]]
    F = cf[3:].copy(); T = cf[:3] + np.cross(ref - pj, cf[3:])
    out = dict(F_arm=-F, T_arm=-T * 1000.0, P_lift=pj * 1000.0, servo=o["servo_torque"])
    if st.spring:
        Fs, pa, pb, L, Tn = (lambda r: r)(__import__("loads").spring_force(m, d, sp))
        out.update(F_spring=-Fs, P_base=(pb * 1000.0 + np.array([-SHIFT_MM, 0.0, 0.0])) if PIN_OVERRIDE is None else PIN_OVERRIDE.copy(), spring_N=Tn, spring_len=L)
    out["m"] = m; out["d"] = d
    return out, d


def run(a):
    mat = MAT["PLA"]; ext = (a.du, a.df)
    global SHIFT_MM
    SHIFT_MM = float(a.shift)
    global PIN_OVERRIDE, CLEVIS
    CLEVIS = bool(a.clevis)
    PIN_OVERRIDE = None if a.pin is None else np.array(a.pin, float)
    B = Bracket(vox_pitch=a.vox, tag=a.tag + (f"_shift{SHIFT_MM:g}" if SHIFT_MM else "") + ("_spm" if SPRING_MEASURED else ""),
                stl=(Path(a.stl) if a.stl else (sheared_stl(SHIFT_MM) if SHIFT_MM else None)), world_stl=(Path(a.world_stl) if a.world_stl else None))
    r, qf = C.far_pose(ext)
    cases = {}
    cases["operating_far_spring"] = State(q=qf, spring=True)
    cases["operating_far_nospring"] = State(q=qf, spring=False)
    c = C.Ctx(ext)
    for x in C.blocked_tcp(c, qf, True):
        cases[f"stall_{x['name']}"] = x["state"]
    # spring force over the lift range (elbow, wrist 0): working maximum within +-60 deg and at the hard stops
    mm = build_model(ext); dd = mujoco.MjData(mm); spp = spring_measured() if SPRING_MEASURED else spring_for(ext); best = (0, 0, 0)
    for deg in range(-100, 101, 5):
        o = evaluate(mm, dd, State(q=dict(shoulder_lift=np.deg2rad(deg), elbow_flex=0.0, wrist_flex=0.0), spring=True), spp)
        fN = o["spring_force_N"]
        if abs(deg) <= 60 and fN > best[0]:
            best = (fN, deg, 0)
        if abs(deg) == 100:
            cases[f"spring_hardstop_lift{deg}"] = State(q=dict(shoulder_lift=np.deg2rad(deg), elbow_flex=0.0, wrist_flex=0.0), spring=True)
    cases[f"spring_working_max_lift{best[1]}"] = State(q=dict(shoulder_lift=np.deg2rad(best[1]), elbow_flex=0.0, wrist_flex=0.0), spring=True)
    wk = f"spring_working_max_lift{best[1]}"
    loads = []; meta = {}
    for name, st in cases.items():
        w, d = reaction_loads(ext, st); m = w.pop("m"); w.pop("d")
        f = np.zeros((len(B.nodes), 3))
        pk = B.servo_nodes(m, d)
        P_l = B.to_print_pt(w["P_lift"]); Fv = B.to_print_vec(w["F_arm"]); Tv = B.to_print_vec(w["T_arm"])
        f[pk] += B.rigid(B.nodes[pk], np.maximum(B.node_area[pk], 1e-9), P_l, Fv, Tv)
        if "F_spring" in w:
            Pb = B.to_print_pt(w["P_base"]); Fb = B.to_print_vec(w["F_spring"])
            idx = pin_nodes(B, w["P_base"], Pb)
            if len(idx):
                f[idx] += B.rigid(B.nodes[idx], np.maximum(B.node_area[idx], 1e-9), Pb, Fb, np.zeros(3))
            meta.setdefault(name, {})["n_spring_nodes"] = int(len(idx))
        loads.append(f)
        meta.setdefault(name, {}).update(n_pocket=int(len(pk)), spring_N=w.get("spring_N"), servo={k: round(v, 3) for k, v in w["servo"].items()},
                                         F_arm=np.round(w["F_arm"], 1).tolist(), T_arm=np.round(w["T_arm"], 0).tolist())
    # design load: 100 N on the post pin along the spring line at the working end
    w, d = reaction_loads(ext, cases[wk]); m = w.pop("m"); w.pop("d")
    Pb = B.to_print_pt(w["P_base"]); Fb = B.to_print_vec(w["F_spring"]); Fb = Fb / np.linalg.norm(Fb) * 100.0
    f = np.zeros((len(B.nodes), 3)); idx = pin_nodes(B, w["P_base"], Pb)
    f[idx] += B.rigid(B.nodes[idx], np.maximum(B.node_area[idx], 1e-9), Pb, Fb, np.zeros(3)); loads.append(f); names = list(cases) + ["spring_design_100N"]
    res, info = B.solve(loads, mat, "bracket", threads=a.threads, full_u=(0,))
    # regions (print frame): spring post / strut = boundary nodes... use world position: x < 20 and z > 70 (behind the pitch flange)
    cen = B.nodes[B.tet4].mean(1); wc = cen @ B.R.T + B.t
    post = (wc[:, 0] < 20.0) & (wc[:, 2] > 70.0); flange = wc[:, 2] < wc[:, 2].min() + 8.0; rest = ~(post | flange)
    out = dict(mesh=dict(nodes=int(len(B.nodes)), elems=int(len(B.tet10))), cases={})
    for n, rr in zip(names, res):
        st = rr["st"]; ent = dict(meta.get(n, {}))
        ent["regions"] = {}
        for rn, mk in (("spring_post_and_strut", post), ("strut_all", (wc[:, 2] > 76.0) & (wc[:, 0] < 57.0)), ("pan_flange", flange), ("body_and_servo_pocket", rest)):
            dd = {}
            for key in ("vm", "p1", "szz", "txz", "tyz"):
                v = st[key][mk]; dd[key + "_p999"] = float(np.percentile(v, 99.9)); dd[key + "_max"] = float(v.max())
            al = mat["sy_z_nom"] * 0.5; tz = mat["tau_z_nom"] * 0.5
            dd["layer_index_max"] = float(np.sqrt((np.maximum(st["szz"][mk], 0) / al) ** 2 + (np.maximum(st["txz"][mk], st["tyz"][mk]) / tz) ** 2).max())
            dd["sf_inplane_p1"] = float(mat["sy_xy"] / max(dd["p1_p999"], 1e-9)); dd["sf_layer"] = float(1 / max(dd["layer_index_max"], 1e-9))
            ent["regions"][rn] = dd
        ent["support_reaction"] = None if rr["tot"] is None else np.round(rr["tot"], 2).tolist()
        out["cases"][n] = ent
    (RESULTS / "fe").mkdir(parents=True, exist_ok=True)
    (RESULTS / "fe" / f"bracket_e{a.du:g}_{a.df:g}_{a.tag}{'_shift%g' % SHIFT_MM if SHIFT_MM else ''}{'_spm' if SPRING_MEASURED else ''}.json").write_text(json.dumps(out, indent=1, default=float))
    for n in names:
        print(n, {k: (round(v["p1_p999"], 1), round(v["sf_inplane_p1"], 1), round(v["sf_layer"], 1)) for k, v in out["cases"][n]["regions"].items()}, flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--du", type=float, default=140); ap.add_argument("--df", type=float, default=150)
    ap.add_argument("--vox", type=float, default=None); ap.add_argument("--tag", default="b"); ap.add_argument("--stl", default=None, help="variant print-orientation STL (redesign)"); ap.add_argument("--world-stl", default=None); ap.add_argument("--clevis", action="store_true"); ap.add_argument("--pin", type=float, nargs=3, default=None, help="world mm of the base spring pin (overrides the sim anchor)"); ap.add_argument("--shift", type=float, default=0.0, help="spring fix A: pin moved back by this many mm (strut sheared)"); ap.add_argument("--threads", type=int, default=3)
    run(ap.parse_args())
