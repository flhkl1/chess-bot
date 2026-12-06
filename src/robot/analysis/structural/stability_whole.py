"""Whole-robot statics and stability of the long-arm SO-101 on its 250x250x12 mm base plate (issue #53, bead cb-53).

System = robot (MuJoCo ext125, 60 g king for the follower, none for the leader) + base plate.  Only EXTERNAL forces act on it:
gravity, inertial forces of the moving masses, TCP contact / hand force, table normal + friction, clamp / bolt forces.
(The shoulder spring and the servo torques are INTERNAL and enter only through the arm's motion / equilibrium.)

Robot-on-plate wrench W_a = (F_a, M_a about the pan-axis point O) comes from MuJoCo:  W_a = - cfrc_int[shoulder]  (the wrench the base exerts on
subtree(shoulder) is cfrc_int; the arm pushes back with the opposite), transported to O, plus the reaction of the servo rotors (armature).
The base body (0.147 kg) is part of the plate-side system.  World frame: x = arm direction at pan = 0 (= toward the plate FRONT edge), z up,
z = 0 at the plate top (= base-body bottom); the table is at z = -12 mm.  Pan axis O = (0.0388, 0, 0.0624) m.

Plate-side model (each tipping edge e, outward normal n, a = z x n; positive moment about a = overturning):
  SF_e = restoring moment (plate + base weight + clamp preload) / overturning moment of the arm wrench about the edge line on the table.
Clamps = dead preload F_c (total, split over 2 pads) on the plate: conservative (ignores that a stiff clamp can pull down harder).  A plate
on a square footprint can only tip about its 4 edges, so corner lines are covered by the two adjacent edges.
Sliding / torsion: linear interaction F_h/(mu N_tot) + M_z/(mu N_tot r_m) <= 1/SF; N_tot = plate+base weight - F_a,z (+clamp), r_m = mean distance
of the plate area from O (uniform pressure).  Clamp pads add (mu_table + mu_pad) F_c.  Bolts: no friction credit, pure shear.
"""
from __future__ import annotations

import itertools
import json
import sys
import time
from pathlib import Path

import numpy as np
import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import G, RESULTS, STALL_NM, SPRING_MEASURED                      # noqa: E402
import loads                                                 # noqa: E402
from loads import JOINTS, SPRING, build_model, spring_force, spring_for, spring_measured, urdf_for  # noqa: E402
import cases as _cases                                       # noqa: E402

OUT = RESULTS / "stability"
ARMATURE = 0.028                       # kg m^2, reflected rotor inertia of the MJCF 'sts3215' class (zeroed in loads.build_model)
VMAX = np.array([3.0, 2.2, 2.6, 3.4])   # rad/s   (ik_chess traj.py, pan lift elbow wrist)
AMAX = np.array([40.0, 30.0, 40.0, 60.0])
Z3 = np.zeros(4)
PLATE_T = 0.012
PLATE_A = 0.25
TAU = STALL_NM
PLATES = {"ply0.45kg": 0.45, "ply0.70kg": 0.70, "alu2.02kg": 2.025, "acrylic0.89kg": 0.89}   # 250x250x12: ply ~600 kg/m3 -> 0.45 (task said 0.7)
PRIMARY = dict(plate="ply0.45kg", offset=0.0, mu=0.3)
MU_PAD = 0.3
FC_TOTAL = 61.0
PADS = np.array([[-PLATE_A / 2 + 0.020, -0.08], [-PLATE_A / 2 + 0.020, 0.08]])   # clamp pad centres, plate-centred frame (m): 20 mm in from the REAR edge
BOLTS = np.array([[sx * 0.105, sy * 0.105] for sx in (-1, 1) for sy in (-1, 1)])  # 4x M4, 20 mm in from the edges
EDGES = {"front": (1, 0), "rear": (-1, 0), "left": (0, 1), "right": (0, -1)}
SF_STATIC, SF_DYN, SF_FAULT = 2.0, 2.0, 1.5
RMIN = 0.15      # m: contact / hand forces only for TCP at least 150 mm (horizontal) from the pan axis (folded-in poses are not board work)


# ------------------------------------------------------------------ robot side
class Arm:
    def __init__(self, payload, armature=ARMATURE, ext=125.0):
        self.ext = ext; self.spring_spec = spring_measured() if SPRING_MEASURED else spring_for(ext)
        m = self.m = build_model(self.ext, payload=payload)
        self.d = mujoco.MjData(m)
        self.dof = [int(m.joint(j).dofadr[0]) for j in JOINTS]
        self.qadr = [int(m.joint(j).qposadr[0]) for j in JOINTS]
        self.sh, self.base = m.body("shoulder").id, m.body("base").id
        self.sid = m.site("gripperframe").id
        self.jid = [int(m.body_jntadr[m.body(b).id]) for b in ("shoulder", "upper_arm", "lower_arm", "wrist")]
        self.arm_I = np.full(4, armature)
        for k in self.dof:
            m.dof_armature[k] = armature
        mujoco.mj_kinematics(m, self.d)
        self.O = self.d.xanchor[self.jid[0]].copy()
        self.base_com = self.d.xipos[self.base].copy(); self.base_mass = float(m.body_mass[self.base])
        self.jacp = np.zeros((3, m.nv))
        self.names = ("upper_arm", "lower_arm", "wrist", "gripper")

    def _spring(self):
        m, d = self.m, self.d
        F, pa, pb, _, _ = spring_force(m, d, self.spring_spec)
        for b, f, p in ((m.body(SPRING["arm_body"]).id, F, pa), (m.body(SPRING["base_body"]).id, -F, pb)):
            d.xfrc_applied[b, :3] = f; d.xfrc_applied[b, 3:] = np.cross(p - d.xipos[b], f)

    def eval(self, q, qd=Z3, qdd=Z3, spring=True, tcp_force=None):
        """-> F_a (3), M_a (3) about O (arm on base, N / N.m), joint torques tau (4, what the servos must deliver), TCP position (3)."""
        m, d = self.m, self.d
        d.qpos[:] = 0; d.qvel[:] = 0; d.qacc[:] = 0; d.xfrc_applied[:] = 0       # NB: loads.evaluate leaves roll/jaw qacc != 0 (see notes)
        d.qpos[self.qadr] = q; d.qvel[self.dof] = qd; d.qacc[self.dof] = qdd
        mujoco.mj_kinematics(m, d)
        if spring:
            self._spring()
        if tcp_force is not None:
            p = d.site_xpos[self.sid]; b = m.body("gripper").id
            d.xfrc_applied[b, :3] += tcp_force; d.xfrc_applied[b, 3:] += np.cross(p - d.xipos[b], tcp_force)
        mujoco.mj_inverse(m, d); mujoco.mj_rnePostConstraint(m, d)
        cf = d.cfrc_int[self.sh]; ref = d.subtree_com[m.body_rootid[self.sh]]
        F = -cf[3:]
        M = -(cf[:3] + np.cross(ref - self.O, cf[3:]))
        for i, j in enumerate(self.jid):                   # reaction of the servo rotors (armature) on the stators / base
            M = M - self.arm_I[i] * qdd[i] * d.xaxis[j]
        qf = np.zeros(m.nv)                  # qfrc_inverse = actuator + applied forces: the servo torque is what is left after removing the external ones
        for b in np.nonzero(np.any(d.xfrc_applied != 0, axis=1))[0]:
            mujoco.mj_applyFT(m, d, d.xfrc_applied[b, :3], d.xfrc_applied[b, 3:], d.xipos[b], int(b), qf)
        return F, M, (d.qfrc_inverse - qf)[self.dof].copy(), d.site_xpos[self.sid].copy()

    def jac(self):
        """TCP translational Jacobian (3x4); valid after eval()."""
        mujoco.mj_jacSite(self.m, self.d, self.jacp, None, self.sid)
        return self.jacp[:, self.dof].copy()

    def inertia(self):
        M = np.zeros((self.m.nv, self.m.nv)); mujoco.mj_fullM(self.m, self.d, M)
        return M[np.ix_(self.dof, self.dof)]

    def link_z_ok(self, zmin=0.02):
        """Crude geometry filter: no link joint / TCP below the plate top (called after eval)."""
        d = self.d
        return bool(all(d.xpos[self.m.body(b).id][2] >= zmin for b in self.names) and d.site_xpos[self.sid][2] >= 0.0)


def pose_grid(n=(9, 9, 9, 7), lim_deg=((110, 110), (100, 100), (96.8, 96.8), (95, 95))):
    ax = [np.deg2rad(np.linspace(-l[0], l[1], k)) for l, k in zip(lim_deg, n)]
    return np.array(list(itertools.product(*ax)))


def filter_poses(arm, Q, holdable=False, spring=True):
    keep = []
    for i, q in enumerate(Q):
        F, M, tau, _ = arm.eval(q, spring=spring)
        if arm.link_z_ok() and (not holdable or np.all(np.abs(tau[1:]) <= TAU) and abs(tau[0]) <= TAU):
            keep.append(i)
    return Q[keep]


def sphere(n=162):
    i = np.arange(n) + 0.5; phi = np.arccos(1 - 2 * i / n); th = np.pi * (1 + 5 ** 0.5) * i
    U = np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]
    axes = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], float)
    return np.vstack([axes, U])


def dir_class(U):
    """class of the force ON the arm: 'Fz+' (upward: the arm presses down on the board / the hand lifts the handle), 'Fz-' (downward: the hand presses the handle down), 'lateral'."""
    return np.where(U[:, 2] > 0.7, "Fz+", np.where(U[:, 2] < -0.7, "Fz-", "lateral"))


# ------------------------------------------------------------------ plate side
def r_mean(offset, n=60):
    """mean distance from the pan axis (plate centre shifted `offset` toward the rear) over the plate area."""
    g = (np.arange(n) + 0.5) / n * PLATE_A - PLATE_A / 2
    X, Y = np.meshgrid(g - offset, g)
    return float(np.hypot(X, Y).mean())


class Plate:
    """Plate of mass `mass` whose centre lies `offset` m behind the pan axis (offset 0.06 = pan axis 60 mm toward the front edge)."""

    def __init__(self, arm, mass, offset=0.0, mu=0.3):
        self.arm, self.mass, self.offset, self.mu = arm, mass, offset, mu
        O = arm.O
        self.zO = O[2]
        self.cx = -offset                                     # plate centre x relative to O
        # restoring (weight) point masses: (x, y, z, m) relative to O in plate coordinates; z relative to the plate top
        bc = arm.base_com - O
        self.weights = [(self.cx, 0.0, -PLATE_T / 2, mass), (bc[0], bc[1], arm.base_com[2], arm.base_mass)]
        self.W = (mass + arm.base_mass) * G
        self.rm = r_mean(offset)

    def edge_point(self, name):
        nx, ny = EDGES[name]
        return np.array([self.cx + nx * PLATE_A / 2 if nx else 0.0, ny * PLATE_A / 2 if ny else 0.0, -PLATE_T])

    def _axis(self, name):
        nx, ny = EDGES[name]
        return np.cross([0, 0, 1.0], [nx, ny, 0.0])

    def moments(self, F, M, name):
        """moments about edge line `name` (positive = overturning): (arm wrench F, M at O, weights of plate + base body)."""
        P = self.edge_point(name); a = self._axis(name)
        over = (M + np.cross(np.array([0.0, 0.0, self.zO]) - P, F)) @ a
        w = sum(float(a @ np.cross(np.array([x, y, z]) - P, [0, 0, -mm * G])) for x, y, z, mm in self.weights)
        return over, w

    def clamp_lever(self, name, pts=PADS):
        """mean inward distance of the clamp pads from the edge (m): the lever of the preload (z of pads = plate top, 12 mm above the table: no effect)."""
        P = self.edge_point(name)[:2]; nx, ny = EDGES[name]
        c = pts + np.array([self.cx, 0.0])
        return float(np.mean(-(c - P) @ np.array([nx, ny])))

    def tip(self, F, M, SF, Fc=0.0, pads=PADS):
        """per sample: min over edges of the tipping safety factor (inf if no tipping moment), arg-edge, and required total clamp preload for `SF`."""
        n = F.shape[0]
        sf = np.full((n, 4), np.inf); req = np.zeros((n, 4)); ovr = np.zeros((n, 4)); rest = np.zeros(4)
        for k, e in enumerate(EDGES):
            over, w = self.moments(F, M, e)
            lev = self.clamp_lever(e, pads); rest[k] = -w
            ovr[:, k] = over
            with np.errstate(divide="ignore", invalid="ignore"):
                sf[:, k] = np.where(over > 1e-12, (-w + Fc * lev) / over, np.inf)
            req[:, k] = np.maximum(0.0, SF * over + w) / lev
        return sf, req, ovr, rest

    def slide(self, F, M, SF, Fc=0.0):
        """combined sliding + torsion safety factor and the clamp preload required for `SF` (bisection, vectorised)."""
        mu = self.mu; Fh = np.hypot(F[:, 0], F[:, 1]); Mz = np.abs(M[:, 2])
        rpad = float(np.mean(np.hypot(PADS[:, 0] + self.cx, PADS[:, 1])))
        def sf_at(fc):
            N = self.W - F[:, 2] + fc
            cap_f = np.maximum(mu * N + MU_PAD * fc, 1e-9); cap_m = np.maximum(mu * (N - fc) * self.rm + (mu + MU_PAD) * fc * rpad, 1e-9)
            cap_f = np.where(N > 0, cap_f, 1e-9); cap_m = np.where(N > 0, cap_m, 1e-9)
            with np.errstate(divide="ignore"):
                return 1.0 / np.maximum(Fh / cap_f + Mz / cap_m, 1e-12)
        sf = sf_at(Fc)
        lo = np.zeros(len(Fh)); hi = np.full(len(Fh), 5000.0)
        ok0 = sf_at(0.0) >= SF
        for _ in range(40):
            mid = 0.5 * (lo + hi); good = sf_at(mid) >= SF
            hi = np.where(good, mid, hi); lo = np.where(good, lo, mid)
        req = np.where(ok0, 0.0, hi)
        return sf, req


LAYOUTS = {"rear2": PADS, "front2": PADS * np.array([-1, 1]), "corners4": BOLTS}      # clamp pad positions (plate-centred); rear2 = the design (20 mm in from the rear edge)


def bolt_loads(plate, F, M, SF):
    """4 bolts: tension per bolt (equal on the far pair, rigid plate pivoting about the edge) and worst shear per bolt (no friction credit)."""
    ovr = np.stack([plate.moments(F, M, e)[0] for e in EDGES], 1); best = np.zeros(len(F))
    for k, e in enumerate(EDGES):
        P = plate.edge_point(e)[:2]; nx, ny = EDGES[e]
        lev = -((BOLTS + np.array([plate.cx, 0.0]) - P) @ np.array([nx, ny]))
        far = lev > PLATE_A / 2
        best = np.maximum(best, np.maximum(0.0, SF * ovr[:, k] + plate.moments(F[:1], M[:1], e)[1]) / lev[far].sum())
    rb = float(np.mean(np.hypot(BOLTS[:, 0] + plate.cx, BOLTS[:, 1]))); Fh = np.hypot(F[:, 0], F[:, 1])
    return best, SF * (Fh / 4 + np.abs(M[:, 2]) / (4 * rb))


def summarise(plate, W, tag, SF):
    """W: dict(F, M, meta).  Worst-case numbers for free standing / 2 clamps (3 layouts) / 4 bolts at safety factor SF."""
    F, M = W["F"], W["M"]; E = list(EDGES)
    sf0, _, ovr, rest = plate.tip(F, M, SF, 0.0)
    sl0, slreq = plate.slide(F, M, SF, 0.0)
    i0 = int(np.argmin(sf0.min(1))); isl = int(np.argmin(sl0))
    need = np.maximum(0.0, SF * ovr - rest[None, :])          # extra restoring moment (N.m) about each edge beyond plate+base weight: clamp force x lever must supply it
    jn = np.unravel_index(int(np.argmax(need)), need.shape)
    out = dict(case=tag, SF_target=SF, n_samples=int(len(F)),
               free=dict(tip_SF=float(sf0.min()), tip_edge=E[int(np.argmin(sf0[i0]))], tip_pose=W["meta"][i0], slide_SF=float(sl0.min()), slide_pose=W["meta"][isl],
                         PASS=bool(sf0.min() >= SF and sl0.min() >= SF), M_extra_needed_Nm=float(need.max()), M_extra_edge=E[jn[1]], M_extra_pose=W["meta"][jn[0]]))
    for name, pads in LAYOUTS.items():
        sfc, req, _, _ = plate.tip(F, M, SF, FC_TOTAL, pads)
        slc, _ = plate.slide(F, M, SF, FC_TOTAL)
        ic = int(np.argmin(sfc.min(1))); ir = int(np.argmax(req.max(1)))
        out["clamps_" + name] = dict(Fc_total_N=FC_TOTAL, tip_SF=float(sfc.min()), tip_edge=E[int(np.argmin(sfc[ic]))], tip_pose=W["meta"][ic], slide_SF=float(slc.min()),
                                     PASS=bool(sfc.min() >= SF and slc.min() >= SF), Fc_req_tip_N=float(req.max()), Fc_req_tip_edge=E[int(np.argmax(req[ir]))],
                                     Fc_req_tip_pose=W["meta"][ir], Fc_req_slide_N=float(slreq.max()), Fc_req_N=float(max(req.max(), slreq.max())))
    T, S = bolt_loads(plate, F, M, SF); it = int(np.argmax(T)); ish = int(np.argmax(S))
    out["bolts"] = dict(axial_per_bolt_N=float(T.max()), axial_pose=W["meta"][it], shear_per_bolt_N=float(S.max()), shear_pose=W["meta"][ish])
    out["worst_wrench"] = dict(Fh_N=float(np.hypot(F[:, 0], F[:, 1]).max()), Fz_up_N=float(F[:, 2].max()), Fz_down_N=float(-F[:, 2].min()), Mz_Nm=float(np.abs(M[:, 2]).max()))
    return out


def pose_str(q, extra=""):
    return "q=[" + ",".join(f"{np.degrees(x):.0f}" for x in q) + "]deg" + extra


# ------------------------------------------------------------------ load-case datasets
class LazyMeta:
    def __init__(self, fn):
        self.fn = fn
    def __getitem__(self, i):
        return self.fn(int(i))


def _dirs(u):
    return f" u=({u[0]:+.2f},{u[1]:+.2f},{u[2]:+.2f})"


def static_data(arm, Q, spring=True):
    F = np.zeros((len(Q), 3)); M = np.zeros((len(Q), 3))
    for i, q in enumerate(Q):
        F[i], M[i], _, _ = arm.eval(q, spring=spring)
    return dict(F=F, M=M, meta=LazyMeta(lambda i: pose_str(Q[i])), info=np.c_[np.asarray(Q), np.zeros((len(Q), 4))])


def vertices(scale):
    return np.array(list(itertools.product((-1.0, 1.0), repeat=len(scale)))) * scale


def lam_max(t0, t1):
    """largest lam in [0,1] with |t0 + lam (t1 - t0)| <= TAU for every joint (t0 assumed feasible)."""
    d = t1 - t0; lam = 1.0
    for a, b in zip(t0, d):
        if b > 1e-12:
            lam = min(lam, (TAU - a) / b)
        elif b < -1e-12:
            lam = min(lam, (-TAU - a) / b)
    return max(lam, 0.0)


def dynamic_data(arm, Q, spring=True):
    """IK-player limits: qd in {0} + vertices of +-VMAX, qdd in vertices of +-AMAX.  Wrench is affine in qdd, so the box vertices are exact extremes.
    Returns commanded (lam=1) and torque-achievable (qdd scaled by lam so that every joint stays within the 2.94 N.m stall) datasets, plus the
    stall-bounded envelope (qd = 0, qdd = M^-1 (+-TAU - tau0), no AMAX) and statistics."""
    QD = np.vstack([np.zeros((1, 4)), vertices(VMAX)]); QDD = vertices(AMAX); TV = vertices(np.full(4, TAU))
    cmd, ach, stall, meta_c, meta_s = [], [], [], [], []
    nlam, ntot, ninf = 0, 0, 0
    for qi, q in enumerate(Q):
        for vi, qd in enumerate(QD):
            F0, M0, t0, _ = arm.eval(q, qd, Z3, spring)
            if np.any(np.abs(t0) > TAU):
                ninf += 1; continue
            for ai, qdd in enumerate(QDD):
                F1, M1, t1, _ = arm.eval(q, qd, qdd, spring)
                lam = lam_max(t0, t1)
                cmd.append((*F1, *M1)); ach.append((*(F0 + lam * (F1 - F0)), *(M0 + lam * (M1 - M0)))); meta_c.append((qi, vi, ai, lam))
                nlam += lam < 1.0 - 1e-9; ntot += 1
        F0, M0, t0, _ = arm.eval(q, Z3, Z3, spring); Mi = arm.inertia()
        for ti, tv in enumerate(TV):
            qdd = np.linalg.solve(Mi, tv - t0)
            F1, M1, _, _ = arm.eval(q, Z3, qdd, spring)
            stall.append((*F1, *M1)); meta_s.append((qi, ti, qdd))
    qi_of = lambda mt: np.array([[*Q[x[0]], x[1], x[2] if np.isscalar(x[2]) else 0.0, x[3] if len(x) > 3 else 0.0, 0.0] for x in mt]).reshape(-1, 8)
    mk = lambda A, mt, fn: dict(F=np.array(A)[:, :3], M=np.array(A)[:, 3:], meta=LazyMeta(fn), info=qi_of(mt))
    desc_c = lambda i: pose_str(Q[meta_c[i][0]]) + f" qd={'0' if meta_c[i][1]==0 else ''.join('+' if v>0 else '-' for v in QD[meta_c[i][1]])}VMAX qdd={''.join('+' if v>0 else '-' for v in QDD[meta_c[i][2]])}AMAX lam={meta_c[i][3]:.2f}"
    desc_s = lambda i: pose_str(Q[meta_s[i][0]]) + " qdd=" + np.array2string(meta_s[i][2], precision=0, suppress_small=True)
    return (mk(cmd, meta_c, desc_c), mk(ach, meta_c, desc_c), mk(stall, meta_s, desc_s),
            dict(n_combos=ntot, frac_amax_torque_limited=nlam / max(ntot, 1), n_velocity_states_infeasible=ninf))


def stall_data(arm, Q, U, spring=True, cap=50.0, drop_capped=True):
    """Servos at stall (|tau_i| <= 2.94) hold the TCP against a rigid obstacle: per pose, per direction u (force ON the arm), the largest force s*u the
    servos can deliver, s = min_i bound from |tau0_i - s (J^T u)_i| <= TAU (gravity and spring included), capped at `cap` N.  Poses must be statically holdable."""
    Fs, Ms, meta, cls, scap, tcp = [], [], [], [], [], []
    for qi, q in enumerate(Q):
        F0, M0, t0, p = arm.eval(q, spring=spring)
        if np.any(np.abs(t0) > TAU) or not arm.link_z_ok() or np.hypot(*(p[:2] - arm.O[:2])) < RMIN:
            continue
        g = U @ arm.jac()
        with np.errstate(divide="ignore", invalid="ignore"):
            ub = np.where(g > 1e-9, (t0 + TAU) / g, np.where(g < -1e-9, (TAU - t0) / -g, np.inf))
        s = np.minimum(ub.min(1), cap)
        Fv = s[:, None] * U
        Fs.append(F0 + Fv); Ms.append(M0 + np.cross(p - arm.O, Fv))
        meta += [(q, U[k], s[k]) for k in range(len(U))]; scap += list(s >= cap - 1e-9); tcp += [p] * len(U)
    F = np.vstack(Fs); M = np.vstack(Ms); scap = np.array(scap); tcp = np.array(tcp)
    keep = ~scap if drop_capped else np.ones(len(F), bool)      # capped = the servos never reach stall (force along the joint axes): structural, not servo-limited
    meta = [m for m, k in zip(meta, keep) if k]; F, M, tcp = F[keep], M[keep], tcp[keep]
    info = np.array([[*m[0], *m[1], m[2]] for m in meta]).reshape(-1, 8)
    return dict(F=F, M=M, info=info, meta=LazyMeta(lambda i: pose_str(meta[i][0]) + _dirs(meta[i][1]) + f" F_tcp={meta[i][2]:.1f}N"), cls=dir_class(np.array([m[1] for m in meta])),
                s=np.array([m[2] for m in meta]), tcp=tcp, frac_capped=float(np.mean(scap)))


def hand_data(arm, Q, U, force=20.0, spring=True):
    Fs, Ms, meta = [], [], []
    for q in Q:
        F0, M0, _, p = arm.eval(q, spring=spring)
        if not arm.link_z_ok() or np.hypot(*(p[:2] - arm.O[:2])) < RMIN:
            continue
        Fv = force * U
        Fs.append(F0 + Fv); Ms.append(M0 + np.cross(p - arm.O, Fv)); meta += [(q, u) for u in U]
    info = np.array([[*m[0], *m[1], 0.0] for m in meta]).reshape(-1, 8)
    return dict(F=np.vstack(Fs), M=np.vstack(Ms), info=info, meta=LazyMeta(lambda i: pose_str(meta[i][0]) + _dirs(meta[i][1])), cls=dir_class(np.array([m[1] for m in meta])))


def subset(W, mask):
    idx = np.nonzero(mask)[0]
    return dict(F=W["F"][idx], M=W["M"][idx], meta=LazyMeta(lambda i: W["meta"][idx[i]]), info=W["info"][idx])


def accel_limits(arm, Q, spring=True):
    """Torque-limited single-joint accelerations |a_i| (rad/s^2) with all four servos within 2.94 N.m (gravity + spring + inertia incl. rotor): min over the poses."""
    amin = np.full(4, np.inf); where = [None] * 4
    for q in Q:
        F0, M0, t0, _ = arm.eval(q, spring=spring)
        if np.any(np.abs(t0) > TAU):
            continue
        Mi = arm.inertia()
        for i in range(4):
            for sgn in (1, -1):
                col = sgn * Mi[:, i]; lim = np.inf
                for tj, cj in zip(t0, col):
                    if cj > 1e-12: lim = min(lim, (TAU - tj) / cj)
                    elif cj < -1e-12: lim = min(lim, (-TAU - tj) / cj)
                if lim < amin[i]:
                    amin[i] = lim; where[i] = pose_str(q) + f" sign={sgn:+d}"
    return amin, where


# ------------------------------------------------------------------ plate stiffness: 1-D Euler-Bernoulli strip on a rigid unilateral table
MATS = {"ply18": dict(E=6.0e9, sig=25e6), "ply0.45kg": dict(E=6.0e9, sig=25e6), "ply0.70kg": dict(E=6.0e9, sig=25e6), "alu2.02kg": dict(E=70e9, sig=150e6), "acrylic0.89kg": dict(E=3.0e9, sig=30e6)}


def beam(Fz, Mb, x_o, plate_name, b_eff=0.10, holds=(), foot=0.08, n=100, kt=1e9, L=PLATE_A, t=PLATE_T, mass_total=None, extra=()):
    """Strip of width b_eff along a coordinate x in [-0.125, 0.125] (plate-centred; bending axis perpendicular to x).
    Fz: vertical arm-on-plate force (N, negative = pressing down); Mb: moment (N.m) of the arm wrench about the axis perpendicular to x (positive = presses the +x
    side of the footprint down); x_o: footprint centre; holds: [(x, k_N_per_m, F0_N)] bilateral hold-downs (clamp pads: preload F0 + stiffness k; bolts F0=0).
    The table is a rigid unilateral support (penalty kt per node), the plate weight is a uniform load.  Returns lift/tilt/stress/pad forces."""
    mat = MATS[plate_name]; E = mat["E"]; EI = E * b_eff * t ** 3 / 12
    n = max(n, int(round(L / 0.0025))); dx = L / n; x = -L / 2 + dx * np.arange(n + 1); nd = 2 * (n + 1)
    Ke = EI / dx ** 3 * np.array([[12, 6 * dx, -12, 6 * dx], [6 * dx, 4 * dx ** 2, -6 * dx, 2 * dx ** 2], [-12, -6 * dx, 12, -6 * dx], [6 * dx, 2 * dx ** 2, -6 * dx, 4 * dx ** 2]])
    K0 = np.zeros((nd, nd))
    for e in range(n):
        K0[2 * e:2 * e + 4, 2 * e:2 * e + 4] += Ke
    f = np.zeros(nd)
    mass = PLATES[plate_name] * b_eff / PLATE_A if mass_total is None else mass_total      # mass of the strip (kg)
    f[0::2] -= mass * G / (n + 1)
    for xa, xb, Nld in extra:                              # extra uniformly distributed load (e.g. board + pieces), N on the strip
        sel = (x >= xa) & (x <= xb); f[0::2][sel] -= Nld / sel.sum()
    nodes = np.nonzero(np.abs(x - x_o) <= foot / 2 + 1e-9)[0]
    xi = x[nodes] - x_o; ell = foot + dx
    fn = Fz / ell * dx * np.ones(len(nodes)) - Mb * xi / (ell ** 3 / 12) * dx          # vertical nodal forces, sum = Fz, sum(-x f) = Mb
    f[2 * nodes] += fn
    hk = [(int(np.argmin(np.abs(x - xh))), k, F0) for xh, k, F0 in holds]
    for j, k, F0 in hk:
        f[2 * j] -= F0
    active = np.ones(n + 1, bool); w = np.zeros(nd)
    for _ in range(60):
        K = K0.copy()
        for j in range(n + 1):
            if active[j]:
                K[2 * j, 2 * j] += kt * dx
        for j, k, F0 in hk:
            K[2 * j, 2 * j] += k
        w = np.linalg.solve(K, f)
        new = w[0::2] < 0
        if np.array_equal(new, active):
            break
        active = new
    lift = w[0::2]; th = w[1::2]
    Mel = max(abs((Ke @ w[2 * e:2 * e + 4])[k]) for e in range(n) for k in (1, 3))
    tilt = float((lift[nodes[-1]] - lift[nodes[0]]) / (x[nodes[-1]] - x[nodes[0]]))    # mean slope over the footprint (rad, + = +x side up)
    pad = [float(F0 + k * lift[j]) for j, k, F0 in hk]
    return dict(max_lift_mm=float(lift.max() * 1e3), tilt_deg=float(np.degrees(tilt)), max_bend_Nm=float(Mel), sigma_MPa=float(6 * Mel / (b_eff * t ** 2) / 1e6),
                sigma_allow_MPa=mat["sig"] / 1e6, hold_forces_N=pad, x_mm=(x * 1e3).tolist(), lift_mm=(lift * 1e3).tolist())


def plate_tilt(arm, F, M, plate_name, Fc=FC_TOTAL, b_eff=0.10, kc=1e5, reach=0.66, holds="clamps"):
    """arm wrench (F, M at O) -> beam analysis in x (front/back) and y (left/right); tilt of the arm base and the TCP error tilt*reach."""
    Mt = M + np.cross([0, 0, -arm.O[2]], F)                  # about the plate-top point under O
    res = {}
    for ax, (Mb, name) in enumerate(((Mt[1], "x"), (-Mt[0], "y"))):
        # y-beam: moment about x; positive Mb presses +y side down:  tau_x = y*Fz  ->  Mb = -tau_x ... sign chosen so that + presses the +coordinate side
        hl = []
        if holds == "clamps":
            hl = [(PADS[0, 0], kc, Fc / 2), (PADS[1, 0], kc, Fc / 2)] if name == "x" else [(PADS[0, 1], kc, Fc / 2), (PADS[1, 1], kc, Fc / 2)]
        elif holds == "bolts":
            hl = [(-0.105, 2e6, 0.0), (0.105, 2e6, 0.0)]
        res[name] = beam(F[2], Mb, 0.0, plate_name, b_eff, hl)
    tilt = float(np.hypot(res["x"]["tilt_deg"], res["y"]["tilt_deg"]))
    return dict(tilt_deg=tilt, tcp_error_mm=float(np.radians(tilt) * reach * 1e3),
                x={k: v for k, v in res["x"].items() if k not in ("x_mm", "lift_mm")}, y={k: v for k, v in res["y"].items() if k not in ("x_mm", "lift_mm")}), res


# ------------------------------------------------------------------ driver
def configs():
    for pl, off, mu in itertools.product(PLATES, (0.0, 0.06), (0.3, 0.5)):
        yield f"{pl}|off{off*1000:.0f}mm|mu{mu}", dict(plate=pl, offset=off, mu=mu)


PRIMARY_KEY = f"{PRIMARY['plate']}|off0mm|mu0.3"


def run_cases(arm, cases):
    """cases: {name: (W, SF)} -> {name: {config: summary}} (full detail for the primary config, key numbers for the variants)."""
    res = {}
    for name, (W, SF) in cases.items():
        res[name] = {}
        for key, c in configs():
            sm = summarise(Plate(arm, PLATES[c["plate"]], c["offset"], c["mu"]), W, name, SF)
            res[name][key] = sm
        p = res[name][PRIMARY_KEY]
        print(f"  {name:28s} SF={SF}: free tip {p['free']['tip_SF']:.2f}({p['free']['tip_edge']}) slide {p['free']['slide_SF']:.2f} | rear2 61N tip {p['clamps_rear2']['tip_SF']:.2f} "
              f"Fc_req rear2 {p['clamps_rear2']['Fc_req_N']:.0f} front2 {p['clamps_front2']['Fc_req_N']:.0f} corners4 {p['clamps_corners4']['Fc_req_N']:.0f} N | bolt T {p['bolts']['axial_per_bolt_N']:.0f} N "
              f"shear {p['bolts']['shear_per_bolt_N']:.0f} N", flush=True)
    return res


def reach_scan(fol):
    import kin
    A = kin.Arm(urdf_for(fol.ext)); rows = []
    for r in range(250, 781, 20):
        q3 = kin.solve(A, float(r), 60.0, 60.0)
        if q3 is None:
            continue
        q = np.array([0.0, *q3]); F, M, tau, p = fol.eval(q)
        pl = Plate(fol, PLATES[PRIMARY["plate"]]); sf, _, _, _ = pl.tip(F[None], M[None], SF_STATIC, 0.0)
        sfc, req, _, _ = pl.tip(F[None], M[None], SF_STATIC, FC_TOTAL)
        rows.append(dict(r_mm=r, tcp_r_mm=float((p[0] - fol.O[0]) * 1e3), sf_front_free=float(sf[0, 0]), sf_front_clamps=float(sfc[0, 0]), M_over_front_Nm=float(pl.moments(F[None], M[None], "front")[0][0]),
                         torque_Nm=[float(x) for x in tau]))
    return rows


def ext_tag(ext):
    du, df = (ext, ext) if not isinstance(ext, (tuple, list)) else ext
    return f"{du:g}" if du == df else f"u{du:g}_f{df:g}"


def far_q(ext):
    r, q = _cases.far_pose(ext)
    return r, np.array([0.0, q['shoulder_lift'], q['elbow_flex'], q['wrist_flex']])


def main(ext=125.0, quick=False):
    t0 = time.time(); OUT.mkdir(parents=True, exist_ok=True)
    fol, led = Arm(0.06, ext=ext), Arm(0.0, ext=ext)
    Qs = filter_poses(fol, pose_grid((5, 5, 5, 3) if quick else (9, 9, 9, 7)))
    Qd = filter_poses(fol, pose_grid((5, 5, 5, 3) if quick else (7, 7, 7, 5)))
    U = sphere(60 if quick else 162)
    print(f"static/stall grid {len(Qs)} poses, dynamic grid {len(Qd)} poses, {len(U)} force directions", flush=True)
    rfar, far = far_q(ext)
    R = dict(ext_mm=ext, far_reach_mm=rfar, params=dict(plate_m=PLATES, FC_total_N=FC_TOTAL, pads_rear_mm=(PADS * 1e3).tolist(), bolts_mm=(BOLTS * 1e3).tolist(), mu_pad=MU_PAD, armature=ARMATURE, VMAX=VMAX.tolist(),
                         AMAX=AMAX.tolist(), tau_stall=TAU, SF=dict(static=SF_STATIC, dynamic=SF_DYN, fault=SF_FAULT), primary=PRIMARY_KEY,
                         pan_axis_world_m=fol.O.tolist(), base_mass=fol.base_mass, arm_mass_follower=float(sum(fol.m.body_mass[i] for i in range(fol.sh, fol.m.nbody))),
                         arm_mass_leader=float(sum(led.m.body_mass[i] for i in range(led.sh, led.m.nbody)))))
    # ---------------- follower
    print("FOLLOWER", flush=True)
    Wst = static_data(fol, np.vstack([Qs, far]))
    cmd, ach, stl, dstat = dynamic_data(fol, Qd)
    R["dynamic_stats"] = dstat
    SD = stall_data(fol, Qs, U); SDn = stall_data(fol, Qs, U, spring=False)
    print(f"  stall samples {len(SD['F'])}, capped fraction {SD['frac_capped']:.3f}; max servo-limited TCP force {SD['s'].max():.1f} N")
    cases = {"static": (Wst, SF_STATIC), "dyn_IK_commanded": (cmd, SF_DYN), "dyn_IK_torque_achievable": (ach, SF_DYN), "dyn_stall_bound": (stl, SF_DYN)}
    for cl in ("Fz+", "Fz-", "lateral"):
        cases[f"stall_{cl}_fault"] = (subset(SD, SD["cls"] == cl), SF_FAULT)
        cases[f"stall_{cl}_collision"] = (subset(SD, SD["cls"] == cl), SF_DYN)
    bd = (SD["cls"] == "Fz+") & (SD["tcp"][:, 2] <= 0.10) & (SD["tcp"][:, 0] - fol.O[0] >= 0.20)       # arm pressing down on the board / a piece
    cases["stall_board_press_fault"] = (subset(SD, bd), SF_FAULT)
    cases["stall_all_springOFF_fault"] = (SDn, SF_FAULT)
    R["follower"] = run_cases(fol, cases)
    # ---------------- leader
    print("LEADER", flush=True)
    Wl = static_data(led, np.vstack([Qs, far]))
    HD = hand_data(led, Qs, U, 20.0)
    cases = {"static": (Wl, SF_STATIC)}
    for cl in ("Fz+", "Fz-", "lateral"):
        cases[f"hand20N_{cl}"] = (subset(HD, HD["cls"] == cl), SF_DYN)
    R["leader"] = run_cases(led, cases)
    # ---------------- accelerations the servos can deliver
    am, aw = accel_limits(fol, Qd)
    led_a = Arm(0.06, armature=0.0, ext=ext); am0, aw0 = accel_limits(led_a, Qd)
    Fx, Mx, tx, _ = fol.eval(far); Mi = fol.inertia()
    R["accel"] = dict(AMAX=AMAX.tolist(), torque_limited_min_over_poses_with_rotor=am.tolist(), pose_with_rotor=aw, torque_limited_min_no_rotor=am0.tolist(), pose_no_rotor=aw0,
                      far_pose_diag_inertia_kgm2=np.diag(Mi).tolist(), far_pose_gravity_torque_Nm=[float(x) for x in tx])
    R["reach_scan"] = reach_scan(fol)
    wc = {"follower_static_far": (fol, *Wst_far(fol, far)),
          "follower_stall_Fz+": pick(fol, subset(SD, SD["cls"] == "Fz+")), "follower_stall_lateral": pick(fol, subset(SD, SD["cls"] == "lateral")),
          "leader_hand_Fz+": pick(led, subset(HD, HD["cls"] == "Fz+")), "leader_hand_Fz-": pick(led, subset(HD, HD["cls"] == "Fz-")),
          "leader_hand_lateral": pick(led, subset(HD, HD["cls"] == "lateral"))}
    R["plate_stiffness"], beams = stiffness(wc)
    json.dump(R, open(OUT / f"stability_whole_ext{ext_tag(ext)}.json", "w"), indent=1, default=float)
    plots(R, beams, ext)
    print(f"done in {time.time()-t0:.0f} s")
    return R


def Wst_far(fol, far):
    F, M, _, _ = fol.eval(far); return F, M, pose_str(far)


def pick(arm, W):
    i = worst_idx(arm, W); return arm, W["F"][i], W["M"][i], W["meta"][i]


def worst_idx(arm, W):
    pl = Plate(arm, PLATES[PRIMARY["plate"]])
    _, req, _, _ = pl.tip(W["F"], W["M"], 1.0, 0.0, LAYOUTS["rear2"])
    return int(np.argmax(req.max(1)))


def stiffness(wc):
    """Beam analysis for the worst-lifting wrenches (hold-down by the 2 rear clamps at 61 N, or 4 bolts), for each plate material and strip width."""
    out, beams = {}, {}
    for name, (arm, F, M, desc) in wc.items():
        out[name] = dict(pose=desc, F=F.tolist(), M=M.tolist())
        for pn in ("ply0.45kg", "alu2.02kg", "acrylic0.89kg"):
            for h in ("clamps", "bolts"):
                for b in (0.10, 0.25):
                    r, full = plate_tilt(arm, F, M, pn, b_eff=b, holds=h)
                    out[name][f"{pn}|{h}|b{int(b*1000)}"] = r
                    if pn == "ply0.45kg" and h == "clamps" and b == 0.10:
                        beams[name] = full
    return out, beams


def plots(R, beams, ext):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    ink, c1, c2, c3 = "#1f2933", "#c8553d", "#2a6f97", "#6a994e"
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8), constrained_layout=True)
    rs = R["reach_scan"]; r = [x["tcp_r_mm"] for x in rs]
    ax[0].plot(r, [x["sf_front_free"] for x in rs], "o-", color=c1, label="free standing")
    ax[0].plot(r, [x["sf_front_clamps"] for x in rs], "s-", color=c2, label="2 rear clamps, 61 N")
    ax[0].axhline(SF_STATIC, color=ink, ls="--", lw=1); ax[0].axhline(1, color=ink, lw=0.8)
    ax[0].set(xlabel="TCP reach from the pan axis (mm), z = 60 mm", ylabel="static tipping SF about the front edge", yscale="log", title="Follower, king, pan = 0, 250 mm ply 0.45 kg")
    ax[0].legend(frameon=False)
    names, fr, c4 = [], [], []
    for arm in ("follower", "leader"):
        for cs, d in R[arm].items():
            if cs.endswith("_collision") or "springOFF" in cs or cs == "dyn_IK_commanded":
                continue
            p = d[PRIMARY_KEY]; names.append(f"{arm[:3]} {cs}"); fr.append(min(p["free"]["tip_SF"], 99)); c4.append(min(p["clamps_rear2"]["tip_SF"], 99))
    y = np.arange(len(names))
    ax[1].barh(y + 0.2, fr, 0.4, color=c1, label="free"); ax[1].barh(y - 0.2, c4, 0.4, color=c2, label="2 rear clamps 61 N")
    ax[1].set_yticks(y, names, fontsize=7); ax[1].invert_yaxis(); ax[1].set(xscale="log", xlabel="min tipping SF (any edge, any pose)", xlim=(0.01, 100))
    ax[1].axvline(1, color=ink, lw=0.8); ax[1].axvline(1.5, color=ink, ls=":", lw=1); ax[1].axvline(2, color=ink, ls="--", lw=1); ax[1].legend(frameon=False, fontsize=8)
    fig.savefig(OUT / f"tipping_sf_ext{ext_tag(ext)}.png", dpi=110); plt.close(fig)
    fig, ax = plt.subplots(figsize=(7, 3.4), constrained_layout=True)
    for (nm, full), col in zip(beams.items(), (c1, c2, c3, ink, "#9c6644", "#7b2cbf")):
        ax.plot(full["x"]["x_mm"], full["x"]["lift_mm"], color=col, label=nm)
    ax.set(xlabel="x along the plate, rear (-) to front (+) (mm)", ylabel="plate lift at the table (mm)", title="12 mm ply strip (100 mm wide), 61 N rear clamps")
    ax.legend(frameon=False, fontsize=7); fig.savefig(OUT / f"plate_lift_ext{ext_tag(ext)}.png", dpi=110); plt.close(fig)


# ------------------------------------------------------------------ self checks
def self_check():
    arm = Arm(payload=0.0, armature=0.0); m, d = arm.m, arm.d
    r, q = far_q(125.0)
    F, M, tau, tcp = arm.eval(q, spring=False)
    sub = [i for i in range(m.nbody) if i >= arm.sh]                    # bodies of subtree(shoulder)
    W = sum(m.body_mass[i] for i in sub) * G
    assert np.allclose(F, [0, 0, -W], atol=1e-9), F
    Mexp = sum(np.cross(d.xipos[i] - arm.O, [0, 0, -m.body_mass[i] * G]) for i in sub)
    assert np.allclose(M, Mexp, atol=1e-9), (M, Mexp)
    # spring is internal: identical wrench with / without, different shoulder torque
    qs = np.array([0.0, 0.6, 0.4, 0.0]); Fa, Ma, taua, _ = arm.eval(qs, spring=False)       # pose with a taut spring (slack at the far-reach pose)
    F2, M2, tau2, _ = arm.eval(qs, spring=True)
    assert np.allclose(Fa, F2, atol=1e-9) and np.allclose(Ma, M2, atol=1e-9) and abs(tau2[1] - taua[1]) > 0.1, (Fa - F2, Ma - M2, taua, tau2)
    # TCP force enters the wrench as a transmitted external force
    f = np.array([1.0, -2.0, 3.0]); F3, M3, _, p = arm.eval(qs, spring=True, tcp_force=f)
    assert np.allclose(F3, F2 + f, atol=1e-9) and np.allclose(M3, M2 + np.cross(p - arm.O, f), atol=1e-9)
    # dynamic: pan torque and the vertical base moment agree (with armature)
    a2 = Arm(payload=0.06); qd = np.array([1.0, -0.5, 0.7, 0.3]); qdd = np.array([20, -10, 15, 30.0])
    F4, M4, tau4, _ = a2.eval(np.array([0.4, -0.5, 0.6, 0.2]), qd, qdd)
    assert abs(M4 @ a2.d.xaxis[a2.jid[0]] + tau4[0]) < 1e-9, (M4, tau4[0])       # pan axis points along -z in this MJCF
    # servo torque from the joint-axis moment of cfrc_int (no armature) equals the qfrc-based value, with the spring on
    Fq, Mq, tq, _ = arm.eval(qs, spring=True, tcp_force=f)
    for i, (b, j) in enumerate(zip(("shoulder", "upper_arm", "lower_arm", "wrist"), arm.jid)):
        bid = m.body(b).id; cf = d.cfrc_int[bid]; Tj = cf[:3] + np.cross(d.subtree_com[m.body_rootid[bid]] - d.xanchor[j], cf[3:])
        assert abs(Tj @ d.xaxis[j] - tq[i]) < 1e-9, (i, Tj @ d.xaxis[j], tq[i])
    # sanity of the plate model: arm stretched to the front, no payload, plate centred, base body ignored
    F, M, _, _ = arm.eval(q, spring=False)
    pl = Plate(arm, 0.45); pl.weights = pl.weights[:1]
    over_f, w_f = pl.moments(F, M, "front"); over_r, w_r = pl.moments(F, M, "rear")
    xf = pl.edge_point("front")[0]
    exp = sum(m.body_mass[i] * G * (d.xipos[i][0] - arm.O[0] - xf) for i in sub)
    assert abs(over_f - exp) < 1e-9 and over_f > 0, (over_f, exp)
    assert over_r < 0 and abs(-w_f - 0.45 * G * PLATE_A / 2) < 1e-12, (over_r, w_f)
    sf, req, _, _ = pl.tip(F[None], M[None], 1.0)
    assert np.argmin(sf[0]) == 0 and sf[0, 0] < 1, sf                                          # tips over the front edge, free standing
    print(f"self-check OK: arm stretched (r={r} mm, no payload) over-front {over_f:.3f} N.m vs restoring {-w_f:.3f} (= W_plate*0.125 = {0.45*G*0.125:.3f}); SF_front={sf[0,0]:.2f}")


if __name__ == "__main__":
    self_check()
    if "--quick" in sys.argv:
        main(quick=True)
    elif "--full" in sys.argv:
        main(float(sys.argv[sys.argv.index("--ext") + 1]) if "--ext" in sys.argv else 125.0)
