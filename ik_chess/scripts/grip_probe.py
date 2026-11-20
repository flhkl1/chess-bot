"""Measured slip capacity of the pinch (not computed from the squeeze): grasp a piece (oracle perception), let the hold settle, then ramp an external force on the piece
(data.xfrc_applied at its centre of mass) along one of six directions of the GRIPPER frame (+-closing axis x, +-pad-face axis y, +-approach axis = toward the tips) with the arm held still,
and take the force at which the piece first moves more than 1 mm (or turns more than 3 deg) relative to the gripper. a_slip = F / m  (extra acceleration on top of gravity at the hold pose).
Also logs, per piece, every pad contact: the normal's angle theta to the closing axis, the normal force, the contact count.
python scripts/grip_probe.py --out table_mu0.3.json   (mu = IK_JAW_MU / scene.jaw_mu()); the law reads the merged table (timelaw.slip_table)."""
import argparse, json, sys, time
from pathlib import Path
import chess, mujoco
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.scene import jaw_mu
from ik_chess.world import SimWorld

ap = argparse.ArgumentParser()
ap.add_argument("--out", default=None)
ap.add_argument("--pieces", default="e2,a1,e1,d1,g1,c1")
ap.add_argument("--g-hold", type=float, default=None, help="override the hold command of the gripper joint (rad) after the grasp, e.g. 0.141 = the ply-26 castle replay (job 2962)")
ap.add_argument("--gh-bias", type=float, default=0.0, help="grasp height bias (m): -0.016 = the castle rook's _relocate_low grasp on the flared base; the table row is then named <type>_low")
a = ap.parse_args()
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "oracle")
b = chess.Board()
pl.reset(b)
G = 9.81
mu = jaw_mu()
DIRS = {"close": 0, "face": 1, "tips": 2}
table = {}
T_WALL0, T_SIM0 = time.time(), w.srv.t


def frame(mo):
    R = w.d.xmat[mo.rb["gbody"]].reshape(3, 3)
    return R


def rel(mo, name):
    R = frame(mo)
    p = w.d.site_xpos[mo.rb["site"]]
    return R.T @ (w.pos(name) - p), R.T @ w.mat(name)


for sq in a.pieces.split(","):
    name = pl.sq2name[sq]
    k = pl.robot_for(b.piece_at(chess.parse_square(sq)).color)
    mo = mos[k]
    mo.gh_bias = a.gh_bias
    mo.pick(name, w.pos(name)[:2])
    for _ in range(int(1.0 / mo.srv.dt)):
        mo.srv.tick(mo.srv.q_cmd)
    if a.g_hold is not None:
        qh = mo.srv.q_cmd.copy()
        qh[5] = a.g_hold
        for _ in range(int(1.0 / mo.srv.dt)):
            mo.srv.tick(qh)
    ia = mo.rb["act"][5]
    hold_log = dict(g_hold_planned=float(mo.grasp_plan["g_hold"]), ctrl_target=float(w.d.ctrl[ia]), q_cmd=float(mo.srv.q_cmd[5]), actuator_force=float(w.d.actuator_force[ia]),
                    jaw_qpos=float(mo.srv.q()[5]), jaw_gap_mm=float(mo.gap_of(mo.srv.q()[5]) * 1000))
    typ = mo.spec(name)[0] + ("_low" if a.gh_bias < -0.008 else "")
    m = float(w.m.body_mass[w.bid[name]])
    R = frame(mo)
    gs = set(int(g) for g in mo.cl.piece_g[name])
    cons = []
    f6 = np.zeros(6)
    for i in range(w.d.ncon):
        c = w.d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if g1 in gs or g2 in gs:
            o = g2 if g1 in gs else g1
            if o in gs:
                continue
            bn = w.m.body(w.m.geom_bodyid[o]).name
            if "jaw" in bn or "gripper" in bn:
                mujoco.mj_contactForce(w.m, w.d, i, f6)
                n = np.asarray(c.frame[:3])
                cons.append((bn.split("_")[0] if "moving" not in bn else "moving", float(f6[0]), float(np.degrees(np.arccos(np.clip(abs(n @ R[:, 0]), 0, 1))))))
    n_flat = sum(c[1] for c in cons if c[2] < 5.0)
    n_all = sum(c[1] for c in cons)
    snap = mujoco.MjData(w.m)
    mujoco.mj_copyData(snap, w.m, w.d)
    qc = mo.srv.q_cmd.copy()
    p0, M0 = rel(mo, name)
    # control run: the same ticks with NO external force. The hold creeps by itself (the g010 rook crept > 1 mm before it let go); the ramp is judged against this
    # trajectory step by step (offset and turn relative to the control at the same elapsed time), so only the effect of the applied force counts.
    mujoco.mj_copyData(w.d, w.m, snap)
    mo.srv.q_cmd = qc.copy()
    ctrl = []
    for _ in range(60):
        for _ in range(int(0.12 / mo.srv.dt)):
            mo.srv.tick(qc)
        ctrl.append(rel(mo, name))
    creep_mm = float(np.linalg.norm(ctrl[-1][0] - p0) * 1000)
    res = {}
    for dn, ax in DIRS.items():
        vals = []
        for sgn in (1, -1):
            mujoco.mj_copyData(w.d, w.m, snap)
            mo.srv.q_cmd = qc.copy()
            d_w = sgn * (-R[:, 2] if ax == 2 else R[:, ax])
            F, hit, step = 0.25 * m * G, None, 0
            while F < 80 * m * G and step < len(ctrl):
                w.d.xfrc_applied[w.bid[name], :3] = F * d_w
                for _ in range(int(0.12 / mo.srv.dt)):
                    mo.srv.tick(qc)
                p1, M1 = rel(mo, name)
                rot = np.degrees(np.arccos(np.clip((np.trace(M0.T @ M1) - 1) / 2, -1, 1)))
                pc, Mc = ctrl[step]
                rot = np.degrees(np.arccos(np.clip((np.trace(Mc.T @ M1) - 1) / 2, -1, 1)))
                step += 1
                if np.linalg.norm(p1 - pc) > 0.001 or rot > 3.0:
                    hit = F
                    break
                F *= 1.12
            w.d.xfrc_applied[:] = 0
            vals.append(None if hit is None else hit / m)
        res[dn] = vals
    mujoco.mj_copyData(w.d, w.m, snap)
    w.d.xfrc_applied[:] = 0
    tabl = {d: (min(v for v in vs if v is not None) if any(v is not None for v in vs) else None) for d, vs in res.items()}
    coul = None if n_flat <= 0 else max(0.0, (mu * n_flat) / m - G)        # Coulomb along the jaw axis: friction mu * (sum of flat-contact normals over BOTH pads) vs m (a + g); sum already counts both pads
    table[typ] = dict(hold=hold_log, n_flat=n_flat, n_all=n_all, coulomb_a=coul, mass=m, a_slip=tabl, creep_mm_per_7s=creep_mm, signed=res, contacts=cons)
    print(f"HOLD {hold_log} " + f"mu {mu} {sq} {typ:9s} {m*1000:.1f} g  a_slip m/s2 (+/-): " + "  ".join(f"{d} {vs[0] if vs[0] is None else round(vs[0], 1)}/{vs[1] if vs[1] is None else round(vs[1], 1)}" for d, vs in res.items())
          + f"  creep {creep_mm:.2f} mm/7 s  sumN(all) {n_all:.1f} sumN(theta<5) {n_flat:.1f} N  Coulomb a = mu sumN/m - g = {coul if coul is None else round(coul, 1)} m/s2 | contacts {len(cons)}: " + ", ".join(f"{c[0]} N={c[1]:.1f} theta={c[2]:.0f}deg" for c in cons[:8]), flush=True)
    mo._open(mo.grasp_plan["g_open"])
    mo.held = None
    mo.go_home()
    w.setup(b)
    pl.reset(b)
    for m_ in mos:
        m_.held = None
rtf = (w.srv.t - T_SIM0) / max(time.time() - T_WALL0, 1e-9)
print(f"realtime factor (sim s per wall s, whole probe incl. planning): {rtf:.2f}  IK_NOSLIP={__import__('os').environ.get('IK_NOSLIP', '0')} IK_IMPRATIO={__import__('os').environ.get('IK_IMPRATIO', '10')}", flush=True)
if a.out:
    json.dump({str(mu): table}, open(a.out, "w"), indent=1, default=float)
