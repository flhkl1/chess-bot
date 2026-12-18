"""Where does the placement miss enter AFTER the jaws open? (#345 diagnostic; nothing in the sim is changed.)
One hop on a B-wood board at dx -170: the pawn starts on PRE, hops to FROM (untraced, go_home), then the traced hop FROM -> TO: pick, carry, place (jaws open, Skills holds 0.4 s), THEN the arm is HELD STILL for HOLD seconds
with the deferred retreat suppressed (it only runs at the next primitive), THEN go_home runs the retreat. Every control tick from the start of the put-down to the end of go_home logs the pawn's distance from the target square centre,
its displacement from where it stood in the jaws, the jaw angle, the TCP, and the contacts between the pawn and the robot (count, deepest penetration mm, summed normal force N).
Usage: python release_diag.py BOARD FROM TO PRE DY_MM [final(0/1)] [hold_s=1.0] ; env IK_NOSLIP=1 turns MuJoCo's no-slip solver on (the contact-creep artifact check of #260).
Prints RD json: the phases (open / hold / retreat), pawn error at each phase end, the movement during each, and contact stats just before the open."""
import sys, os, json, time, importlib.util as u
from pathlib import Path
import numpy as np
import chess
import mujoco
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess"); sys.path.insert(0, ROOT + "/ik_chess/scripts")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld
bi, FROM, TO, PRE, DY = int(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4], float(sys.argv[5]) / 1000.0
FINAL = len(sys.argv) > 6 and sys.argv[6] == "1"
HOLD = float(sys.argv[7]) if len(sys.argv) > 7 else 1.0
DX = -0.170
if FINAL:
    R.apply_final(R.J)
L, bd = R.rb.build(R.J, bi)
if DY:
    x, y, th = L.robots[0]; L = L.with_(robots=((x, y + (DY if bd["row"] == 1 else -DY), th),))
w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
b = chess.Board(None); b.set_piece_at(chess.parse_square(PRE), chess.Piece(chess.PAWN, chess.WHITE))
w.setup(b); w.reset_arms(); w.set_rail(0, DX)
mo = Skills(w, 0, log=None); mo.station_dx = DX; mo.clear_search = True


def fresh():
    mo.gh_bump = 0.0; mo.focus = None; mo._kind = "move"; mo.est_xy = None; mo._placed = None; mo._reach = {}


name = next(n for n, v in w.where.items() if v == ("sq", PRE))
m, d = w.m, w.d
rb = w.meta["robots"][0]
fresh(); mo.pick(name, np.asarray(w.pos(name)[:2], float)); mo.place(np.asarray(L.square_xy(FROM), float), where=("sq", FROM)); mo.go_home(); mo.srv.wait(0.5)
tgt = np.asarray(L.square_xy(TO), float)
pg = set(int(g) for g in mo.cl.piece_g[name]); ag = set(int(g) for g in mo.cl.arm_g.tolist())
rows = []; marks = {}


def contacts():
    n = 0; pen = 0.0; fsum = 0.0; f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
            n += 1; pen = max(pen, -float(c.dist)); mujoco.mj_contactForce(m, d, i, f6); fsum += abs(float(f6[0]))
    return n, pen * 1000, fsum


def hook(srv):
    p = np.array(w.pos(name), float); tcp = np.array(d.site_xpos[rb["site"]], float)
    n, pen, f = contacts()
    rows.append((float(d.time), p, tcp, float(srv.q()[5]), n, pen, f))



# --- close_diag: log the CLOSE of the traced hop (jaw q, command, pad-pawn penetration and force every tick)
fresh()
rows2 = []
def hook2(srv):
    n, pen, f = contacts()
    rows2.append((float(d.time), float(srv.q()[5]), float(srv.q_cmd[5]), n, pen, f, np.array(w.pos(name), float)))
mo.srv.hooks.append(hook2)
_close = mo._close
cl = {}
def close_wrap(g_open, rate=1.2):
    cl["t0"] = float(d.time); cl["g_open"] = float(g_open)
    g = _close(g_open, rate=rate)
    cl["t1"] = float(d.time); cl["g_hold"] = None if g is None else float(g)
    cl["pawn_after"] = np.array(w.pos(name), float)
    return g
mo._close = close_wrap
try:
    mo.pick(name, np.asarray(w.pos(name)[:2], float))
except Fail as e:
    print("CD", json.dumps(dict(fail=str(e)[:200]))); sys.exit(0)
T2 = np.array([r[0] for r in rows2])
i0 = int(np.searchsorted(T2, cl["t0"])); i1 = int(np.searchsorted(T2, cl["t1"]))
p0 = rows2[i0][6]
ser = [(round(r[0] - cl["t0"], 3), round(r[1], 4), round(r[2], 4), r[3], round(r[4], 3), round(r[5], 2), round(float(np.linalg.norm(r[6][:2] - p0[:2]) * 1000), 2), round(float((r[6][2] - p0[2]) * 1000), 2)) for r in rows2[i0:i1 + 80:4]]
gid = m.joint("gripper").id if False else None
jr = [m.jnt_range[j].tolist() for j in range(m.njnt) if m.joint(j).name.endswith("gripper")]
print("CD", json.dumps(dict(g_open=cl["g_open"], g_hold=cl["g_hold"], gap_at_hold_mm=None if cl["g_hold"] is None else round(mo.gap_of(cl["g_hold"]) * 1000, 2), gap_at_open_mm=round(mo.gap_of(cl["g_open"]) * 1000, 2),
    gap_at_minus0174_mm=round(mo.gap_of(-0.17453) * 1000, 2), joint_range=jr, kp=float(m.actuator("r0_gripper").gainprm[0]) if False else None,
    series_t_q_cmd_n_pen_mm_F=ser)))
