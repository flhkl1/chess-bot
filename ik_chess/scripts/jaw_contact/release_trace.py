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



# --- release_trace: every control tick across the jaw opening; kick vector in the gripper (TCP site) frame, pawn tilt/height, net contact force on the pawn per jaw body in the gripper frame
fresh()
mo.pick(name, np.asarray(w.pos(name)[:2], float))
_open = mo._open
tr = []; st = {"on": False, "R": None, "p0": None}
bn = lambda g: m.body(int(m.geom_bodyid[g])).name
def hook4(srv):
    if not st["on"]: return
    R = st["R"]; p = np.array(w.pos(name), float)
    F = {}
    for i in range(d.ncon):
        c = d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
            f6 = np.zeros(6); mujoco.mj_contactForce(m, d, i, f6)
            fw = np.asarray(c.frame[:3]).reshape(3) * f6[0]       # force on geom2 along the normal (geom1 -> geom2)
            fw_on_pawn = fw if g2 in pg else -fw
            b = bn(g1 if g2 in pg else g2)
            F[b] = F.get(b, np.zeros(3)) + R.T @ fw_on_pawn
    tr.append(dict(t=round(float(d.time) - st["t0"], 4), q=round(float(srv.q()[5]), 4), dp=[round(float(x), 2) for x in (R.T @ (p - st["p0"])) * 1000], z=round(float((p[2] - L.board_top) * 1000), 2),
                   tilt=round(float(w.tilt_deg(name)), 2), F={k: [round(float(x), 2) for x in v] for k, v in F.items()}))
mo.srv.hooks.append(hook4)
def open_wrap(g, rate=1.5):
    if not st["on"]:
        st.update(on=True, t0=float(d.time), R=np.array(d.site_xmat[rb["site"]], float).reshape(3, 3), p0=np.array(w.pos(name), float))
    return _open(g, rate=rate)
mo._open = open_wrap
try:
    mo.place(tgt, where=("sq", TO))
except Fail as e:
    print("RT", json.dumps(dict(fail=str(e)[:200]))); sys.exit(0)
mo.srv.wait(0.3)
print("RT", json.dumps(dict(err_final_mm=round(float(np.linalg.norm(np.array(w.pos(name))[:2] - tgt) * 1000), 2), n=len(tr), trace=tr[:130])))
