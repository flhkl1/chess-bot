import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld
exec(open(Path(__file__).parent / "t_all.py").read().split("names =")[0].split("CASES = ")[0] if False else "")
CASES = {"castle_k": ("r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/5N2/PPPP1PPP/RNBQ1RK1 b kq - 5 4", "e8g8"),
         "castle_q": ("r3kbnr/ppp1pppp/2nq4/3p1b2/3P1B2/2NQ4/PPP1PPPP/R3KBNR b KQkq - 0 1", "e8c8")}
arm = sys.argv[1]; nm = sys.argv[2]
fen, uci = CASES[nm]; b = chess.Board(fen)
L = layout_for(default_square(arm), arm, robot_white=b.turn)
w = SimWorld(L, seed=3, arm=arm, offset_frac=float(sys.argv[3]) if len(sys.argv) > 3 else 0.25); w.reset_arms()
mo = Skills(w); p = Player(w, mo, "oracle"); p.reset(b)
before = w.snapshot()
KN='b_K_0'
import types
op, ol = mo.pick, mo.place
def pick(name, xy):
    r = op(name, xy); print('PICK', name, 'king z', round(w.pos(KN)[2],3), 'xy', np.round(w.pos(KN)[:2],3)); return r
def place(xy, **kw):
    print('PLACE target', np.round(xy,3), 'held', mo.held, 'tcp', np.round(mo.kin.fk(mo.srv.q()[:5])[0],3), 'king xy', np.round(w.pos(KN)[:2],3), 'z', round(w.pos(KN)[2],3))
    r = ol(xy, **kw); print(' after place: king xy', np.round(w.pos(KN)[:2],3), 'z', round(w.pos(KN)[2],3)); return r
mo.pick, mo.place = pick, place
log=[]
state={'up':False,'rep':False}
def hook(srv):
    z=w.pos(KN)[2]; tcp=mo.kin.fk(srv.q()[:5])[0]
    d=np.linalg.norm(w.pos(KN)-tcp)
    if z>0.05: state['up']=True
    if state['up'] and z<0.04 and not state['rep']:
        state['rep']=True; print('KING DROPPED at t=%.2f z=%.3f king xy %s tcp %s dist %.3f speed %s'%(srv.t,z,np.round(w.pos(KN)[:2],3),np.round(tcp,3),d, np.round(np.abs(srv.q()[:5]-srv.q_cmd[:5]).max(),3)))
w.srv.hooks.append(hook)
T0=[None]
def hook2(srv):
    if mo.held==KN:
        if T0[0] is None: T0[0]=srv.t
        if int((srv.t-T0[0])/0.02)%12==0 and srv.t-T0[0]<2.5:
            tcp=mo.kin.fk(srv.q()[:5])[0]; print('t+%.2f g act %.3f cmd %.3f king-tcp %s king z %.3f'%(srv.t-T0[0],srv.q()[5],srv.q_cmd[5],np.round(w.pos(KN)-tcp,3),w.pos(KN)[2]))
w.srv.hooks.append(hook2)
r = p.play(b, chess.Move.from_uci(uci)); print(r.ok, r.phase, r.why)
mv = chess.Move.from_uci(uci)
for n in w.names:
    p0, t0 = before[n]; p1 = w.pos(n)
    if np.linalg.norm(p1[:2] - p0[:2]) > 0.004 or abs(w.tilt_deg(n) - t0) > 3:
        print(n, 'moved', np.round((p1 - p0) * 1000, 1), 'tilt', round(w.tilt_deg(n), 1), 'square', L.square_of_xy(p1[:2]))
print('target square', uci[2:], L.square_xy(uci[2:]))
