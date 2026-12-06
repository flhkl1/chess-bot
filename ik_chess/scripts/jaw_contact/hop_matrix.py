"""Hold / carry / release across piece types for one jaw-contact setting (#364). Main-native scene (the test_release_slide layout), no rail layout needed.
python hop_matrix.py TAG   (settings come from the env knobs IK_JAW_SOLREF / IK_JAW_SOLIMP / IK_JAW_MU / IK_GRIP_FORCERANGE)
For each hop (one piece alone on the board): pick, carry, place. Logs: grasp ok?, Fail phase, carry slip (change of the piece's offset from the TCP between the grasp and the instant before the jaws open),
the kick (piece xy motion from just before the open to 0.4 s after), final miss after go_home, tilt, and the contacts just before the open (count, deepest penetration, summed normal force).
Prints one 'HM {json}' line per hop."""
import sys, os, json
from pathlib import Path
import numpy as np
import chess, mujoco
ROOT = str(Path(__file__).resolve().parents[3])
sys.path.insert(0, ROOT + "/ik_chess")
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld

HOPS = [("pawn", "e2", "e4"), ("pawn", "a2", "a3"), ("pawn", "h2", "h4"), ("knight", "b1", "c3"), ("bishop", "c1", "e3"), ("rook", "a1", "a4"), ("queen", "d1", "d4"), ("king", "e1", "e2")]
PT = dict(pawn=chess.PAWN, knight=chess.KNIGHT, bishop=chess.BISHOP, rook=chess.ROOK, queen=chess.QUEEN, king=chess.KING)
only = sys.argv[1].split(",") if len(sys.argv) > 1 and sys.argv[1] != "all" else None
for kind, FROM, TO in HOPS:
    if only and kind not in only: continue
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=int(os.environ.get("HM_SEED", "5")), arm="long", offset_frac=0.0, knight_tidy=True)
    b = chess.Board(None); b.set_piece_at(chess.parse_square(FROM), chess.Piece(PT[kind], chess.WHITE))
    w.setup(b); w.reset_arms()
    k = L.robot_of_color(True)                 # white pieces belong to the robot on the white side (robot 1 in this layout); the first matrix wrongly pinned robot 0
    mo = Skills(w, k, log=None)
    name = next(n for n, v in w.where.items() if v == ("sq", FROM))
    m, d = w.m, w.d
    rb = w.meta["robots"][k]
    pg = set(int(g) for g in mo.cl.piece_g[name]); ag = set(int(g) for g in mo.cl.arm_g.tolist())
    tgt = np.asarray(L.square_xy(TO), float)
    st = {}

    def contacts():
        n = 0; pen = 0.0; fs = 0.0; f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
                n += 1; pen = max(pen, -float(c.dist)); mujoco.mj_contactForce(m, d, i, f6); fs += abs(float(f6[0]))
        return n, round(pen * 1000, 2), round(fs, 1)

    off = lambda: np.array(w.pos(name), float) - np.array(d.site_xpos[rb["site"]], float)
    _close, _open = mo._close, mo._open

    def close_w(g, rate=1.2):
        r = _close(g, rate=rate); st["off_grasp"] = off(); return r

    def open_w(g, rate=1.5):
        if "p_open" not in st:
            st["p_open"] = np.array(w.pos(name), float); st["off_open"] = off(); st["c_open"] = contacts(); st["tilt_open"] = float(w.tilt_deg(name))
        return _open(g, rate=rate)
    mo._close, mo._open = close_w, open_w
    res = dict(kind=kind, hop=FROM + TO, mu=os.environ.get("IK_JAW_MU", "0.3"), solref=os.environ.get("IK_JAW_SOLREF", ""), solimp=os.environ.get("IK_JAW_SOLIMP", ""))
    try:
        mo.pick(name, np.asarray(w.pos(name)[:2], float))
        mo.place(tgt, where=("sq", TO))
        mo.srv.wait(0.4)
        p1 = np.array(w.pos(name), float)
        mo.go_home(); mo.srv.wait(0.3)
        p2 = np.array(w.pos(name), float)
        res.update(ok=True, carry_slip_mm=round(float(np.linalg.norm(st["off_open"] - st["off_grasp"]) * 1000), 2),
                   kick_mm=round(float(np.linalg.norm(p1[:2] - st["p_open"][:2]) * 1000), 2), final_miss_mm=round(float(np.linalg.norm(p2[:2] - tgt) * 1000), 2),
                   tilt_final_deg=round(float(w.tilt_deg(name)), 1), tilt_at_open_deg=round(st["tilt_open"], 1), n_contacts=st["c_open"][0], pen_mm=st["c_open"][1], force_N=st["c_open"][2])
    except Fail as e:
        res.update(ok=False, fail=[e.phase, str(e)[:100]])
    print("HM", json.dumps(res), flush=True)
    del mo, w
    import gc; gc.collect()
