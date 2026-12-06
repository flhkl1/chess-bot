"""Tall pieces (queen, king, bishop) in the grip (#364). python tall_matrix.py SCENE [kinds=queen,king,bishop]   SCENE a = main-native long arm, polyhaven_staunton set (the test_release_slide layout);
SCENE b = the scorecard's stock arm on team27 with the measured set (the game of ply 35). Contact/friction come from the env knobs (IK_JAW_MU, IK_JAW_SOLIMP, IK_MJ_MEMORY); TM_TABLE=1 (scene a only) sets the #217 table heights
(polyhaven bishop/king/queen 30 mm, rook 26 mm, TCP above the piece base) in place of main's profile-rule heights. One piece alone on the board per hop, fresh world per hop.
Per hop (prints 'TM json'): ok / Fail; tilt of the piece (world, deg) at the apex of the carry, at the instant before the jaws open, and after go_home; the in-grasp rotation (angle the piece's vertical axis has turned in the gripper frame since
the jaws closed) at the apex and before the open; the kick; the final miss; the grasp height used (mm)."""
import sys, os, json, gc, importlib.util as u
from pathlib import Path
import numpy as np, chess, mujoco
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "ik_chess/scripts"))
SCENE = sys.argv[1]; KINDS = sys.argv[2].split(",") if len(sys.argv) > 2 else ["queen", "king", "bishop"]
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills, Fail, GRASP_H
from ik_chess.world import SimWorld
from ik_chess import arm as A
PT = dict(pawn=chess.PAWN, knight=chess.KNIGHT, bishop=chess.BISHOP, rook=chess.ROOK, queen=chess.QUEEN, king=chess.KING)
HOPS = dict(queen=[("c2", "b1"), ("b1", "h7"), ("d1", "d4"), ("e2", "e6"), ("a3", "d6"), ("h1", "h5")],
            king=[("e1", "e2"), ("d4", "d5"), ("g3", "g4"), ("b2", "b3"), ("f6", "f7"), ("a1", "a2")],
            bishop=[("c1", "e3"), ("f1", "c4"), ("a3", "d6"), ("h2", "f4"), ("d4", "g7"), ("b2", "e5")])
TABLE = dict(bishop=0.030, king=0.030, queen=0.030, rook=0.026)          # #217 (sim-grasp-table) polyhaven_staunton, mm -> m
if SCENE == "b":
    sp = u.spec_from_file_location("sc", ROOT / "ik_chess/scripts/scorecard.py"); sc = u.module_from_spec(sp); sys.modules["sc"] = sc; sp.loader.exec_module(sc)
    A.LO[3] += np.deg2rad(sc.MC.WRIST_MARGIN_DEG); A.HI[3] -= np.deg2rad(sc.MC.WRIST_MARGIN_DEG)


def build():
    if SCENE == "a":
        L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
        return L, dict(arm="long")
    wrist = sc.default_wrist("stock"); pset = sc.MC.resolve_set("measured"); near = sc.NEAR_GAP[("stock", "team27")]
    riser = sc.RISER_MM.get(("stock", "team27"), 5.5) * 1e-3
    return sc.make_layout("stock", "team27", pset, near, riser, wrist), dict(arm=sc.MC.ARMS["stock"])


def pose_up(w, name):
    return np.array(w.d.xmat[w.bid[name]], float).reshape(3, 3)[:, 2]


for kind in KINDS:
    for FROM, TO in HOPS[kind]:
        if os.environ.get('TM_ONLY') and (kind + ':' + FROM + TO) not in os.environ['TM_ONLY'].split(','):
            continue
        L, kw = build()
        w = SimWorld(L, seed=1, offset_frac=0.0, knight_tidy=True, **kw)
        b = chess.Board(None); b.set_piece_at(chess.parse_square(FROM), chess.Piece(PT[kind], chess.WHITE))
        w.setup(b); w.reset_arms()
        k = L.robot_of_color(True)
        mo = Skills(w, k, log=None)
        if SCENE == "b":
            mo.tilts = tuple(t for t in mo.tilts if abs(t) <= 15.0)
        if os.environ.get("TM_TABLE") == "1" and SCENE == "a":
            mo.gh_override.update({t: v for t, v in TABLE.items()})
        name = next(n for n, v in w.where.items() if v == ("sq", FROM))
        m, d = w.m, w.d; rb = w.meta["robots"][k]; site = rb["site"]
        tgt = np.asarray(L.square_xy(TO), float)
        st = dict(zmax=-1.0)
        def grip_frame():
            R = np.array(d.site_xmat[site], float).reshape(3, 3)
            return R.T @ pose_up(w, name)
        _close, _open = mo._close, mo._open
        def off_xy():
            R = np.array(d.site_xmat[site], float).reshape(3, 3)
            return R.T @ (np.array(w.pos(name), float) - np.array(d.site_xpos[site], float))
        def close_w(g, rate=1.2):
            st["p_pre_close"] = np.array(w.pos(name), float)
            r = _close(g, rate=rate); st["u0"] = grip_frame(); st["held"] = r is not None; st["off0"] = off_xy(); st["p_close"] = np.array(w.pos(name), float); return r
        def rot(u1): return float(np.degrees(np.arccos(np.clip(u1 @ st["u0"], -1, 1))))
        def hook(srv):
            if "u0" not in st: return
            z = float(w.pos(name)[2] - L.board_top)
            if z > st["zmax"] and "open" not in st:
                st.update(zmax=z, tilt_apex=float(w.tilt_deg(name)), rot_apex=rot(grip_frame()), off_apex=off_xy())
        def open_w(g, rate=1.5):
            if "open" not in st:
                st.update(open=True, p_open=np.array(w.pos(name), float), tilt_open=float(w.tilt_deg(name)), rot_open=rot(grip_frame()) if "u0" in st else None, off_open=off_xy() if "u0" in st else None)
            return _open(g, rate=rate)
        mo._close, mo._open = close_w, open_w; mo.srv.hooks.append(hook)
        res = dict(scene=SCENE, kind=kind, hop=FROM + TO, mu=os.environ.get("IK_JAW_MU", "0.3"), stiff=bool(os.environ.get("IK_JAW_SOLIMP")), table=os.environ.get("TM_TABLE", "0"), gh_mm=round(mo.gh_override.get(kind, GRASP_H[kind]) * 1000, 1), gh_from=("override" if kind in mo.gh_override else "GRASP_H"))
        try:
            mo.pick(name, np.asarray(w.pos(name)[:2], float))
            mo.place(tgt, where=("sq", TO)); mo.srv.wait(0.4)
            p1 = np.array(w.pos(name), float); mo.go_home(); mo.srv.wait(0.3); p2 = np.array(w.pos(name), float)
            res.update(ok=True, tilt_apex=round(st.get("tilt_apex", -1), 1), rot_apex=round(st.get("rot_apex", -1), 1), tilt_open=round(st["tilt_open"], 1), rot_open=None if st["rot_open"] is None else round(st["rot_open"], 1),
                       tilt_final=round(float(w.tilt_deg(name)), 1), kick_mm=round(float(np.linalg.norm(p1[:2] - st["p_open"][:2]) * 1000), 2), miss_mm=round(float(np.linalg.norm(p2[:2] - tgt) * 1000), 2))
            if os.environ.get("TM_TRACE") == "1":      # which phase moves the piece: grasp (close shoves it), lift/carry (slip in the pads), release (kick), retreat
                mm = lambda v: round(float(np.linalg.norm(v[:2]) * 1000), 2)
                res.update(trace=dict(shove_in_close_mm=mm(st["p_close"] - st["p_pre_close"]), slip_close_to_apex_mm=mm(st["off_apex"] - st["off0"]), slip_apex_to_open_mm=mm(st["off_open"] - st["off_apex"]),
                                      err_before_open_mm=mm(st["p_open"][:2] - tgt), err_after_open_0p4s_mm=mm(p1[:2] - tgt), kick_mm=mm(p1 - st["p_open"]), retreat_move_mm=mm(p2 - p1), err_final_mm=mm(p2[:2] - tgt),
                                      pre_close_off_mm=[round(float(x) * 1000, 1) for x in (st["p_pre_close"] - np.array(w.pos(name), float) * 0)[:2]][:0]))
        except Fail as e:
            res.update(ok=False, fail=[e.phase, str(e)[:90]], tilt_apex=round(st.get("tilt_apex", -1), 1), rot_apex=round(st.get("rot_apex", -1), 1))
        print("TM", json.dumps(res), flush=True)
        del mo, w; gc.collect()
