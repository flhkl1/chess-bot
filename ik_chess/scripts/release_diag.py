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
if os.environ.get("LIFT_FLOOR_DEG"):          # planner shoulder-lift floor (planner frame): the sim default is -55 (fixed spring mount); Jack's real arm is -7 (docs/DEC3.md, #454)
    from ik_chess import scene as _scene_lf
    _scene_lf.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))
bi, FROM, TO, PRE, DY = int(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4], float(sys.argv[5]) / 1000.0
FINAL = len(sys.argv) > 6 and sys.argv[6] == "1"
HOLD = float(sys.argv[7]) if len(sys.argv) > 7 else 1.0
DX = float(os.environ.get("RD_DX", "-170")) / 1000.0          # station offset along the rail from the board centre (mm)
RAISE = float(os.environ.get("RD_RAISE", "0"))                 # raise the arm base by this many mm (candidate: a higher carriage plate)
YAWD = float(os.environ.get("RD_YAW", "0"))                    # turn the board about its centre by this many degrees (candidate)
SEED = int(os.environ.get("RD_SEED", "7"))                     # world seed (random piece start yaws): the 'repeat' of a cell
if FINAL:
    R.apply_final(R.J)
B0MM = float(os.environ.get("RD_B0MM", "0"))          # a board of this square size (mm) in board 0's spot (57 = the likely purchase)
if B0MM:
    for b_ in R.J["boards"]:
        if (b_["row"], b_["index"]) == (1, 0):
            hw = 4 * B0MM + b_["border_mm"]; b_.update(square_mm=B0MM, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
L, bd = R.rb.build(R.J, bi, (R.J["carriage"]["base_height_above_table_mm"] + RAISE) if RAISE else None)
if YAWD:
    L = L.with_(yaw_deg=L.yaw_deg + YAWD)
if DY:
    x, y, th = L.robots[0]; L = L.with_(robots=((x, y + (DY if bd["row"] == 1 else -DY), th),))
_wkw = {}
if os.environ.get("RD_STIFF") == "1":          # #364: the jaw-pad contact the user chose (stiff pads, rubber-band friction 0.8); needs scene.STIFF_PAD_CONTACT (PR #368)
    from ik_chess import scene as _scene
    _wkw = dict(jaw_mu=0.8, jaw_contact=_scene.STIFF_PAD_CONTACT)
w = SimWorld(L, seed=SEED, arm="ext:140,150", offset_frac=0.0, **_wkw)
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


# --- traced hop
fresh()
GHB = float(os.environ.get("RD_GHBIAS", "0")) / 1000.0          # lower-grasp variant (mm, negative = lower), applied when the put-down square is farther than RD_FAR mm from the pan axis
FAR = float(os.environ.get("RD_FAR", "450"))
d_to = float(np.linalg.norm(tgt - np.asarray(w.kins[0].pan_xy)) * 1000)
mo.gh_bias = GHB if (GHB and d_to > FAR) else 0.0
mo.pick(name, np.asarray(w.pos(name)[:2], float))
grasp_tilt = float(mo.grasp_plan["tilt"]) if getattr(mo, "grasp_plan", None) and "tilt" in mo.grasp_plan else None
_open = mo._open
state = {"opened": False}


def open_wrap(g, rate=1.5):
    if not state["opened"]:
        marks["open_start"] = float(d.time); marks["jaw_before_open"] = float(mo.srv.q()[5]); marks["open_rate_rad_s"] = float(rate)
        marks["pawn_before_open"] = np.array(w.pos(name), float)
        marks["contacts_before_open"] = contacts()
        state["opened"] = True
    return _open(g, rate=rate)


mo._open = open_wrap
mo.srv.hooks.append(hook)
t_place0 = float(d.time)
try:
    mo.place(tgt, where=("sq", TO))
except Fail as e:
    print("RD", json.dumps(dict(fail=[e.phase, str(e)[:160]])), flush=True); sys.exit(0)
marks["place_returned"] = float(d.time)          # the jaws are open and Skills has waited 0.4 s; the retreat is still queued
pe = lambda p: float(np.linalg.norm(p[:2] - tgt) * 1000)
p_hold0 = np.array(w.pos(name), float)
mo.srv.wait(HOLD)                                # arm held still, retreat suppressed
marks["hold_end"] = float(d.time)
p_hold1 = np.array(w.pos(name), float)
lean_deg = float(w.tilt_deg(name))               # the released pawn's lean after the hold, before the retreat
touch = sorted({m.body(int(m.geom_bodyid[g])).name for i in range(d.ncon) for g in (int(d.contact[i].geom1), int(d.contact[i].geom2)) if g in ag and (int(d.contact[i].geom1) in pg or int(d.contact[i].geom2) in pg)})
place_tilt = float(mo.tilt_used[-1]) if mo.tilt_used else None
mo.go_home()                                     # the retreat runs now
mo.srv.wait(0.3)
marks["home_end"] = float(d.time)
p_end = np.array(w.pos(name), float)
mo.srv.hooks.remove(hook)


def margin(sign, step=5, top=60):
    """reach margin (mm): how much farther from the pan axis (sign +1) or nearer to it (sign -1) the SAME square's put-down point could sit and still plan a grasp (pick's grasp-height steps, planner only: this is a map, not an execution)"""
    from ik_chess.motion import GRASP_BUMPS, REF_KING_H
    pan = np.asarray(w.kins[0].pan_xy, float); u_ = (tgt - pan) / np.linalg.norm(tgt - pan); seed_ = mo.ready_pose()[:5]; sc_ = mo.tall / REF_KING_H; best = -step
    for ext in range(0, top + 1, step):
        ok = False
        for bump in GRASP_BUMPS:
            mo.gh_bump = bump * sc_
            try:
                pl = mo.plan_descent(name, tgt + sign * ext / 1000.0 * u_, seed_, mo.z_top)
            except Fail:
                pl = None
            if pl is not None and not pl.get("blocked"):
                ok = True; break
        mo.gh_bump = 0.0
        if not ok:
            break
        best = ext
    return best


mo.gh_bias = 0.0
reach_margin_far, reach_margin_near = margin(+1), margin(-1)
T = np.array([r[0] for r in rows]); P = np.array([r[1] for r in rows]); C = np.array([r[2] for r in rows]); G = np.array([r[3] for r in rows])
NC = np.array([r[4] for r in rows]); PEN = np.array([r[5] for r in rows]); F = np.array([r[6] for r in rows])
t_o, t_p, t_h, t_e = marks["open_start"], marks["place_returned"], marks["hold_end"], marks["home_end"]
ix = lambda t: int(np.searchsorted(T, t))
dsp = lambda a, b_: round(float(np.linalg.norm(a[:2] - b_[:2]) * 1000), 2)
# jaw opened (first tick the jaw angle stops rising after the open started)
i_o0 = ix(t_o); i_p = ix(t_p); i_h = ix(t_h)
open_series = [(round(float(T[i] - t_o), 3), dsp(P[i], marks["pawn_before_open"]), round(float(G[i]), 3), int(NC[i]), round(float(PEN[i]), 3), round(float(F[i]), 3)) for i in range(i_o0, min(i_o0 + 40, i_p), 2)]
res = dict(board=bi, frm=FROM, to=TO, dy_mm=DY * 1000, dx_mm=DX * 1000, raise_mm=RAISE, board_yaw_deg=YAWD, seed=SEED, reach_margin_farther_mm=reach_margin_far, reach_margin_nearer_mm=reach_margin_near, final=FINAL, b0mm=B0MM or None, stiff=os.environ.get("RD_STIFF") == "1", gh_bias_mm=round((GHB if (GHB and d_to > FAR) else 0.0) * 1000, 1), d_to_mm=round(d_to), noslip=os.environ.get("IK_NOSLIP", "0"), hold_s=HOLD,
           grasp_tilt_deg=grasp_tilt, place_tilt_deg=place_tilt, pawn_lean_after_release_deg=round(lean_deg, 1), pawn_base_height_mm=round(float(p_hold1[2] - L.board_top) * 1000, 2), robot_bodies_touching_pawn=touch,
           pawn_end_lean_deg=round(float(w.tilt_deg(name)), 1),
           err_in_jaws_mm=round(pe(marks["pawn_before_open"]), 2), err_after_open_and_0p4s_mm=round(pe(p_hold0), 2), err_after_hold_mm=round(pe(p_hold1), 2), err_after_retreat_mm=round(pe(p_end), 2),
           moved_during_open_mm=dsp(p_hold0, marks["pawn_before_open"]), moved_during_hold_mm=dsp(p_hold1, p_hold0), moved_during_retreat_mm=dsp(p_end, p_hold1),
           jaw_q_before_open=round(marks["jaw_before_open"], 3), open_rate_rad_s=marks["open_rate_rad_s"], jaw_q_after_open=round(float(G[i_p - 1]), 3),
           contacts_before_open=dict(n=marks["contacts_before_open"][0], deepest_penetration_mm=round(marks["contacts_before_open"][1], 3), normal_force_N=round(marks["contacts_before_open"][2], 3)),
           max_pawn_to_robot_contacts_during_hold=int(NC[i_p:i_h].max()) if i_h > i_p else None,
           pawn_height_after_hold_mm=round(float(p_hold1[2] - L.board_top) * 1000, 2), tcp_moved_during_hold_mm=round(float(np.linalg.norm(C[i_h - 1] - C[i_p]) * 1000), 2),
           open_series_t_dpawn_mm_jaw_n_pen_mm_F=open_series)
print("RD", json.dumps(res), flush=True)
