"""Diagnose ONE pawn hop of the station sweep (PR #315): trace + frames, in a FRESH twin (mode fresh: pawn at FROM's centre, nothing else done) or WALKING the sweep's path up to the hop in one twin (mode walk: reproduces the sweep's state).
Records, for the last hop only, at every control tick: the pawn, the TCP, the jaw angle. Reports where the error enters: grasp offset in the jaws (after the lift), slip during the carry (change of the pawn-TCP offset), the TCP's own error at the release
(wrong IK target), the release/retreat shift (pawn moved after the jaws opened), and the final error. Writes OUT/hop_<board>_<from>_<to>_<mode>.png (frame strip) and prints HD json.
Mode replay: a FRESH twin whose pawn is put at the exact pose (position, orientation) it had just before the hop in the walk (saved by the walk to OUT/pose_<board>_<from>.json): separates carried twin state (#330) from the pawn's pose.
Usage: python hop_diag.py OUT BOARD FROM TO fresh|walk|replay [dx_mm=-170] [piece_set override: swaps the board's piece set, to test whether the set matters]"""
import sys, os, json, gc, time, importlib.util as u
from pathlib import Path
import numpy as np
import chess
import mujoco
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.motion import Skills, Fail
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
bi, FROM, TO, MODE = int(sys.argv[2]), sys.argv[3], sys.argv[4], sys.argv[5]
DX = (float(sys.argv[6]) if len(sys.argv) > 6 else -170.0) / 1000.0
PSET = sys.argv[7] if len(sys.argv) > 7 else None
PATH = ["a1"] + [f + "1" for f in "bcdefgh"] + [f + "8" for f in "hgfedcba"]

b = chess.Board(None)
PRE = os.environ.get("HD_PRE")      # pawn starts on PRE and first hops to FROM (untraced; go_home if HD_HOME=1): the probe's "back" hop starts where the out hop left the pawn
start = PRE or ("a1" if MODE == "walk" else FROM)
b.set_piece_at(chess.parse_square(start), chess.Piece(chess.PAWN, chess.WHITE))
if PSET:
    _bd = sorted(R.J['boards'], key=lambda x: (x['row'], x['index']))[bi]
    R.rb.BW_SETS[_bd['row'] - 1][_bd['index']] = PSET
if os.environ.get("HD_FINAL") == "1":
    R.apply_final(R.J)
if os.environ.get("HD_DY") or os.environ.get("HD_FINAL") == "1":
    from ik_chess.world import SimWorld
    L, bd = R.rb.build(R.J, bi)
    _dy = float(os.environ.get("HD_DY", "0")) / 1000.0           # > 0 = board AWAY from the rail (as station_corners.py)
    if _dy:
        _x, _y, _th = L.robots[0]; L = L.with_(robots=((_x, _y + (_dy if bd["row"] == 1 else -_dy), _th),))
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
else:
    w, L, bd = R.make(bi)
w.setup(b); w.reset_arms(); w.set_rail(0, DX)
logs = []
mo = Skills(w, 0, log=lambda *a: logs.append(" ".join(str(x) for x in a)))
mo.station_dx = DX
mo.clear_search = True
name = next(n for n, v in w.where.items() if v == ("sq", start))          # the body standing on the start square (NOT the first pawn body: that may be a black pawn elsewhere)
rb = w.meta["robots"][0]
m, d = w.m, w.d
board_top = float(L.board_top)


def fresh_state(mo):
    """each hop starts from what Motion.__init__ gives (#330/#344: a pick leaves gh_bump at the bump it used, and the next pick's spec() reads it; Twin._begin resets it per move, a bare Skills does not).
    SKILLS_CARRY=1 keeps the old behaviour (state carried from hop to hop) for comparisons."""
    import os
    if os.environ.get("SKILLS_CARRY") == "1":
        return
    mo.gh_bump = 0.0; mo.focus = None; mo._kind = "move"; mo.est_xy = None; mo._placed = None; mo._reach = {}


state_tracing = [False]


def hop(sq):
    fresh_state(mo)
    mo.pick(name, np.asarray(w.pos(name)[:2], float))
    mo.place(np.asarray(L.square_xy(sq), float), where=("sq", sq))
    if os.environ.get("HD_HOME") == "1" and not state_tracing[0]:
        mo.go_home()          # what Player does after every move (player.py); the sweep did NOT (its go_home line was disabled)


if PRE:
    hop(FROM)
    mo.srv.wait(0.5)
cur = "a1"
if MODE == "walk":
    for sq in PATH[1:PATH.index(TO)]:
        try:
            hop(sq)
        except Fail as e:
            print("HD", json.dumps(dict(board=bi, prior_hop_failed=[sq, e.phase, str(e)[:120]])), flush=True); sys.exit(0)
        cur = sq
    if cur != FROM:
        print("HD", json.dumps(dict(note=f"walked to {cur}, requested FROM {FROM}")), flush=True)
# Variants (env HD_VARIANT, comma list), applied after the walk and before the traced hop: bisect WHICH carried state breaks the hop (#345; the #330 family).
#   dyn = Twin._begin's #344 resets (rng, qvel, qacc, qacc_warmstart, time); skills = a new Skills object on the same world; arms = w.reset_arms()+set_rail
VARIANT = [v for v in os.environ.get("HD_VARIANT", "").split(",") if v]
if MODE == "walk" and VARIANT:
    if "dyn" in VARIANT:
        w.rng = np.random.default_rng(0); m_, d_ = w.m, w.d
        d_.qvel[:] = 0.0; d_.qacc[:] = 0.0; d_.qacc_warmstart[:] = 0.0; d_.time = 0.0
    if "arms" in VARIANT:
        w.reset_arms(); w.set_rail(0, DX)
    if "dump" in VARIANT:        # which Skills attributes the walk changed (vs a new Skills on this world): scalars and small containers
        f = Skills(w, 0, log=None); diff = {}
        for k_, v_ in vars(mo).items():
            if k_ in ("w", "srv", "kin", "rb", "cl", "log", "_gg", "_ga"):
                continue
            try:
                a_, b_ = v_, getattr(f, k_)
                same = bool(np.all(np.asarray(a_, dtype=object) == np.asarray(b_, dtype=object))) if isinstance(a_, (list, tuple, np.ndarray)) and len(a_) < 50 else (a_ == b_ if not callable(a_) else True)
                if not same:
                    diff[k_] = (str(v_)[:80], str(b_)[:80])
            except Exception as e_:
                diff[k_] = ("cmp-err " + str(e_)[:40],)
        print("HD", json.dumps(dict(skills_attrs_differing=diff)), flush=True)
    for k_ in [v for v in VARIANT if v.startswith("clr_")]:       # reset ONE stale Skills attribute to its fresh value: clr_rel clr_placed clr_focus clr_est clr_kind
        if k_ == "clr_rel": mo.rel = None
        if k_ == "clr_placed": mo._placed = None
        if k_ == "clr_focus": mo.focus = None
        if k_ == "clr_est": mo.est_xy = None
        if k_ == "clr_kind": mo._kind = "move"
    if "skills" in VARIANT:
        mo = Skills(w, 0, log=lambda *a: logs.append(" ".join(str(x) for x in a))); mo.station_dx = DX; mo.clear_search = True
    print("HD", json.dumps(dict(variant=VARIANT)), flush=True)
adr_ = m.jnt_qposadr[m.body_jntadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)]]
if MODE == "walk":
    json.dump(dict(qpos=[float(v) for v in d.qpos[adr_:adr_ + 7]]), open(out / f"pose_{bi}_{FROM}.json", "w"))
if os.environ.get("HD_OFFSET"):       # fresh-mode marginality probe: the pawn starts HD_OFFSET="dx,dy" mm off its square centre (is the outcome erratic in 1-3 mm?)
    ox, oy = (float(v) / 1000.0 for v in os.environ["HD_OFFSET"].split(","))
    d.qpos[adr_] += ox; d.qpos[adr_ + 1] += oy
    mujoco.mj_forward(m, d)
if MODE == "replay":
    d.qpos[adr_:adr_ + 7] = json.load(open(out / f"pose_{bi}_{FROM}.json"))["qpos"]
    mujoco.mj_forward(m, d)
state_tracing[0] = False
print("HD", json.dumps(dict(q_now_before_hop=[round(float(x), 3) for x in mo.q_now()], home_q=[round(float(x), 3) for x in w.home_q[0]])), flush=True)
# ---- trace the last hop
ser = []; frames = []
target = np.asarray(L.square_xy(TO), float)
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
mid = (np.asarray(L.square_xy(FROM)) + target) / 2
cam.lookat[:] = [mid[0], mid[1], board_top + 0.04]; cam.distance = 0.30; cam.azimuth = 150.0; cam.elevation = -38.0
rnd = mujoco.Renderer(m, 360, 480)
state = {"last": -1.0}


def hook(srv):
    t = float(w.d.time)
    ser.append((t, np.array(w.pos(name), float), np.array(w.d.site_xpos[rb["site"]], float), float(srv.q()[5])))
    if t - state["last"] >= 0.4:
        state["last"] = t
        rnd.update_scene(w.d, camera=cam)
        frames.append((t, rnd.render().copy()))


mo.srv.hooks.append(hook)
t0 = time.time()
res = dict(board=bi, frm=FROM, to=TO, mode=MODE, dx_mm=DX * 1000, piece_set=L.piece_set)
try:
    hop(TO)
    res["ok"] = True
except Fail as e:
    res["ok"] = False; res["fail"] = [e.phase, str(e)[:200]]
    if os.environ.get("HD_RETRY") == "1":      # coordinator's test (#345): after the FAILED hop rebuild ONLY Skills (same world, same arm pose), go_home, retry the same hop
        res["first_fail"] = res.pop("fail")
        mo = Skills(w, 0, log=lambda *a: logs.append(" ".join(str(x) for x in a))); mo.station_dx = DX; mo.clear_search = True
        try:
            mo.go_home(); hop(TO); res["ok"] = True; res["retry"] = "ok"
        except Fail as e2:
            res["retry"] = ["fail", e2.phase, str(e2)[:160]]
mo.srv.hooks.remove(hook)
# let the piece settle and take the final reading
mo.srv.wait(0.5)
fin = np.array(w.pos(name), float)
res["final_err_mm"] = round(float(np.linalg.norm(fin[:2] - target) * 1000), 1)
res["final_z_above_board_mm"] = round((fin[2] - board_top) * 1000, 1)
res["final_tilt_deg"] = round(float(w.tilt_deg(name)), 1)
if ser:
    T = np.array([s[0] for s in ser]); P = np.array([s[1] for s in ser]); C = np.array([s[2] for s in ser]); G = np.array([s[3] for s in ser])
    lifted = P[:, 2] > board_top + 0.004
    if lifted.any():
        i0 = int(np.argmax(lifted)); i1 = len(lifted) - 1 - int(np.argmax(lifted[::-1]))
        off0 = P[i0, :2] - C[i0, :2]; off1 = P[i1, :2] - C[i1, :2]
        res["jaw_offset_after_lift_mm"] = round(float(np.linalg.norm(off0) * 1000), 1)
        res["slip_during_carry_mm"] = round(float(np.linalg.norm(off1 - off0) * 1000), 1)
        res["pawn_at_last_lifted_vs_target_mm"] = round(float(np.linalg.norm(P[i1, :2] - target) * 1000), 1)
        res["tcp_at_last_lifted_vs_target_mm"] = round(float(np.linalg.norm(C[i1, :2] - target) * 1000), 1)
        res["release_shift_mm"] = round(float(np.linalg.norm(P[min(i1 + 1, len(P) - 1)][:2] - P[i1][:2]) * 1000), 1)
        i2 = min(i1 + 25, len(P) - 1)
        res["after_release_0.5s_shift_mm"] = round(float(np.linalg.norm(P[i2][:2] - P[i1][:2]) * 1000), 1)
        res["post_release_motion_mm"] = round(float(np.linalg.norm(fin[:2] - P[i1][:2]) * 1000), 1)
        res["max_pawn_height_mm"] = round(float((P[:, 2].max() - board_top) * 1000), 1)
        res["jaw_q_at_grasp"] = round(float(G[i0]), 3); res["jaw_q_min"] = round(float(G.min()), 3)
        res["pawn_dropped_in_carry"] = bool(P[i0:i1 + 1, 2].min() < board_top + 0.002)
    else:
        res["never_lifted"] = True
res["wall_s"] = round(time.time() - t0)
res["log_tail"] = [l[:200] for l in logs[-6:]]
print("HD", json.dumps(res), flush=True)
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
if frames:
    n = min(len(frames), 12)
    idx = np.linspace(0, len(frames) - 1, n).astype(int)
    fig, axs = plt.subplots(3, 4, figsize=(16, 9))
    for ax in axs.ravel():
        ax.axis("off")
    for k, i in enumerate(idx):
        ax = axs.ravel()[k]; ax.imshow(frames[i][1]); ax.set_title(f"t={frames[i][0]:.1f}s", fontsize=8)
    fig.suptitle(f"board {bi} {FROM}->{TO} ({MODE}, dx {DX*1000:.0f}): final error {res['final_err_mm']} mm, ok={res.get('ok')}", fontsize=10)
    fig.savefig(out / f"hop_{bi}_{FROM}_{TO}_{MODE}{("_" + PSET) if PSET else ""}{("_" + "-".join(VARIANT)) if VARIANT else ""}{("_off" + os.environ["HD_OFFSET"]) if os.environ.get("HD_OFFSET") else ""}{"_home" if os.environ.get("HD_HOME") == "1" else ""}.png", dpi=70); plt.close(fig)
