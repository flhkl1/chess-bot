"""Why does a piece 'lift with the retreat' after the jaws open (the stiff-pad height sweeps of #388)? Trace of ONE cell of simtest/band.py's sweep: piece set, type, forced JAW heading, grasp height, one direction. #364
python release_stick_trace.py SET TYPE HEADING_DEG BIAS_MM CONTACT MU [DIR=0|1]
  CONTACT stiff | soft (scene.STIFF_PAD_CONTACT / SOFT_JAW_CONTACT), MU pad friction, BIAS_MM = grasp-height bias from main's height for the set (0 = main's own height).
  DIR 0: the set's centre piece from its start square to OPEN_SQ[0]; DIR 1: from OPEN_SQ[1] back to the start square (the two directions of the sweep).
Prints RS json lines: the grasp plan (jaw opening vs the piece width at the grip height), the events (open start, place returned, retreat start, first tick with no pad-piece contact), and the per-tick series after the open command:
jaw angle and gap, pad-piece contact count / deepest penetration / normal force on the piece from the moving and the fixed jaw, the piece's height and xy displacement since the open command, and the TCP height. 'retreat' = Skills.go_home after the hold."""
import sys, os, json
from pathlib import Path
import numpy as np, chess, mujoco
ROOT = Path(os.environ.get("JC_ROOT") or Path(__file__).resolve().parents[3])          # JC_ROOT: run this script against ANOTHER checkout's ik_chess (read-only: integ's frozen trees)
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.dont_write_bytecode = True
import band388 as B
from ik_chess.motion import Skills, Fail
try:
    from ik_chess.scene import SOFT_JAW_CONTACT, STIFF_PAD_CONTACT
except ImportError:                                  # a tree from before #368: its default contact IS the soft jaw
    SOFT_JAW_CONTACT = STIFF_PAD_CONTACT = None
from ik_chess.world import SimWorld

PSET, TYP, HEADING, BIAS, CONTACT, MU = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), sys.argv[5], float(sys.argv[6])
DIR = int(sys.argv[7]) if len(sys.argv) > 7 else 0
ARM = os.environ.get("RS_ARM", "long")             # the team's measured set is for the STOCK arm on the 27 mm board (the matrix cell stock-team27-measured)
w = B.build_world(PSET, ARM, 5, None, MU, None)
if CONTACT == "soft" and SOFT_JAW_CONTACT is not None:        # rebuild with the soft jaws (build_world only knows 'stiff' or the scene default)
    from ik_chess.geometry import layout_for
    w = SimWorld(w.L, seed=5, arm=ARM, offset_frac=0.10, knight_tidy=True, jaw_mu=MU, jaw_contact=SOFT_JAW_CONTACT); w.setup(chess.Board()); w.reset_arms()
L = w.L; m, d = w.m, w.d
real_sq = {n: w.square_of(n) for n in w.names if n.startswith("w_" + B.TYPES[TYP] + "_") and w.meta["piece_start"].get(n)}
cands = [n for n, q in real_sq.items() if q]
name = min(cands, key=lambda n: abs("abcdefgh".index(real_sq[n][0]) - 3.5)); start_sq = real_sq[name]
src_sq, dst_sq = (start_sq, B.OPEN_SQ[0]) if DIR == 0 else (B.OPEN_SQ[1], start_sq)
w.put(name, L.square_xy(src_sq), 0.0)
w.reset_arms()
release_log = []                                    # the planner's own release / retreat log lines (step-off, #376's retreat shift, the wider opening)
mo = Skills(w, 0, log=lambda *a: release_log.append(" ".join(str(x) for x in a))); mo.gh_bias = BIAS / 1000.0
if os.environ.get("RS_RELEASE_EXTRA_MM"):          # experiment: open the jaw this much wider at the release only (Skills.release_extra, the knob the castling rook already uses)
    mo.release_extra = float(os.environ["RS_RELEASE_EXTRA_MM"]) / 1000.0
mo.yaw_order = lambda yaws_, xy=None, f=np.deg2rad(HEADING): np.array([f])
rb = w.meta["robots"][0]; site = rb["site"]
pg = set(int(g) for g in mo.cl.piece_g[name]); ag = set(int(g) for g in mo.cl.arm_g.tolist())
bname = lambda g: m.body(int(m.geom_bodyid[g])).name
rows = []; ev = {}
def pad_contacts():
    n = 0; pen = 0.0; F = {"moving": 0.0, "fixed": 0.0}; f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
            o = g2 if g1 in pg else g1
            n += 1; pen = max(pen, -float(c.dist) * 1000); mujoco.mj_contactForce(m, d, i, f6)
            F["moving" if "moving_jaw" in bname(o) else "fixed"] += abs(float(f6[0]))
    return n, pen, F
_open = mo._open; _gh = mo.go_home
_close = mo._close
def gframe():
    R = np.array(d.site_xmat[site], float).reshape(3, 3)
    return R, R.T @ (np.array(w.pos(name), float) - np.array(d.site_xpos[site], float)), R.T @ np.array(d.xmat[w.bid[name]], float).reshape(3, 3)[:, 2]
def close_w(g_open, rate=1.2):
    r = _close(g_open, rate=rate)
    _, ev["off_close"], ev["up_close"] = gframe()
    return r
mo._close = close_w
def open_w(g, rate=1.5):
    if "open_t" not in ev:
        if "off_close" in ev:                            # TRANSPORT outcome: how far the piece moved / turned in the gripper frame between the end of the close and the open command
            _, off_o, up_o = gframe()
            ev["carry_slip_mm"] = float(np.linalg.norm((off_o - ev["off_close"])) * 1000)
            ev["slip_vec_mm"] = (off_o - ev["off_close"]) * 1000.0                 # SIGNED in-jaw slip at put-down, gripper frame (x, y, z), mm: actual minus the offset at the close
            ev["pivot_deg"] = float(np.degrees(np.arccos(np.clip(up_o @ ev["up_close"], -1, 1))))
        ev.update(open_t=float(d.time), p_open=np.array(w.pos(name), float), jaw_before_open=float(mo.srv.q()[5]), g_open_cmd=float(g), gap_open_cmd_mm=round(float(mo.gap_of(g)) * 1000, 2))
    return _open(g, rate=rate)
def gh_w(*a, **k):
    ev["retreat_t"] = float(d.time); ev["p_retreat"] = np.array(w.pos(name), float)
    return _gh(*a, **k)
mo._open, mo.go_home = open_w, gh_w
retreat_ticks = []          # the first ticks of the retreat: which robot geoms touch the piece, where (piece-relative, mm), and the piece's height
def hook(srv):
    if "off_close" in ev and "open_t" not in ev:           # the carry: the piece's offset in the GRIPPER frame since the end of the close, per axis, signed (mm); min and max over the carry
        _, off_c, up_c = gframe(); dd = (off_c - ev["off_close"]) * 1000.0
        ev["pivot_max_carry_deg"] = max(ev.get("pivot_max_carry_deg", 0.0), float(np.degrees(np.arccos(np.clip(up_c @ ev["up_close"], -1, 1)))))          # the planner's 'in-jaw tilt': the piece's vertical axis in the gripper frame vs at the close
        ev["world_tilt_max_carry_deg"] = max(ev.get("world_tilt_max_carry_deg", 0.0), float(w.tilt_deg(name)))
        ev["carry_min"] = dd.copy() if "carry_min" not in ev else np.minimum(ev["carry_min"], dd)
        ev["carry_max"] = dd.copy() if "carry_max" not in ev else np.maximum(ev["carry_max"], dd)
    if "open_t" not in ev: return
    n, pen, F = pad_contacts(); p = np.array(w.pos(name), float)
    if "retreat_t" in ev and len(retreat_ticks) < 60:
        hits = []
        for i in range(d.ncon):
            c = d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
                o = g2 if g1 in pg else g1; pos = (np.array(c.pos, float) - p) * 1000
                hits.append((m.geom(o).name or f"g{o}", bname(o), [round(float(x), 1) for x in pos], round(-float(c.dist) * 1000, 3)))
        retreat_ticks.append(dict(t=round(float(d.time) - ev["retreat_t"], 3), piece_z_mm=round(float((p[2] - L.board_top) * 1000), 2), tcp_rel_piece_mm=[round(float(x), 1) for x in (np.array(d.site_xpos[site], float) - p) * 1000], jaw_q=round(float(srv.q()[5]), 3), contacts=hits[:4], n=len(hits)))
    rows.append((float(d.time) - ev["open_t"], float(srv.q()[5]), n, pen, F["moving"], F["fixed"], float((p[2] - L.board_top) * 1000), float(np.linalg.norm(p[:2] - ev["p_open"][:2]) * 1000), float(d.site_xpos[site][2] - L.board_top) * 1000))
mo.srv.hooks.append(hook)
ok, why = True, ""
try:
    mo.pick(name, np.asarray(w.pos(name)[:2], float))
    plan = mo.grasp_plan; typ, g0, rg, hh = mo.spec(name)
    print("RS", json.dumps(dict(plan=dict(set=PSET, type=TYP, heading=HEADING, contact=CONTACT, mu=MU, dir=f"{src_sq}->{dst_sq}", grasp_tcp_mm=round(g0 * 1000 + BIAS, 1), piece_radius_at_grip_mm=round(rg * 1000, 2), piece_width_at_grip_mm=round(2 * rg * 1000, 2),
                                  open_extra_mm=round(mo.open_extra * 1000, 1), g_hold=round(float(plan["g_hold"]), 3), gap_at_hold_mm=round(float(mo.gap_of(plan["g_hold"] + 0.05)) * 1000, 2), g_open=round(float(plan["g_open"]), 3), gap_open_mm=round(float(mo.gap_of(plan["g_open"])) * 1000, 2)))), flush=True)
    mo.place(L.square_xy(dst_sq)); ev["place_returned_t"] = float(d.time)
    mo.srv.wait(1.0)
    p_hold = np.array(w.pos(name), float)
    mo.go_home(); mo.srv.wait(0.3)
    ev["p_end"] = np.array(w.pos(name), float)
except Fail as e:
    ok, why = False, f"{e.phase}: {e.why}"[:140]
except Exception as e:
    ok, why = False, f"{type(e).__name__}: {e}"[:140]
T = np.array([r[0] for r in rows]) if rows else np.zeros(0)
summ = dict(ok=ok, why=why)
if rows:
    arr = np.array(rows)
    t_rel = (ev["retreat_t"] - ev["open_t"]) if "retreat_t" in ev else None
    nc = arr[:, 2]
    first_clear = float(T[np.argmax(nc == 0)]) if (nc == 0).any() else None
    last_contact_before_retreat = None
    if t_rel is not None:
        pre = arr[T < t_rel]
        summ.update(contacts_at_retreat_start=int(pre[-1, 2]) if len(pre) else None, pen_mm_at_retreat_start=round(float(pre[-1, 3]), 3) if len(pre) else None, force_N_at_retreat_start=[round(float(pre[-1, 4]), 3), round(float(pre[-1, 5]), 3)] if len(pre) else None)
    if "slip_vec_mm" in ev and "carry_min" in ev:
        pk = lambda a: float(ev["carry_min"][a]) if abs(ev["carry_min"][a]) >= abs(ev["carry_max"][a]) else float(ev["carry_max"][a])      # the signed value of largest magnitude over the carry
        summ.update(slip_putdown_xyz_mm=[round(float(x), 3) for x in ev["slip_vec_mm"]], slip_peak_xyz_mm=[round(pk(a), 3) for a in range(3)], slip_z_putdown_mm=round(float(ev["slip_vec_mm"][2]), 3), slip_z_peak_mm=round(pk(2), 3),
                    slip_z_range_mm=[round(float(ev["carry_min"][2]), 3), round(float(ev["carry_max"][2]), 3)])
    summ.update(pivot_max_carry_deg=round(ev.get("pivot_max_carry_deg", -1), 2), world_tilt_max_carry_deg=round(ev.get("world_tilt_max_carry_deg", -1), 1))
    summ.update(carry_slip_mm=round(ev.get("carry_slip_mm", -1), 2), pivot_deg=round(ev.get("pivot_deg", -1), 2), kick_open_to_retreat_mm=None if t_rel is None else round(float(arr[T < t_rel][-1, 7]), 2))
    summ.update(open_to_place_returned_s=round(ev.get("place_returned_t", float("nan")) - ev["open_t"], 3), open_to_retreat_s=None if t_rel is None else round(t_rel, 3), first_tick_without_pad_contact_s=first_clear,
                jaw_before_open=round(ev["jaw_before_open"], 3), gap_open_cmd_mm=ev["gap_open_cmd_mm"],
                piece_z_at_hold_mm=None if t_rel is None else round(float(arr[T < t_rel][-1, 6]), 2), piece_max_z_after_retreat_mm=None if t_rel is None else round(float(arr[T >= t_rel][:, 6].max()), 2) if (T >= t_rel).any() else None,
                piece_xy_moved_open_to_retreat_mm=None if t_rel is None else round(float(arr[T < t_rel][-1, 7]), 2), piece_xy_moved_during_retreat_mm=None if t_rel is None or "p_end" not in ev else round(float(np.linalg.norm(ev["p_end"][:2] - ev["p_retreat"][:2]) * 1000), 2),
                max_contacts_after_open_cmd=int(nc.max()))
print("RS", json.dumps(summ), flush=True)
print("RS", json.dumps(dict(release_log=[l[:260] for l in release_log if any(k in l.lower() for k in ("release", "step", "shift", "go_home"))][:14])), flush=True)
if retreat_ticks:
    print("RS", json.dumps(dict(retreat_ticks=retreat_ticks[::2][:26])), flush=True)
if rows:
    keep =[i for i in range(len(rows)) if i % 3 == 0 or (ev.get("retreat_t") is not None and abs(T[i] - (ev["retreat_t"] - ev["open_t"])) < 0.1)]
    print("RS", json.dumps(dict(cols="t_since_open_cmd jaw_q n_contacts pen_mm F_moving_N F_fixed_N piece_z_mm piece_xy_moved_mm tcp_z_mm", rows=[[round(v, 3) for v in rows[i]] for i in keep[:70]])), flush=True)
