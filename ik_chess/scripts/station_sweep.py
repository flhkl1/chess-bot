"""Does the arm reach its board WELL from the off-centre station? (PR #315, docs/SIMUL_RAIL.md "B-wood stations".) One B-wood board per process, long arm, carriage parked at the station (dx from the board
centre, default -170 mm) and never moving. Three parts:
  PLAN  : grasp planning on EVERY square, in the start position and in a crowded middlegame: refusals, approach tilt used, minimum neighbour clearance, the pan angle (against the real -114.9..+119.9 deg
          range), the elbow's static torque at the grasp pose, and the far-rank reach margin (how much farther the target could sit, radially, and still be reachable at 15 deg: under 20 mm = marked).
  EXEC  : a pawn hopping on an empty board across the 16 squares of the first and last rank (pick, carry, place, retreat: servo dynamics, contacts): placement error, tilt, refusals.
Prints SW json lines. Run under dibs: python ik_chess/scripts/station_sweep.py BOARD [DX_MM]."""
import sys, os, json, gc, time, importlib.util as u
from pathlib import Path
import numpy as np
import chess
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.motion import Skills, Fail
from ik_chess.reach import SEEDS
J = R.J
FINAL = "final" in sys.argv
if FINAL:
    R.apply_final(J)           # the final layout: 55 mm board in row 1 #0, row 2 #0 trimmed 15 mm
bi = int(sys.argv[1]); DX = float(sys.argv[2]) / 1000.0 if len(sys.argv) > 2 and sys.argv[2] != "smoke" else -0.170
SMOKE = "smoke" in sys.argv       # `noexec`: plan sweep of the start position only (refusal reasons, SWROWS)
MID = "r1bq1rk1/pp2bppp/2n1pn2/2pp4/3P4/2P1PN2/PP1NBPPP/R1BQ1RK1 w - - 0 9"
SQS = [f + r for f in "abcdefgh" for r in "12345678"]
if SMOKE:
    SQS = ["a1", "e4", "h8", "d8"]
if os.environ.get("SW_SQS"):
    SQS = os.environ["SW_SQS"].split(",")          # plan only these squares (e.g. the knight squares, #357 check)
PAN_LO, PAN_HI = -114.9, 119.9


def build(fen_or_board):
    w, L, bd = R.make(bi)
    b = fen_or_board if isinstance(fen_or_board, chess.Board) else chess.Board(fen_or_board)
    w.setup(b)
    w.reset_arms()
    w.set_rail(0, DX)
    mo = Skills(w, 0, log=None)
    mo.station_dx = DX
    mo.clear_search = False
    return w, L, bd, mo, b


def reach_ok(kin, p):
    for t in (0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0):
        for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
            for sd in SEEDS:
                q, e, te, he = kin.solve(p, yaw, t, sd, iters=60)
                if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                    return True
    return False


def plan_sweep(label, fen):
    w, L, bd, mo, b = build(fen)
    kin = mo.kin
    pan = np.asarray(kin.pan_xy)
    name = next(n for n in w.names if "_P_" in n)
    typ, gh, rg, hh = mo.spec(name)
    tm = mo.srv._torque_model()
    seed = mo.ready_pose()[:5]
    rows = []
    occ = {v[1]: n for n, v in w.where.items() if v[0] == "sq"}
    pawn_name = name; gh_pawn = gh
    for sq in SQS:
        xy = np.asarray(L.square_xy(sq), float)
        # #345: plan the grasp of the piece that STANDS there (its own type, height, radius). Planning a PAWN grasp on a square held by a bishop/queen/king (the old code) put the gripper into the occupant
        # itself: every nb_mm 0.2-0.6 refusal on board 0 named the occupant as the blocker. Empty squares: a pawn (it is picked up from there in play only after a move).
        if os.environ.get("SW_PAWN_EVERYWHERE") != "1":
            name = occ.get(sq, pawn_name)
            typ, gh, rg, hh = mo.spec(name)
        t0 = time.time()
        why = None
        try:
            plan = mo.plan_descent(name, xy, seed, mo.z_top)
        except Fail as e:
            plan = None; why = [e.phase, str(e)[:200]]
        if os.environ.get("SW_LADDER") == "1":      # what Skills._pick does: grasp a little higher (GRASP_BUMPS) while the gripper body blocks every heading; the first step that plans wins
            from ik_chess.motion import GRASP_BUMPS
            sc_ = mo.tall / __import__("ik_chess.motion", fromlist=["REF_KING_H"]).REF_KING_H
            used = 0.0
            for bump in GRASP_BUMPS[1:]:
                if plan is not None and not plan.get("blocked"):
                    break
                mo.gh_bump = bump * sc_; used = bump
                try:
                    plan = mo.plan_descent(name, xy, seed, mo.z_top); why = None
                except Fail as e:
                    plan = None; why = [e.phase, str(e)[:200]]
            mo.gh_bump = 0.0
        r = dict(ladder_bump_mm=(round(used * 1000, 1) if os.environ.get("SW_LADDER") == "1" else None), sq=sq, dist_mm=round(float(np.linalg.norm(xy - pan)) * 1000), s=round(time.time() - t0, 1))
        if plan is None:
            r["refused"] = True; r["why"] = why or ["no_plan", "plan_descent returned None (no IK-feasible candidate)"]        # #345: the reason per refused square (UNREACHABLE_FROM_STATION vs clearance vs ...)
        else:
            q = np.asarray(plan["qs"][-1], float)[:5]
            tau = tm.tau(q, np.zeros(5), np.zeros(5)) if tm is not None else np.zeros(5)
            if plan.get("blocked"):
                r["why"] = ["blocked", str(plan.get("why", plan.get("reason", "")))[:200]]
            if plan.get("blocked"):        # #345: WHO is within the clearance (the blocking geoms), at the worst sample of the descent path
                worst = (9.0, None)
                for q6 in Skills.densify(mo.with_g(plan["qs"], plan["g_open"]), 0.05):
                    dd, who = mo.cl.min_dist(q6, ignore=(name,), detail=True)
                    if dd < worst[0]:
                        worst = (dd, who)
                r["worst_mm"] = round(worst[0] * 1000, 2); r["worst_geoms"] = [str(x) for x in worst[1]] if worst[1] else None
            r.update(refused=bool(plan.get("blocked")), tilt=float(plan["tilt"]), nb_mm=round(float(plan.get("nb", plan.get("clear", 0.0))) * 1000, 1),
                     pan_deg=round(float(np.degrees(q[0])), 1), elbow_Nm=round(float(abs(tau[2])), 2), lift_Nm=round(float(abs(tau[1])), 2))
        rows.append(r)
    far = sorted(rows, key=lambda r: -r["dist_mm"])[:8]
    margins = []
    for r in far:
        xy = np.asarray(L.square_xy(r["sq"]), float); d = (xy - pan) / np.linalg.norm(xy - pan)
        m = None
        for ext in range(0, 65, 5):
            p = np.append(xy + d * ext / 1000.0 - np.array([DX, 0.0]), L.board_top + gh_pawn + 0.0008)
            if reach_ok(kin, p):
                m = ext
            else:
                break
        margins.append((r["sq"], m))
    ok = [r for r in rows if not r["refused"]]
    out = dict(board=bi, position=label, station_dx_mm=DX * 1000, squares=64, planned=len(ok), refused=[r["sq"] for r in rows if r["refused"]],
               max_tilt=max((r["tilt"] for r in ok), default=None), min_nb_mm=min((r["nb_mm"] for r in ok), default=None),
               pan_deg_range=[min((r["pan_deg"] for r in ok), default=None), max((r["pan_deg"] for r in ok), default=None)],
               pan_margin_deg=None if not ok else round(min(min(r["pan_deg"] for r in ok) - PAN_LO, PAN_HI - max(r["pan_deg"] for r in ok)), 1),
               max_elbow_Nm=max((r["elbow_Nm"] for r in ok), default=None), far_rank_reach_margin_mm=margins, far_rank_within_20mm=[s for s, m in margins if m is None or m < 20])
    print("SW", json.dumps(out), flush=True)
    print("SWROWS", json.dumps(dict(board=bi, position=label, rows=rows)), flush=True)
    del w, mo
    gc.collect()


def fresh_state(mo):
    """each hop starts from what Motion.__init__ gives (#330/#344: a pick leaves gh_bump at the bump it used, and the next pick's spec() reads it; Twin._begin resets it per move, a bare Skills does not).
    SKILLS_CARRY=1 keeps the old behaviour (state carried from hop to hop) for comparisons."""
    import os
    if os.environ.get("SKILLS_CARRY") == "1":
        return
    mo.gh_bump = 0.0; mo.focus = None; mo._kind = "move"; mo.est_xy = None; mo._placed = None; mo._reach = {}


def exec_sweep():
    b = chess.Board(None)
    b.set_piece_at(chess.A1, chess.Piece(chess.PAWN, chess.WHITE))
    w, L, bd, mo, _ = build(b)
    name = next(n for n in w.names if "_P_" in n and w.square_of(n) == "a1") if hasattr(w, "square_of") else next(n for n in w.names if "_P_" in n)
    mo.clear_search = True
    path = [f + "1" for f in "abcdefgh"] + [f + "8" for f in "hgfedcba"]
    if SMOKE:
        path = ["a1", "b1", "c1"]
    errs, tilts, refusals, done = [], [], [], 0
    cur = "a1"
    for sq in path[1:]:
        try:
            fresh_state(mo)
            mo.pick(name, np.asarray(w.pos(name)[:2], float))
            mo.place(np.asarray(L.square_xy(sq), float), where=("sq", sq))
            mo.go_home() if hasattr(mo, "go_home") and False else None
            e = float(np.linalg.norm(w.pos(name)[:2] - L.square_xy(sq)) * 1000)
            errs.append(e); tilts.append(float(w.tilt_deg(name))); done += 1
            print("SWHOP", json.dumps(dict(board=bi, frm=cur, to=sq, err_mm=round(e, 1), tilt=round(tilts[-1], 1))), flush=True)
            cur = sq
        except Fail as e:
            refusals.append((cur, sq, e.phase, str(e)[:120]))
            print("SWHOP", json.dumps(dict(board=bi, frm=cur, to=sq, refused=[e.phase, str(e)[:160]])), flush=True)
            break
    print("SW", json.dumps(dict(board=bi, position="exec_hops_rank1_rank8", hops_done=done, hops_planned=len(path) - 1, err_mean_mm=round(float(np.mean(errs)), 1) if errs else None,
                              err_max_mm=round(float(np.max(errs)), 1) if errs else None, tilt_max_deg=round(max(tilts), 1) if tilts else None, refusals=refusals)), flush=True)
    del w, mo
    gc.collect()


if __name__ == "__main__":
    # exit status: any exception propagates (non-zero, traceback on stderr); run it through a pipe ONLY with `set -o pipefail` and keep the full log (#345: a grep pipe hid NameErrors behind exit 0)
    print("SWCOMMIT", __import__("subprocess").run(["git", "-C", ROOT, "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip(), flush=True)
    plan_sweep("start", chess.STARTING_FEN)
    if "noexec" not in sys.argv:
        plan_sweep("middlegame", MID)
        exec_sweep()
