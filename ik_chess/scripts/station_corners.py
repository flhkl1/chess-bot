"""EXECUTED four-corner hop test for the fixed-station layout (#345, PR #315). The gate for any layout claim ("the arm reaches the whole board from the station"): kinematic heat maps and planner
acceptance were too optimistic at the far corners (#345), so a claim must come from hops that are executed with servo dynamics and contacts.

One B-wood board, long arm, carriage fixed at dx from the board centre, board shifted DY mm AWAY from the rail (negative = toward it; 0 = the layout's own).
  loop : ONE world, one pawn walks a1 -> h1 -> h8 -> a8 -> a1 -> inward-neighbour squares. Every hop is pick (the pawn where it REALLY is), place, UPRIGHT CHECK, and the next hop re-picks it.
         The loop stops at the first unclean hop (the world is never reset: carried state is under test).
  probe: a NEW world per square of ranks 1 and 8: pawn on the square, hop 2 ranks inward and back (pick, place, upright check, re-pick, place). 'farthest_clean_radius' = largest r with every probed square within r clean.
A hop is CLEAN when no Fail, tilt < TILT_MAX (3 deg: upright) and placement error < ERR_MAX (5 mm: the bound tests/test_rail_planner.py uses). Raw numbers are always printed.
Prints SC json lines (one per hop, then a summary per mode) and the commit. Exit code 1 if any hop is not clean when --strict, and ALWAYS non-zero on an exception (no catch-all).
Run under dibs: python ik_chess/scripts/station_corners.py BOARD [DX_MM=-170] [DY_MM=0] [--strict] [--mode loop|probe|both]"""
import sys, os, json, gc, time, subprocess, argparse, importlib.util as u
from pathlib import Path
import numpy as np
import chess
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld
if os.environ.get("LIFT_FLOOR_DEG"):          # planner shoulder-lift floor (planner frame): the sim default is -55 (fixed spring mount); Jack's real arm is -7 (docs/DEC3.md, #454)
    from ik_chess import scene as _scene_lf
    _scene_lf.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))

TILT_MAX, ERR_MAX = 3.0, 5.0
ap = argparse.ArgumentParser()
ap.add_argument("board", type=int); ap.add_argument("dx", type=float, nargs="?", default=-170.0); ap.add_argument("dy", type=float, nargs="?", default=0.0)
ap.add_argument("--strict", action="store_true"); ap.add_argument("--mode", default="both", choices=["loop", "probe", "both"])
ap.add_argument("--clear-search", default="1"); ap.add_argument("--final", action="store_true"); ap.add_argument("--b0mm", type=float, default=0.0); ap.add_argument("--rollk", type=float, default=0.0); ap.add_argument("--squares", default="a1,b1,g1,h1,a8,b8,g8,h8"); ap.add_argument("--no-home", dest="home", action="store_false")
A = ap.parse_args()
DX, DY = A.dx / 1000.0, A.dy / 1000.0
COMMIT = subprocess.run(["git", "-C", ROOT, "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
LOOP = ["h1", "h8", "a8", "a1", "b2", "g2", "g7", "b7", "a1"]


def make():
    if A.final and not getattr(make, "_applied", False):
        R.apply_final(R.J); make._applied = True      # the user's layout: 55 mm board in row 1 #0, row 2 #0 trimmed 15 mm (so board 4 --final already includes dy -15)
    if A.b0mm and not getattr(make, "_b0", False):
        make._b0 = True          # a board of A.b0mm square in board 0's spot (row 1 #0): same border, same near edge at the beam face, x centred on the same centre (apply_final's 55 mm edit with another size)
        for b_ in R.J["boards"]:
            if (b_["row"], b_["index"]) == (1, 0):
                hw = 4 * A.b0mm + b_["border_mm"]
                b_.update(square_mm=A.b0mm, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
    L, bd = R.rb.build(R.J, A.board, None, arm=os.environ.get("ARM", "ext:140,150"))
    if A.rollk:
        L = L.with_(rail_roll_k=float(A.rollk))
    if DY:       # DY > 0: the board's playing area moves AWAY from the rail by DY mm (pan axis -> near edge grows by DY); DY < 0 toward it. The rail and arm stay; on the table it is the BOARD (or equivalently the beams) that moves along y.
        x, y, th = L.robots[0]                       # row 1 boards lie at y < the rail (arm moves +y to get away), row 2 boards at y > the rail
        L = L.with_(robots=((x, y + (DY if bd["row"] == 1 else -DY), th),))
    w = SimWorld(L, seed=7, arm=os.environ.get("ARM", "ext:140,150"), offset_frac=0.0)
    return w, L, bd


def start(sq):
    b = chess.Board(None)
    b.set_piece_at(chess.parse_square(sq), chess.Piece(chess.PAWN, chess.WHITE))
    w, L, bd = make()
    w.setup(b); w.reset_arms(); w.set_rail(0, DX)
    mo = Skills(w, 0, log=None)
    mo.station_dx = DX; mo.clear_search = A.clear_search == "1"
    name = next(n for n, v in w.where.items() if v == ("sq", sq))
    return w, L, bd, mo, name


def dist(w, L, sq):
    """mm from the pan axis (the station) to the square centre"""
    return round(float(np.linalg.norm(np.asarray(L.square_xy(sq), float) - np.asarray(w.kins[0].pan_xy))) * 1000)


def fresh_state(mo):
    """each hop starts from what Motion.__init__ gives (#330/#344: a pick leaves gh_bump at the bump it used, and the next pick's spec() reads it; Twin._begin resets it per move, a bare Skills does not).
    SKILLS_CARRY=1 keeps the old behaviour (state carried from hop to hop) for comparisons."""
    import os
    if os.environ.get("SKILLS_CARRY") == "1":
        return
    mo.gh_bump = 0.0; mo.focus = None; mo._kind = "move"; mo.est_xy = None; mo._placed = None; mo._reach = {}


def hop(w, L, mo, name, frm, to, tag):
    """pick where the pawn really is, place on `to`, upright check. Returns the record; never raises Fail."""
    fresh_state(mo)
    rec = dict(tag=tag, board=A.board, dx=A.dx, dy=A.dy, frm=frm, to=to, d_pick_mm=dist(w, L, frm), d_place_mm=dist(w, L, to), commit=COMMIT)
    t0 = time.time()
    rail = w.meta["robots"][0]["rail"]; ja = rail.get("roll_qadr")
    roll = dict(peak_rad=0.0, tcp_shift_mm=0.0)
    jid = w.m.joint("r0_roll").id if ja is not None else None
    site = w.meta["robots"][0]["site"]

    def _hook(srv):
        """peak carriage roll about the rail axis, and the TCP shift it implies (roll x the TCP's lever arm from the roll axis, in y/z)"""
        if ja is None:
            return
        r_ = abs(float(w.d.qpos[ja]))
        roll["peak_rad"] = max(roll["peak_rad"], r_)
        tcp, anc = w.d.site_xpos[site], w.d.xanchor[jid]
        roll["tcp_shift_mm"] = max(roll["tcp_shift_mm"], r_ * float(np.hypot(tcp[1] - anc[1], tcp[2] - anc[2])) * 1000.0)
    mo.srv.hooks.append(_hook)
    try:
        mo.pick(name, np.asarray(w.pos(name)[:2], float))
        mo.place(np.asarray(L.square_xy(to), float), where=("sq", to))
        mo.srv.wait(0.5)
        rec["err_mm"] = round(float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(to))) * 1000), 1)      # measured BEFORE the retreat home
        rec["tilt"] = round(float(w.tilt_deg(name)), 1)
        if A.home:
            mo.go_home()          # what Player does after every move (player.py); the old station_sweep did not
        rec["err_after_home_mm"] = round(float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(to))) * 1000), 1); rec["tilt_after_home"] = round(float(w.tilt_deg(name)), 1)
        rec["clean"] = bool(rec["err_after_home_mm"] < ERR_MAX and rec["tilt_after_home"] < TILT_MAX)      # the RESTING state after the arm has left (tilt before the retreat is the pawn leaning on the open jaw: 2-3 deg, transient)
    except Fail as e:
        rec.update(clean=False, fail=[e.phase, str(e)[:230]], tilt=round(float(w.tilt_deg(name)), 1))
    rec["s"] = round(time.time() - t0)
    if _hook in mo.srv.hooks:
        mo.srv.hooks.remove(_hook)
    rec["roll_peak_mrad"] = round(roll["peak_rad"] * 1000, 3); rec["tcp_roll_shift_peak_mm"] = round(roll["tcp_shift_mm"], 3)
    if A.rollk:
        rec["rail_roll_k"] = A.rollk
    print("SC", json.dumps(rec), flush=True)
    return rec


def loop_mode():
    """one world, the corners in turn; STOPS at the first unclean hop (anything after a failed hop would measure the recovery, not the layout)"""
    w, L, bd, mo, name = start("a1")
    recs, cur = [], "a1"
    for sq in LOOP:
        r = hop(w, L, mo, name, cur, sq, "loop")
        recs.append(r)
        if not r["clean"]:
            break
        cur = sq
    del w, mo; gc.collect()
    return recs


def probe_mode():
    """a NEW world per square of ranks 1 and 8: pawn on the square -> 2 ranks inward (pick + place) -> back on the square (re-pick + place). No carried state between squares."""
    recs = []
    for c in A.squares.split(","):
        if True:
            r_ = c[1]; inner = c[0] + str(int(r_) + 2 if int(r_) <= 4 else int(r_) - 2)      # 2 ranks toward the board's middle (rank 1 -> 3, rank 8 -> 6)
            w, L, bd, mo, name = start(c)
            r1 = hop(w, L, mo, name, c, inner, "probe_out"); recs.append(r1)
            if r1["clean"]:
                recs.append(hop(w, L, mo, name, inner, c, "probe_back"))
            del w, mo; gc.collect()
    return recs


def summary(mode, recs):
    bad = [r for r in recs if not r["clean"]]
    out = dict(mode=mode, board=A.board, dx=A.dx, dy=A.dy, commit=COMMIT, hops=len(recs), clean_hops=len(recs) - len(bad),
               unclean=[[r["frm"], r["to"], r.get("fail", [None])[0], r.get("err_mm"), r["tilt"]] for r in bad])
    if mode == "probe":      # a square is clean when its hop out AND the hop back (the re-pick) are clean; the radius is the square's own distance from the pan axis
        sq = {}
        for r in recs:
            c = r["frm"] if r["tag"] == "probe_out" else r["to"]
            d = r["d_pick_mm"] if r["tag"] == "probe_out" else r["d_place_mm"]
            e = sq.setdefault(c, dict(d=d, clean=True, back_done=False))
            e["clean"] = e["clean"] and r["clean"]
            e["back_done"] = e["back_done"] or r["tag"] == "probe_back"
        for e in sq.values():
            e["clean"] = e["clean"] and e["back_done"]
        ub = sorted(e["d"] for e in sq.values() if not e["clean"])
        ok = sorted(e["d"] for e in sq.values() if e["clean"])
        first_bad = ub[0] if ub else None
        out.update(squares_clean=sum(e["clean"] for e in sq.values()), squares=len(sq), first_unclean_square_mm=first_bad,
                   farthest_clean_radius_mm=max([d for d in ok if first_bad is None or d < first_bad], default=None), farthest_clean_square_mm=max(ok, default=None),
                   per_square={c: [e["d"], e["clean"]] for c, e in sq.items()})
    print("SCSUM", json.dumps(out), flush=True)
    return len(bad)


if __name__ == "__main__":
    nbad = 0
    if A.mode in ("loop", "both"):
        nbad += summary("loop", loop_mode())
    if A.mode in ("probe", "both"):
        nbad += summary("probe", probe_mode())
    sys.exit(1 if (A.strict and nbad) else 0)