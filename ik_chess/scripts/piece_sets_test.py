"""Castling (O-O, O-O-O, both colours, FIDE order: king first, then the rook over it) and a start-position grasp sweep for one piece set on its
matching board with the long arm at layout.py recommended_gap().   python piece_sets_test.py SET [--castle-only|--sweep-only] [--square-mm X]
SET: a name from assets/piece_sets.json, or BASE@SQUARE_MM for an existing set, e.g. 'polyhaven_staunton@57' (the sim's current x1.84 set). Writes results/piece_sets/test_<set>.json"""
import json, os, re, sys, time
from pathlib import Path
import chess, mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import piece_sets as ps
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills, MIN_CLEAR
from ik_chess.player import Player
from ik_chess.world import SimWorld

name = sys.argv[1]
args = sys.argv[2:]
if "--no-clear-search" in args:          # #232 BEFORE numbers: the planner without the clearance search
    _skills_init = Skills.__init__

    def _init(self, *a, **k):
        _skills_init(self, *a, **k)
        self.clear_search = False
    Skills.__init__ = _init
sq_over = float(args[args.index("--square-mm") + 1]) if "--square-mm" in args else None
BORDER = 0.025


def layout():
    if "@" in name:            # an existing planner set scaled to a board: e.g. polyhaven_staunton@57 (the sim's current x1.84 pieces)
        base, sq = name.split("@")
        return layout_for(float(sq) * 1e-3, "long", border=BORDER, two_robots=True, near_gap=0.100, piece_set=base).with_(piece_scale=float(sq) * 1e-3 / 0.0309)   # uncapped: the old x(square/30.9 mm) scale (layout_for now caps the king at 95 mm)
    return ps.layout_for_set(name, "long", square_mm=sq_over, border=BORDER)


OPEN = "r3k2r/pppqbppp/2n1bn2/3pp3/3PP3/2N1BN2/PPPQBPPP/R3K2R {} KQkq - 0 1"            # easy: only pawns beside the castling squares
G17 = chess.Board("rn1qkb1r/pb1p1ppp/1p6/2pn4/8/5NP1/PPQ1PPBP/RNB1K2R w KQkq - 0 9")        # ply 17 of the AlphaZero-Stockfish game: the known failure (bishop g2, knight f3 beside the king)
X = "r3kb1r/pbpq1ppp/1p2pn2/3p4/3P4/2N1PN2/PPPBQPPP/R3KB1R {} KQkq - 0 1"            # tall pieces (queen e2, bishop d2) beside the king for O-O-O
CASTLES = {"G17_W_O-O": (G17.fen(), "e1g1"), "G17_B_O-O": (G17.mirror().fen(), "e8g8"),
           "X_W_O-O-O": (X.format("w"), "e1c1"), "X_B_O-O-O": (chess.Board(X.format("w")).mirror().fen(), "e8c8"),
           "W_O-O": (OPEN.format("w"), "e1g1"), "W_O-O-O": (OPEN.format("w"), "e1c1"), "B_O-O": (OPEN.format("b"), "e8g8"), "B_O-O-O": (OPEN.format("b"), "e8c8")}
DEFAULT_CASES = ["G17_W_O-O", "G17_B_O-O", "X_W_O-O-O", "X_B_O-O-O"]
SEED = int(args[args.index("--seed") + 1]) if "--seed" in args else 7


def world(L, seed=3):
    w = SimWorld(L, seed=seed, arm="long", offset_frac=0.10)
    w.reset_arms()
    return w


BASE_KING_H = 0.1162           # m: the sim's current x1.84 king; hover/ready pose is computed as if the king were this tall (see docs: the planner's home->ready path fails for the black arm with shorter kings)


def fix_ready(mos, L):
    from ik_chess.geometry import PIECE_SETS
    kd = PIECE_SETS[L.piece_set]["king"]
    h0 = kd["h"]
    kd["h"] = BASE_KING_H / L.piece_scale
    try:
        for m in mos:
            m.ready_pose()
    finally:
        kd["h"] = h0


def nbr_margin(mo, plan, target):
    """Min distance over the whole planned descent between the arm and everything EXCEPT the target piece (neighbours, king crown, board), with the limiting pair."""
    best, who = None, None
    for q in mo.with_g(plan["qs"], plan["g_open"]):
        d, wh = mo.cl.min_dist(q, ignore=(target,), detail=True)
        if best is None or d < best:
            best, who = d, wh
    if who is None:
        return dict(nbr_mm=None)
    return dict(nbr_mm=round(best * 1000, 2), nbr_arm=next((x for x in (who[2], who[3]) if x.startswith("r")), None), nbr_piece=next((x for x in (who[0], who[1], who[2], who[3]) if x[:2] in ("w_", "b_")), None))


def rook_grasp(L, key, seed):
    """Static margin: king teleported to its castled square, then the planner's best grasp of the rook on its start square (clearance, tilt, limiting arm part and king/neighbour geom)."""
    fen, uci = CASTLES[key]
    b = chess.Board(fen)
    mv = chess.Move.from_uci(uci)
    w = world(L, seed)
    mos = [Skills(w, k) for k in range(2)]
    p = Player(w, mos, "oracle")
    p.reset(b)
    kname = p.sq2name[chess.square_name(mv.from_square)]
    rsq = chess.square_name(chess.square(7 if chess.square_file(mv.to_square) == 6 else 0, chess.square_rank(mv.from_square)))
    rname = p.sq2name[rsq]
    xy = L.square_xy(chess.square_name(mv.to_square))
    a = w.qadr[kname]
    w.d.qpos[a:a + 3] = [xy[0], xy[1], L.board_top + 0.0003]
    w.d.qpos[a + 3:a + 7] = [1, 0, 0, 0]
    mujoco.mj_forward(w.m, w.d)
    mo = mos[1 if b.turn else 0]
    best = None
    for bump in (0.0, 0.003 * L.piece_scale, 0.006 * L.piece_scale, 0.009 * L.piece_scale, 0.012 * L.piece_scale):
        mo.gh_bump = bump
        plan = mo.plan_descent(rname, w.pos(rname)[:2], np.array([0.0, 0.2, 0.6, 1.0, 0.0]), mo.z_top)
        best = plan
        if plan is not None and not plan.get("blocked"):
            break
    mo.gh_bump = 0.0
    if best is None:
        return dict(ok=False, why="no IK-feasible grasp")
    who, dmin = None, None
    for q in mo.with_g(best["qs"], best["g_open"]):
        d, wh = mo.cl.min_dist(q, detail=True)
        if dmin is None or d < dmin:
            dmin, who = d, wh
    return dict(ok=not best.get("blocked", False), clear_mm=round(best["clear"] * 1000, 2), tilt=best["tilt"], bump_mm=round(bump * 1000, 1), **nbr_margin(mo, best, rname),
                limiting=None if who is None else dict(arm_body=next((x for x in (who[2], who[3]) if x.startswith("r")), None), pair=[who[0], who[1]], at_mm=round(dmin * 1000, 2)))


def castle(L, key, seed=SEED):
    fen, uci = CASTLES[key]
    b = chess.Board(fen)
    mv = chess.Move.from_uci(uci)
    assert b.is_castling(mv)
    w = world(L, seed)
    lines = []
    mos = [Skills(w, k, log=lines.append) for k in range(2)]
    for m in mos:
        m.log_ik = True
    if "--native-ready" not in args:           # #113: --native-ready = the planner's own ready pose (no 116 mm-king hover workaround)
        fix_ready(mos, L)
    grasp = rook_grasp(L, key, seed)
    p = Player(w, mos, "oracle")
    p.reset(b)
    t0 = time.time()
    r = p.play(b, mv)
    cl = [float(x) for x in re.findall(r"clearance (-?\d+\.\d) mm", "\n".join(lines))]
    pairs = re.findall(r"worst pair \('', '([^']*)', '([^']*)', '([^']*)'\) at (-?\d+\.\d) mm", "\n".join(lines))
    worst = {}
    for g1, g2, _, d in pairs:
        arm_part = g2 if g2.startswith("r") and "_" in g2 and not re.match(r"[wb]_", g2) else g1
        pc = g1 if arm_part == g2 else g2
        worst.setdefault((arm_part.split("_", 1)[-1], pc), []).append(float(d))
    return dict(case=key, seed=seed, uci=uci, rook_grasp=grasp, ready_workaround="--native-ready" not in args, ok=bool(r.ok), phase=r.phase, why=r.why[:120], err_mm=r.err_mm, knocked=list(r.knocked), wall_s=round(time.time() - t0),
                best_clearance_mm=max([c for c in cl if c < 900], default=None), worst_clearance_mm=min(cl) if cl else None, n_clear_lines=len(cl),
                limiting_pairs=sorted(({"arm": k[0], "piece_geom": k[1], "worst_mm": min(v), "n": len(v)} for k, v in worst.items()), key=lambda x: x["worst_mm"])[:6],
                log_tail=lines[-8:], log_full=(lines if not r.ok else None))


def sweep(L):
    """Planning-only grasp check of every start square of ranks 1,2 (white arm) and 7,8 (black arm): the planner's best clearance, tilt, and the limiting arm part."""
    w = world(L, seed=5)
    mos = [Skills(w, k) for k in range(2)]
    p = Player(w, mos, "oracle")
    p.reset(chess.Board())
    rows = []
    for sq, nm in sorted(p.sq2name.items()):
        rank = int(sq[1])
        if rank not in (1, 2, 7, 8):
            continue
        k = 1 if rank in (1, 2) else 0
        mo = mos[k]
        plan = None
        for bump in (0.0, 0.003 * L.piece_scale, 0.006 * L.piece_scale):
            mo.gh_bump = bump
            plan = mo.plan_descent(nm, w.pos(nm)[:2], np.array([0.0, 0.2, 0.6, 1.0, 0.0]), mo.z_top)
            if plan is not None and not plan.get("blocked"):
                break
        ok = plan is not None and not plan.get("blocked")
        who, dmin = None, None
        if plan is not None:
            for q in mo.with_g(plan["qs"], plan["g_open"]):
                d, wh = mo.cl.min_dist(q, detail=True)
                if dmin is None or d < dmin:
                    dmin, who = d, wh
        nb = nbr_margin(mo, plan, nm) if plan is not None else {}
        rows.append(dict(sq=sq, piece=nm, arm=k, ok=bool(ok), **nb, clear_mm=None if plan is None else round(plan["clear"] * 1000, 2), tilt=None if plan is None else plan["tilt"],
                         limiting=None if who is None else dict(arm_body=next((x for x in (who[2], who[3]) if x.startswith("r")), None), pair=[who[0], who[1]], at_mm=round(dmin * 1000, 2)),
                         bump_mm=round(mo.gh_bump * 1000, 1)))
        print(rows[-1], flush=True)
    mo.gh_bump = 0.0
    return rows


L = layout()
res = dict(set=name, square_mm=L.square * 1e3, piece_scale=L.piece_scale, near_gap_mm=None, border_mm=BORDER * 1e3, min_clear_mm=MIN_CLEAR * 1e3, castles=[], sweep=[])
if name in ps.SPECS:
    res["king_h_mm"] = ps.SPECS[name]["pieces"]["K"]["h"]
else:
    from ik_chess.geometry import PIECE_SETS
    res["king_h_mm"] = PIECE_SETS[L.piece_set]["king"]["h"] * L.piece_scale * 1e3
cases = [a for a in args if a in CASTLES] or DEFAULT_CASES
if "--static" in args:       # no execution: the planner's grasp margins only (sweep + rook grasp beside the castled king for the 4 tight cases)
    res["static_rook_grasp"] = [dict(case=k, seed=SEED, **rook_grasp(L, k, SEED)) for k in DEFAULT_CASES]
    res["sweep"] = sweep(L)
    out = Path(__file__).resolve().parents[2] / "results" / "piece_sets"
    json.dump(res, open(out / f"static_{name.replace('@', '_')}{'_sq%g' % sq_over if sq_over else ''}.json", "w"), indent=1, default=float)
    sys.exit(0)
if "--sweep-only" not in args:
    for key in cases:
        res["castles"].append(castle(L, key))
        c = res["castles"][-1]
        print(name, key, "OK" if c["ok"] else "FAIL", c["phase"], c["why"], "best clr", c["best_clearance_mm"], flush=True)
if "--castle-only" not in args:
    res["sweep"] = sweep(L)
    print(name, "sweep ok", sum(r["ok"] for r in res["sweep"]), "of", len(res["sweep"]))
out = Path(__file__).resolve().parents[2] / "results" / "piece_sets"
out.mkdir(parents=True, exist_ok=True)
tag = name.replace("@", "_") + (f"_sq{sq_over:g}" if sq_over else "") + (f"_seed{SEED}" if "--seed" in args else "") + ("_native" if "--native-ready" in args else "") + ("_log" if "--log" in args else "") + ("_" + "_".join(a for a in args if a in CASTLES) if any(a in CASTLES for a in args) else "") + ("_sweep" if "--sweep-only" in args else "")
json.dump(res, open(out / f"test_{tag}.json", "w"), indent=1, default=float)
