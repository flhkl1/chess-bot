"""Castling (O-O, O-O-O, both colours, FIDE order: king first, then the rook over it) and a start-position grasp sweep for one piece set on its
matching board with the long arm at layout.py recommended_gap().   python piece_sets_test.py SET [--castle-only|--sweep-only] [--square-mm X]
SET: a name from assets/piece_sets.json, 'kripner@57' (the sim's current x1.84 set) or 'kripner@30.9'. Writes results/piece_sets/test_<set>.json"""
import json, os, re, sys, time
from pathlib import Path
import chess, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import piece_sets as ps
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills, MIN_CLEAR
from ik_chess.player import Player
from ik_chess.world import SimWorld

name = sys.argv[1]
args = sys.argv[2:]
sq_over = float(args[args.index("--square-mm") + 1]) if "--square-mm" in args else None
BORDER = 0.025


def layout():
    if name.startswith("kripner@"):
        sq = float(name.split("@")[1]) * 1e-3
        return layout_for(sq, "long", border=BORDER, two_robots=True, near_gap=0.100, piece_set="kripner")
    return ps.layout_for_set(name, "long", square_mm=sq_over, border=BORDER)


FEN = "r3k2r/pppqbppp/2n1bn2/3pp3/3PP3/2N1BN2/PPPQBPPP/R3K2R {} KQkq - 0 1"
CASTLES = {"W_O-O": ("w", "e1g1"), "W_O-O-O": ("w", "e1c1"), "B_O-O": ("b", "e8g8"), "B_O-O-O": ("b", "e8c8")}


def world(L, seed=3):
    w = SimWorld(L, seed=seed, arm="long", offset_frac=0.10)
    w.reset_arms()
    return w


def castle(L, key):
    side, uci = CASTLES[key]
    b = chess.Board(FEN.format(side))
    mv = chess.Move.from_uci(uci)
    assert b.is_castling(mv)
    w = world(L)
    lines = []
    mos = [Skills(w, k, log=lines.append) for k in range(2)]
    for m in mos:
        m.log_ik = True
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
    return dict(case=key, uci=uci, ok=bool(r.ok), phase=r.phase, why=r.why[:120], err_mm=r.err_mm, knocked=list(r.knocked), wall_s=round(time.time() - t0),
                best_clearance_mm=max(cl) if cl else None, worst_clearance_mm=min(cl) if cl else None, n_clear_lines=len(cl),
                limiting_pairs=sorted(({"arm": k[0], "piece_geom": k[1], "worst_mm": min(v), "n": len(v)} for k, v in worst.items()), key=lambda x: x["worst_mm"])[:6],
                log_tail=lines[-8:])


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
            for q in plan["qs"]:
                d, wh = mo.cl.min_dist(mo.with_g(np.atleast_1d(q), plan["g_open"]), detail=True)
                if dmin is None or d < dmin:
                    dmin, who = d, wh
        rows.append(dict(sq=sq, piece=nm, arm=k, ok=bool(ok), clear_mm=None if plan is None else round(plan["clear"] * 1000, 2), tilt=None if plan is None else plan["tilt"],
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
    res["king_h_mm"] = PIECE_SETS["kripner"]["king"]["h"] * L.piece_scale * 1e3
cases = [a for a in args if a in CASTLES] or list(CASTLES)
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
tag = name.replace("@", "_") + (f"_sq{sq_over:g}" if sq_over else "") + ("_" + "_".join(a for a in args if a in CASTLES) if any(a in CASTLES for a in args) else "")
json.dump(res, open(out / f"test_{tag}.json", "w"), indent=1, default=float)
