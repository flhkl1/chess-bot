"""#189 task 2: the near-piece / stall guard on the logged real runs WITH a reconstructed planned clearance.
The code that ran (nov21 branch, pre-merge planner) had no Plan.clear_m / kinds at all, so the clearance is reconstructed with the CURRENT planner's own clearance function (`motion._exec_clear`: every piece but the handled one,
the clock, trays and the floor) evaluated on the logged COMMANDED poses, on a twin whose board is the real one at that move (relocate: the single detected piece at its measured offset; game: the pgn replayed).
Kinds: rows between 2.5 s before the jaw first closes and 3 s after it last opens are near-piece (any kind but move / park), the rest are free space; with --all-near every row of a move plan is near (upper bound).
Limit per row = min(stall 40, max(near floor 5, 0.5 * min clearance within +-0.2 s)) when near, else the stall limit 40 mm (replay.py).
  python servo_fit_guard.py DS.npz RUNS_DIR FIT.json OUT.json"""
import json, os, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(HERE))
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
from nov21_validate import build  # noqa: E402
from servo_fit_lib import load_dataset, plan_slices, hp_mm, STALL_RUN  # noqa: E402
from servo_fit_eval import tp  # noqa: E402
from real.servo_model import tracking_lag_series  # noqa: E402

DS, RUNS, FIT, OUT = sys.argv[1:5]
cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json")); tw = s.twin
R = load_dataset(DS, RUNS)
F = json.load(open(FIT))
RUNS = Path(RUNS)
reloc_dirs = sorted(p for p in RUNS.glob("relocate_2026*") if (p / "pieces.json").exists() and json.load(open(p / "pieces.json")))


def board_and_offsets(r, name, run):
    """-> (board before the robot's move, {square: xy offset}) or None"""
    mv = name.split()[1]
    ev = [json.loads(l) for l in open(RUNS / r / "events.jsonl")]
    if (RUNS / r / "game.pgn").exists():
        b = chess.Board()
        for e in ev:
            if e.get("event") in ("human_move",):
                b.push_uci(e["move"])
            elif e.get("event") == "robot_choice":
                if e["move"] == mv:
                    return b.copy(), {}
                b.push_uci(e["move"])
        return None
    started = r  # run id = YYYYMMDD_HHMMSS
    cand = [p for p in reloc_dirs if p.name.split("_", 1)[1] < started]
    if not cand:
        return None
    pc = json.load(open(cand[-1] / "pieces.json"))
    pc = [p for p in pc if p["square"] == mv[:2]] or pc
    p = pc[0]
    b = chess.Board(None)
    b.set_piece_at(chess.parse_square(p["square"]), chess.Piece(chess.PIECE_NAMES.index(p["piece"]), chess.WHITE if p["colour"] == "white" else chess.BLACK))
    b.turn = b.piece_at(chess.parse_square(p["square"])).color
    return b, {p["square"]: np.array(p["centre_mm"], float) / 1000.0}


def clearance_series(board, offs, q6, mv):
    frm = chess.parse_square(mv[:2])
    tw._offsets = dict(offs)
    tw._begin(q6[0], board)
    nm = tw.player.sq2name.get(frm)
    tw.mo.focus = nm
    tw.mo.held = None
    return np.array(tw.mo._exec_clear(list(q6)))


def phase_near(t, jaw_deg, pre=2.5, post=3.0):
    n = len(t)
    dj = np.r_[0, np.diff(jaw_deg)]
    closing = np.flatnonzero(dj < -0.15)
    opening = np.flatnonzero(dj > 0.15)
    m = np.zeros(n, bool)
    if len(closing):
        a = t[closing[0]] - pre
        b = t[opening[-1]] + post if len(opening) and opening[-1] > closing[0] else t[closing[-1]] + post
        m = (t >= a) & (t <= b)
    return m


res = {}
ARR = {}
for r, run in R.items():
    P = tp(F["folds"][F["groups"][r]]) if r in F["groups"] else tp(F["all"])
    rows = []
    for name, a, b in plan_slices(run):
        t, c, m = run["t"][a:b], run["cmd"][a:b], run["meas"][a:b]
        ref = c[:, :5] - (c[0, :5] - m[0, :5])
        hm = hp_mm(tw.points_of, ref, m[:, :5] - ref, t, every=1)
        gt = run["gc"][a:b]
        pm = c[:, :5] - tracking_lag_series(t, c[:, :5], gt, P)
        refp = c[:, :5] - (c[0, :5] - pm[0])
        hpred = hp_mm(tw.points_of, refp, pm - refp, t, every=1)
        rec = dict(run=r, plan=name, rows=int(b - a), max_meas=float(np.nanmax(hm)), max_pred=float(np.nanmax(hpred)))
        if name.startswith("move "):
            bo = board_and_offsets(r, name, run)
            if bo is not None:
                clr = clearance_series(bo[0], bo[1], c, name.split()[1]) * 1000.0
                w = int(0.2 / max(np.median(np.diff(t)), 1e-3))
                cmin = np.array([clr[max(0, i - w):i + w + 1].min() for i in range(len(clr))])
                ARR[f'{r}|{name}|t'] = t; ARR[f'{r}|{name}|clear_mm'] = clr; ARR[f'{r}|{name}|cmin_mm'] = cmin; ARR[f'{r}|{name}|hp_meas'] = hm; ARR[f'{r}|{name}|hp_pred'] = hpred
                near = phase_near(t, np.degrees(c[:, 5]))
                for tag, nr in (("phase", near), ("all_near", np.ones(len(t), bool))):
                    lim = np.where(nr, np.minimum(40.0, np.maximum(5.0, 0.5 * cmin)), 40.0)
                    over_m, over_p = hm > lim, hpred > lim
                    rec[tag] = dict(near_rows=int(nr.sum()), min_clear_mm=float(clr[nr].min()) if nr.any() else None, min_limit_mm=float(lim.min()),
                                    meas_ticks_over=int(np.nansum(over_m)), meas_worst_margin_mm=float(np.nanmin(lim - hm)), pred_ticks_over=int(np.nansum(over_p)), pred_worst_margin_mm=float(np.nanmin(lim - hpred)),
                                    meas_max_near=float(np.nanmax(np.where(nr, hm, np.nan))) if nr.any() else None)
        else:   # hover / arm moves / handeye: kind move or park: the free-space stall limit
            rec["free_space"] = dict(meas_ticks_over_40=int(np.nansum(hm > 40.0)), pred_ticks_over_40=int(np.nansum(hpred > 40.0)))
        rows.append(rec)
        print(json.dumps({k: v for k, v in rec.items()}), flush=True)
    res[r] = rows
json.dump(res, open(OUT, "w"), indent=1)
np.savez_compressed(OUT.replace('.json', '_series.npz'), **ARR)
