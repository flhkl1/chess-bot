"""Measure the IK player in sim. Each trial: a random legal position (rare move types oversampled), a fresh world with a
sampled configuration (piece set, board style/size/border), pieces with random offsets and yaw, one move played
(victim removal, castling, en passant, promotion, return home), scored against ground truth.
One JSON line per trial -> --out.
  python scripts/eval_sim.py --out r.jsonl --trials 20 --mode wrist --seed 1
modes: oracle (ground-truth piece poses, FLAGGED upper bound), nowrist (square centre), wrist (wrist-camera refinement)
--adjust: re-centre pieces the wrist camera measures > 18 % of a square off-centre after placing.
--rot/--trans: hand-eye error applied to the wrist camera pose the refiner believes (deg, mm)."""
import argparse, json, sys, time
from pathlib import Path
import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import PIECE_SETS, default_square, layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player, move_kind  # noqa: E402
from ik_chess.reach import check_reach  # noqa: E402
from ik_chess.scene import STYLES, arm_name  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def random_position(rng, ply_max=70):
    b = chess.Board()
    for _ in range(int(rng.integers(4, ply_max))):
        mvs = list(b.legal_moves)
        if not mvs or b.is_game_over():
            break
        b.push(mvs[int(rng.integers(len(mvs)))])
    return b


def pick_move(b, rng, bias):
    mvs = list(b.legal_moves)
    kinds = [move_kind(b, m) for m in mvs]
    w = np.array([{"normal": 1.0, "capture": 2.0}.get(k, bias) for k in kinds])
    return mvs[int(rng.choice(len(mvs), p=w / w.sum()))]


def sample_config(rng, a):
    sq = a.square or float(rng.choice({'stock': [0.026, 0.028, 0.030], 'extended': [0.0309, 0.035, 0.040]}.get(arm_name(a.arm), [0.046, 0.050, 0.057])))
    cfg = dict(square=sq, piece_set=str(rng.choice(list(PIECE_SETS))), style=str(rng.choice(list(STYLES))),
               border=float(rng.choice([0.010, 0.015, 0.022])))
    for lo, hi in ((0.085, 0.11), (0.032, 0.040), (0.03, 0.04)):
        rng.uniform(lo, hi)                      # chess clocks were removed 2026-12-05; the three draws are consumed so every seed keeps its sampled configurations
    return cfg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--mode", default="wrist")
    ap.add_argument("--square", type=float, default=None)
    ap.add_argument("--arm", default="short", help="short (stock, default) | extended (+50/+50) | long (+125/+125, 57 mm boards) | ext:dU,dF")
    ap.add_argument("--offset", type=float, default=0.25)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--rare", type=float, default=10.0, help="weight of rare move types (castle, ep, promotion)")
    ap.add_argument("--adjust", action="store_true")
    ap.add_argument("--rot", type=float, default=0.0)
    ap.add_argument("--trans", type=float, default=0.0)
    ap.add_argument("--fixed", action="store_true", help="no diversity: default set/style")
    ap.add_argument("--retries", type=int, default=0, help="retry a failed move up to N times from the restored pre-move state (other grasp headings, narrower jaw)")
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    out = open(a.out, "a")
    for t in range(a.trials):
        b = random_position(rng)
        if b.is_game_over() or not list(b.legal_moves):
            continue
        mv = pick_move(b, rng, a.rare)
        cfg = dict(square=a.square or default_square(a.arm), piece_set="kripner", style="walnut", border=0.015) \
            if a.fixed else sample_config(rng, a)
        L = layout_for(cfg["square"], a.arm, robot_white=b.turn, border=cfg["border"], piece_set=cfg["piece_set"])
        try:
            w = SimWorld(L, seed=int(rng.integers(1 << 30)), offset_frac=a.offset, arm=a.arm, style=cfg["style"])
            w.reset_arms()
            mo = Skills(w, 0)
            ref = Refiner(w, a.rot, a.trans, seed=a.seed + t) if a.mode == "wrist" or a.adjust else None
            pl = Player(w, mo, a.mode, refiner=ref)
            pl.adjust = a.adjust
            pl.reset(b)
            bad = w.sanity()
        except (RuntimeError, IndexError) as e:
            print("setup failed", e, flush=True)
            continue
        if a.retries:
            r, nre = pl.play_with_retries(b, mv, a.retries)
        else:
            r, nre = pl.play(b, mv), 0
        rec = dict(tag=a.tag, arm=arm_name(a.arm), retries_allowed=a.retries, retries_used=nre, n74=getattr(pl, 'n74', 0), paused=getattr(pl, 'paused', False), restore=False, state_restores=0, eventual_ok_no_restore=bool(r.ok), n_7_4_events=getattr(pl, 'n74', 0), first_try_ok=bool(r.ok and nre == 0), mode=a.mode, adjust=a.adjust, rot=a.rot, trans=a.trans, trial=t, seed=a.seed, fen=b.fen(),
                   cfg=cfg, sanity_bad=bad, refine=mo.refine_log, **r.__dict__)
        out.write(json.dumps(rec, default=float) + "\n")
        out.flush()
        print(r.kind, r.uci, "OK" if r.ok else f"FAIL {r.phase}: {r.why}", f"err={r.err_mm:.1f}mm t={r.sim_s:.0f}s tilt={r.max_tilt:.0f}",
              flush=True)


if __name__ == "__main__":
    main()
