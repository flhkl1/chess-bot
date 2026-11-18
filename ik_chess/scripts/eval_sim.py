"""Measure the IK player in sim. Each trial: a position from a random legal game (rare move types oversampled),
pieces laid out with random offsets/yaws, one move played (removals, castling, ep, promotion, clock), scored against
ground truth. One JSON line per trial -> --out.
  python scripts/eval_sim.py --out results.jsonl --games 4 --trials 6 --mode oracle --square 0.0309 --scale 1.0"""
import argparse
import json
import sys
import time
from pathlib import Path

import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import DEFAULT  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player, move_kind  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--games", type=int, default=3)
ap.add_argument("--trials", type=int, default=6, help="moves per game")
ap.add_argument("--mode", default="oracle")
ap.add_argument("--square", type=float, default=DEFAULT.square)
ap.add_argument("--scale", type=float, default=1.0)
ap.add_argument("--offset", type=float, default=0.25)
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--tag", default="")
a = ap.parse_args()

L = DEFAULT.with_(square=a.square, piece_scale=a.scale)
rng = np.random.default_rng(a.seed)
READY = None


def random_position(rng, ply_max=60):
    b = chess.Board()
    for _ in range(int(rng.integers(4, ply_max))):
        mvs = list(b.legal_moves)
        if not mvs or b.is_game_over():
            break
        b.push(mvs[int(rng.integers(len(mvs)))])
    return b


def pick_move(b, rng):
    mvs = list(b.legal_moves)
    kinds = [move_kind(b, m) for m in mvs]
    w = np.array([{"normal": 1.0, "capture": 2.0}.get(k, 12.0) for k in kinds])
    return mvs[int(rng.choice(len(mvs), p=w / w.sum()))]


w = SimWorld(L, seed=a.seed, offset_frac=a.offset)
mo = Skills(w)
pl = Player(w, mo, a.mode)
q0, *_ = w.kin.solve([0.0, 0.17, 0.15], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
out = open(a.out, "a")
for g in range(a.games):
    for t in range(a.trials):
        b = random_position(rng)
        if b.is_game_over() or not list(b.legal_moves):
            continue
        mv = pick_move(b, rng)
        try:
            w.srv.set_pose(np.append(q0, 0.6))
            pl.reset(b)
        except RuntimeError:
            continue
        mo.held = None
        r = pl.play(b, mv)
        rec = dict(tag=a.tag, mode=a.mode, square=a.square, scale=a.scale, game=g, trial=t, fen=b.fen(), **r.__dict__)
        out.write(json.dumps(rec, default=float) + "\n")
        out.flush()
        print(r.kind, r.uci, "OK" if r.ok else f"FAIL {r.phase}: {r.why}", f"err={r.err_mm:.1f}mm", f"t={r.sim_s:.0f}s", flush=True)
