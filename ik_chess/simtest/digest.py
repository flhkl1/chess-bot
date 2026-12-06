"""Play a short game (a list of UCI moves) in a fresh world and print a JSON line: sha256 of the commanded joint stream, the per-ply results.
    python -m simtest.digest [--arm extended] [--seed 5] [--moves e2e4,e7e5]
Used by tests/test_determinism.py in two interpreters with different PYTHONHASHSEED values: the lines must be identical."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import chess  # noqa: E402

from simtest import trace as _trace  # noqa: E402
from simtest.cases import Case  # noqa: E402
from simtest.runner import build  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", default="extended")
    ap.add_argument("--square", type=float, default=0.040)
    ap.add_argument("--seed", type=int, default=5)
    ap.add_argument("--moves", default="e2e4,e7e5")
    a = ap.parse_args(argv)
    case = Case(seed=a.seed, arm=a.arm, square=a.square)
    w, mo, pl, b = build(case)
    tr = _trace.attach(w, pl.skills, clear_every=0)
    plies = []
    for u in a.moves.split(","):
        mv = chess.Move.from_uci(u)
        r = pl.play(b, mv)
        b.push(mv)
        plies.append(dict(uci=r.uci, ok=bool(r.ok), phase=r.phase, err_mm=round(float(r.err_mm), 6), sim_s=round(float(r.sim_s), 6)))
    print(json.dumps(dict(digest=tr.digest(), ticks=len(tr.t), plies=plies)))


if __name__ == "__main__":
    main()
