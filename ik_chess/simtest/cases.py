"""Randomized, reproducible test cases: a legal position, one move, a piece set, a board, a start scatter. `gen_case(seed)` is a pure function of its arguments."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field

import chess
import numpy as np

ARM_SQUARES = {"stock": (0.026, 0.028, 0.030), "extended": (0.0309, 0.035, 0.040), "long": (0.046, 0.050, 0.057)}
# piece sets that need external assets (OBJ libraries) are excluded unless asked for: the lathe/profile sets work everywhere
DEFAULT_SETS = ("kripner", "slim", "chunky", "tallking")


@dataclass
class Case:
    seed: int
    arm: str = "extended"
    square: float = 0.040
    piece_set: str = "kripner"
    style: str = "walnut"
    border: float = 0.015
    offset_frac: float = 0.25              # start scatter: random off-centre offset of every piece as a fraction of the square
    fen: str = chess.STARTING_FEN
    uci: str = "e2e4"
    mode: str = "oracle"                   # oracle | nowrist | wrist (see scripts/eval_sim.py)
    jaw_mu: float | None = None            # pad friction override (None: the scene default)
    extra: dict = field(default_factory=dict)      # free-form knobs for custom runners

    def to_json(self):
        return json.dumps(asdict(self), sort_keys=True)

    @staticmethod
    def from_json(s):
        d = json.loads(s)
        return Case(**d)

    @property
    def move(self):
        return chess.Move.from_uci(self.uci)

    def board(self):
        return chess.Board(self.fen)

    def describe(self):
        b = self.board()
        return f"seed {self.seed} {self.arm} sq {1000 * self.square:.0f}mm {self.piece_set} {b.san(self.move)} ({self.uci}) {self.fen}"


def random_position(rng, ply_max=70):
    """A random legal, non-terminal position reached by random play (an empty move list ends early)."""
    b = chess.Board()
    for _ in range(int(rng.integers(4, ply_max))):
        mvs = list(b.legal_moves)
        if not mvs or b.is_game_over():
            break
        b.push(mvs[int(rng.integers(len(mvs)))])
    if b.is_game_over() or not list(b.legal_moves):
        return random_position(rng, ply_max)
    return b


def move_kind(b, m):
    if b.is_castling(m):
        return "castle"
    if b.is_en_passant(m):
        return "en_passant"
    k = "capture" if b.is_capture(m) else "normal"
    return "promo_" + k if m.promotion else k


def pick_move(b, rng, rare=10.0, kinds=None):
    """Weighted move choice (rare kinds oversampled); `kinds` restricts to those move kinds when any such move exists."""
    mvs = list(b.legal_moves)
    ks = [move_kind(b, m) for m in mvs]
    if kinds:
        keep = [i for i, k in enumerate(ks) if k in kinds]
        if keep:
            mvs, ks = [mvs[i] for i in keep], [ks[i] for i in keep]
    w = np.array([{"normal": 1.0, "capture": 2.0}.get(k, rare) for k in ks])
    return mvs[int(rng.choice(len(mvs), p=w / w.sum()))]


def gen_case(seed: int, arm: str = "extended", piece_sets=DEFAULT_SETS, kinds=None, rare: float = 10.0, **overrides) -> Case:
    """One case, fully determined by (seed, arm, piece_sets, kinds, rare, overrides). Any Case field may be overridden (e.g. fen=, uci=, square=)."""
    from ik_chess.scene import STYLES
    rng = np.random.default_rng(seed)
    b = random_position(rng)
    mv = pick_move(b, rng, rare, kinds)
    sq = float(rng.choice(ARM_SQUARES[arm]))
    cfg = dict(seed=seed, arm=arm, square=sq, piece_set=str(rng.choice(list(piece_sets))), style=str(rng.choice(list(STYLES))),
               border=float(rng.choice([0.010, 0.015, 0.022])))
    for lo, hi in ((0.085, 0.11), (0.032, 0.040), (0.03, 0.04)):
        rng.uniform(lo, hi)                      # chess clocks were removed 2026-12-05; these three draws are consumed so every seed keeps its case (offset_frac, ...)
    cfg.update(offset_frac=float(rng.choice([0.10, 0.25])), fen=b.fen(), uci=mv.uci())
    cfg.update(overrides)
    return Case(**cfg)
