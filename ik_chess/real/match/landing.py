"""Where the arm really puts a piece, measured square by square (the pawn tour, tour.py), and the aim that corrects it.

The board model and the arm's kinematics put the jaw 4-8 mm from where the twin thinks it is on many squares (2026-12-05: touch fit,
leave-one-out median 7.5 mm; a 41-square wrist survey left 4.3 mm RMS after a rigid shift), and the board grasp tolerates ~2 mm. The
tour sends a pawn to every square's centre and the overhead camera measures where it landed: e(sq) = landed - commanded. To put a piece
on xy the arm is then sent to aim(xy) = xy - e(xy), and a piece the camera sees at xy is picked at aim(xy) too (the same error, the same
fix). e between square centres is bilinear in the board's file / rank coordinates."""
from __future__ import annotations

import json
from pathlib import Path

import chess
import numpy as np


class Landing:
    def __init__(self, err: dict, L):
        """err: {square: (ex, ey) m} measured landing errors; L: the board layout (its square_xy defines the grid)."""
        self.err, self.L = {k: np.asarray(v, float) for k, v in err.items()}, L
        names = list(chess.SQUARE_NAMES)
        P = np.array([L.square_xy(n) for n in names], float)
        F = np.array([[chess.square_file(chess.parse_square(n)), chess.square_rank(chess.parse_square(n)), 1.0] for n in names])
        self._to_fr, *_ = np.linalg.lstsq(np.c_[P, np.ones(len(P))], F[:, :2], rcond=None)     # xy -> (file, rank), affine
        E = np.full((8, 8, 2), np.nan)
        for n, e in self.err.items():
            s = chess.parse_square(n)
            E[chess.square_file(s), chess.square_rank(s)] = e
        if np.isnan(E).any():                       # a square the tour did not measure: the mean of its measured neighbours, else of all
            mean = np.nanmean(E.reshape(-1, 2), axis=0) if self.err else np.zeros(2)
            for f in range(8):
                for r in range(8):
                    if np.isnan(E[f, r]).any():
                        nb = [E[a, b] for a in range(max(f - 1, 0), min(f + 2, 8)) for b in range(max(r - 1, 0), min(r + 2, 8))
                              if not np.isnan(E[a, b]).any()]
                        E[f, r] = np.mean(nb, axis=0) if nb else mean
        self.E = E

    def e(self, xy) -> np.ndarray:
        f, r = np.clip(np.r_[np.asarray(xy, float)[:2], 1.0] @ self._to_fr, 0.0, 7.0)
        f0, r0 = int(min(np.floor(f), 6)), int(min(np.floor(r), 6))
        u, v = f - f0, r - r0
        E = self.E
        return (1 - u) * (1 - v) * E[f0, r0] + u * (1 - v) * E[f0 + 1, r0] + (1 - u) * v * E[f0, r0 + 1] + u * v * E[f0 + 1, r0 + 1]

    def aim(self, xy) -> np.ndarray:
        return np.asarray(xy, float)[:2] - self.e(xy)

    @classmethod
    def load(cls, path, L):
        p = Path(path)
        if not p.exists():
            return None
        d = json.loads(p.read_text())
        return cls({k: np.asarray(v, float) / 1000.0 for k, v in d["err_mm"].items()}, L)

    @staticmethod
    def save(path, err_mm: dict, meta: dict):
        Path(path).write_text(json.dumps({**meta, "err_mm": {k: [round(float(a), 2) for a in v] for k, v in err_mm.items()}}, indent=1) + "\n")


def landing_path(cfg):
    return f"calib/landing_{cfg.arm}.json"
