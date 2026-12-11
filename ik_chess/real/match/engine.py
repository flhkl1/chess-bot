"""The robot's chess: Stockfish over UCI, at a set strength and a short, fixed think time (it counts in the 10 s a move may take)."""
from __future__ import annotations

import shutil
from pathlib import Path

import chess
import chess.engine

CANDIDATES = ("stockfish", "/usr/games/stockfish", str(Path.home() / "Desktop/chess/chess-bot/third_party/stockfish/usr/games/stockfish"))
ELO_RANGE = (1320, 3190)          # Stockfish 16's UCI_Elo range


def find(path: str | None = None) -> str:
    for c in ([path] if path else []) + list(CANDIDATES):
        p = shutil.which(c) or (c if Path(c).is_file() else None)
        if p:
            return p
    raise FileNotFoundError("no Stockfish found: pass --engine /path/to/stockfish")


class Stockfish:
    def __init__(self, path: str | None = None, elo: int = 1500, think_s: float = 0.5):
        self.path = find(path)
        self.think_s = think_s
        self.eng = chess.engine.SimpleEngine.popen_uci(self.path)
        self.elo = int(min(max(elo, ELO_RANGE[0]), ELO_RANGE[1])) if elo else None
        if self.elo:
            self.eng.configure({"UCI_LimitStrength": True, "UCI_Elo": self.elo})

    def __str__(self):
        return f"{self.eng.id.get('name', 'engine')} {'at Elo %d' % self.elo if self.elo else 'at full strength'}, {self.think_s:g} s a move"

    def choose(self, board: chess.Board) -> chess.Move:
        return self.eng.play(board, chess.engine.Limit(time=self.think_s)).move

    def close(self):
        self.eng.quit()
