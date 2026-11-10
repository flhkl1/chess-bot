"""Text commands -> the prompt the checkpoint was trained on ("Move the king from e2 to e4").

The policy needs the king's current square in the prompt. The tracker remembers it between moves
(saved to a small JSON file), so "Move the king to b3" works once it knows where the king starts.
"""

import json
import re
from pathlib import Path

SQUARE = re.compile(r"\b([a-h][1-8])\b")
OTHER_PIECES = ("queen", "rook", "bishop", "knight", "pawn")


class CommandError(ValueError):
    pass


def parse(text: str):
    """-> (kind, source, target): kind is "move", "set" (tell it where the king is), "where" or "quit"."""
    t = re.sub(r"[.,!?;:]", " ", text.lower()).replace("-", " ")
    t = " ".join(t.split())
    if t in ("q", "quit", "exit"):
        return ("quit", None, None)
    if t.startswith("where"):
        return ("where", None, None)
    if any(p in t for p in OTHER_PIECES):
        raise CommandError("this checkpoint was only trained to move the king")
    for tok in re.findall(r"\b[a-z]\d+\b", t):
        if not SQUARE.fullmatch(tok):
            raise CommandError(f"'{tok}' is not a square (a1 to h8)")
    squares = SQUARE.findall(t)
    m = re.fullmatch(r"(the )?king (is )?(on|at) ([a-h][1-8])", t)
    if m:
        return ("set", None, m.group(4))
    if len(squares) == 1:
        return ("move", None, squares[0])
    if len(squares) == 2:
        src = re.search(r"from ([a-h][1-8])", t)
        if src:
            s = src.group(1)
            return ("move", s, squares[1] if squares[0] == s else squares[0])
        return ("move", squares[0], squares[1])
    raise CommandError("say e.g. 'Move the king to b3', 'the king is on e2', 'where' or 'quit'")


class KingTracker:
    """Where the king is, kept in a JSON file so it survives restarts."""

    def __init__(self, path):
        self.path = Path(path)
        self._square = json.loads(self.path.read_text())["king"] if self.path.exists() else None

    @property
    def square(self):
        return self._square

    @square.setter
    def square(self, sq):
        self._square = sq
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps({"king": sq}) + "\n")

    def prompt_for(self, cmd):
        """("move", src|None, dst) -> (prompt, src, dst)."""
        _, src, dst = cmd
        if src is None:
            if self._square is None:
                raise CommandError("I don't know where the king is: say e.g. 'the king is on e2' first")
            src = self._square
        elif self._square is not None and src != self._square:
            raise CommandError(f"I think the king is on {self._square}; if it is on {src}, "
                               f"say 'the king is on {src}' first")
        if src == dst:
            raise CommandError(f"the king is already on {dst}")
        return f"Move the king from {src} to {dst}", src, dst

    def moved(self, src, dst):
        self.square = dst
