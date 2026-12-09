"""Row-level spare-queen pool of the simul rail (layout_10ft_D.json: R{row}POOL, 2 white + 2 black queens SHARED by the row's four boards, audit 3 S11).

The pool is ROW state, owned by whoever runs the row's four games (the orchestrator), not per-board world state: a promotion on board A consumes a pool slot that board B then
cannot use. Each board's SimWorld holds its own copy of the queen bodies (one world per board), so `take` also asks the caller whether THIS world still has the body for the slot.
"""
from __future__ import annotations


class SparePool:
    def __init__(self, per_colour: int = 2):
        self.per_colour = per_colour
        self.taken = {}                 # (white, n) -> board id that consumed it

    def free(self, white: bool):
        """Free slot numbers of a colour (0-based within the colour: n 0, 1 are the slots of the file's R{row}POOL for white, 2, 3 for black)."""
        return [n for n in range(self.per_colour) if (white, n) not in self.taken]

    def take(self, white: bool, board: str = "", usable=lambda n: True):
        """Consume the first free slot of this colour for which usable(n) is true; None if there is none (the pool is empty for this colour)."""
        for n in self.free(white):
            if usable(n):
                self.taken[(white, n)] = board
                return n
        return None
