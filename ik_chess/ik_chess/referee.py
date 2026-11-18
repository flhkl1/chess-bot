"""Art. 7.5 for human-vs-robot play: decide from the OBSERVED occupancy (after the human's clock press) whether the human made a legal
move, and gate the robot: it moves only after a legal move, announces an illegal one and asks for a correction.

The observation is `{square_name: (color_bool, piece_letter)}` (from the sim ground truth, the overhead camera or the change-based
reader in src/pieces/rules). If only colours are known pass letters as None: matching then uses colour occupancy only and a
pawn promotion is assumed to be a queen unless the observation says otherwise.

FIDE (2023): 7.5.1 an illegal move is completed once the player has pressed the clock; the position before it is reinstated and the
replacing move must obey 4.3/4.7. 7.5.2 pawn to the last rank, clock pressed, no new piece: illegal, the pawn becomes a queen.
7.5.3 pressing the clock without a move is treated as an illegal move. 7.5.5 first completed illegal move: opponent gets two extra
minutes; second: the game is lost by that player (draw if the opponent cannot mate)."""
from __future__ import annotations

from dataclasses import dataclass, field

import chess


def occupancy(board: chess.Board, letters=True):
    return {chess.square_name(s): (p.color, p.symbol().upper() if letters else None) for s, p in board.piece_map().items()}


@dataclass
class Verdict:
    kind: str                       # legal | illegal | no_move | lost
    move: chess.Move | None = None
    robot_may_move: bool = False
    announce: str = ""
    article: str = ""
    extra_time_s: int = 0           # 7.5.5 compensation to the opponent
    pawn_to_queen: bool = False     # 7.5.2


@dataclass
class Referee:
    board: chess.Board
    illegal: dict = field(default_factory=lambda: {True: 0, False: 0})
    log: list = field(default_factory=list)

    def _match(self, obs, letters):
        out = []
        for mv in self.board.legal_moves:
            b = self.board.copy(stack=False)
            b.push(mv)
            if occupancy(b, letters) == _norm(obs, letters):
                out.append(mv)
        return out

    def submit(self, obs: dict, pressed: bool = True) -> Verdict:
        """The human has (maybe) moved and (maybe) pressed the clock. Returns the verdict; a legal move is pushed on `board`."""
        if not pressed:
            return Verdict("no_move", announce="waiting for the clock press")
        letters = all(v[1] is not None for v in obs.values())
        who = self.board.turn
        if _norm(obs, letters) == occupancy(self.board, letters):
            return self._illegal(who, "the clock was pressed without a move", "7.5.3")
        m = self._match(obs, letters)
        if len(m) > 1:                                    # colour-only observation: promotions to Q/R/B/N look alike -> queen
            m = [x for x in m if x.promotion in (None, chess.QUEEN)] or m
        if m:
            self.board.push(m[0])
            self.log.append(("legal", m[0].uci()))
            return Verdict("legal", m[0], True)
        # 7.5.2: a pawn standing on the last rank
        last = [s for s, (c, t) in obs.items() if t in ("P",) and s[1] in "18" and c == who]
        if last:
            fixed = {**obs, last[0]: (who, "Q")}
            m = self._match(fixed, True)
            if m:
                v = self._illegal(who, f"pawn on {last[0]} was not replaced by a piece: it becomes a queen after reinstating the position", "7.5.2")
                v.pawn_to_queen = True
                return v
        diff = sorted(s for s in set(obs) | set(occupancy(self.board)) if obs.get(s) != occupancy(self.board).get(s))
        return self._illegal(who, f"no legal move produces the observed position (squares changed: {', '.join(diff)})", "7.5.1")

    def _illegal(self, who, why, art):
        self.illegal[who] += 1
        n = self.illegal[who]
        self.log.append(("illegal", why))
        if n >= 2:
            return Verdict("lost", announce=f"Second completed illegal move ({why}): {'White' if who else 'Black'} loses the game.", article="7.5.5")
        return Verdict("illegal", robot_may_move=False, article=art, extra_time_s=120,
                       announce=f"Illegal move ({why}). Please reinstate the position before your move and play a legal move. I will not move until then; +2 minutes for me (Art. 7.5.5).")


def _norm(obs, letters):
    return {s: (c, t if letters else None) for s, (c, t) in obs.items()}
