"""The rules side of a match, pure (no camera, no arm): the position, whose turn it is, the robot's captures in the order its tray
fills, which legal move a camera read shows, and where the board disagrees with the position."""
from __future__ import annotations

from dataclasses import dataclass, field

import chess
import chess.pgn

from .contracts import Read

WEAK = 0.15            # a reader box under this confidence only says "maybe a piece"
CLEAN = 1.0            # a read fits a move cleanly when at most this much of it is off ...
MARGIN = 2.0           # ... and the runner-up fits worse by this much (two legal moves differ on >= 2 squares)


@dataclass
class Mismatch:
    square: str
    what: str
    cost: float        # 1: a clear disagreement; less for a weak box or a colour near the split


@dataclass
class Inference:
    """Which legal move a read shows. `move` is None while the board shows no move yet, or when the read is not clean."""
    move: chess.Move | None
    seen_nothing: bool                                  # the read fits the position before any move at least as well
    ranked: list = field(default_factory=list)          # [(cost, move, [Mismatch])], best first

    @property
    def cost(self):
        return self.ranked[0][0] if self.ranked else float("inf")


def _colour(white):
    return "white" if white else "black"


def mismatches(board: chess.Board, read: Read) -> list[Mismatch]:
    """Every square where `read` disagrees with `board`."""
    exp = {chess.square_name(s): p.color for s, p in board.piece_map().items()}
    out = []
    for sq in sorted(set(exp) | set(read)):
        e, o = exp.get(sq), read.get(sq)
        if o is None:
            out.append(Mismatch(sq, f"no piece seen (expected {_colour(e)})", 1.0))
        elif e is None:
            out.append(Mismatch(sq, f"a {_colour(o.white)} piece seen (expected empty)", 0.25 if o.conf < WEAK else 1.0))
        elif o.white != e:
            out.append(Mismatch(sq, f"the piece looks {_colour(o.white)} (expected {_colour(e)})",
                                0.5 if (o.conf < WEAK or not o.sure_colour) else 1.0))
    return out


def serious(mm: list[Mismatch]) -> list[Mismatch]:
    """The disagreements worth a person's attention (not a weak box on an empty square)."""
    return [m for m in mm if m.cost >= 0.5]


def say(mm: list[Mismatch], n=4) -> str:
    return "; ".join(f"{m.square} {m.what}" for m in mm[:n]) + (f" (+{len(mm) - n} more)" if len(mm) > n else "")


def infer(board: chess.Board, read: Read) -> Inference:
    """The legal move whose resulting position fits `read` best. Promotions are read as a queen (the cameras cannot tell the piece)."""
    ranked = []
    for mv in board.legal_moves:
        if mv.promotion not in (None, chess.QUEEN):
            continue
        b = board.copy(stack=False)
        b.push(mv)
        mm = mismatches(b, read)
        ranked.append((sum(m.cost for m in mm), mv, mm))
    ranked.sort(key=lambda r: r[0])
    still = sum(m.cost for m in mismatches(board, read))
    if not ranked or still <= ranked[0][0]:
        return Inference(None, True, ranked)
    second = ranked[1][0] if len(ranked) > 1 else float("inf")
    sure = ranked[0][0] <= CLEAN and second - ranked[0][0] >= MARGIN
    return Inference(ranked[0][1] if sure else None, False, ranked)


def parse_move(board: chess.Board, text: str) -> chess.Move | None:
    """A typed move, SAN or UCI ('e4', 'Nf3', 'nf3', 'g1f3'), or None."""
    t = text.strip()
    if not t:
        return None
    for f in (board.parse_san, board.parse_uci):
        try:
            return f(t)
        except ValueError:
            pass
    if t[0] in "nbrqk":
        try:
            return board.parse_san(t[0].upper() + t[1:])
        except ValueError:
            return None
    return None


class Referee:
    """The game as it stands. `tray`: what the robot has captured, in the order its tray fills ((white, 'P'|'N'|...) per piece): the
    twin parks those pieces in its tray slots in that order. The pieces the human captures leave the board with the human."""

    def __init__(self, robot: chess.Color = chess.BLACK, board: chess.Board | None = None):
        self.board = board if board is not None else chess.Board()
        self.robot = robot
        self.tray: list[tuple[bool, str]] = []

    @property
    def robot_to_move(self) -> bool:
        return self.board.turn == self.robot

    def over(self) -> bool:
        return self.board.is_game_over(claim_draw=True)

    def push(self, mv: chess.Move):
        b = self.board
        if b.turn == self.robot and b.is_capture(mv):
            sq = mv.to_square if not b.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))
            p = b.piece_at(sq)
            self.tray.append((p.color == chess.WHITE, p.symbol().upper()))
        b.push(mv)

    def san(self, mv: chess.Move) -> str:
        return self.board.san(mv)

    def pgn(self, human="human", robot="robot") -> str:
        g = chess.pgn.Game.from_board(self.board)
        white, black = (robot, human) if self.robot == chess.WHITE else (human, robot)
        g.headers.update(Event="human vs robot, real board", White=white, Black=black)
        return str(g) + "\n"
