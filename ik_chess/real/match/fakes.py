"""Test doubles for the four roles, around a `World`: the physical board the cameras would see. The scripted human makes its moves
on the world, the hands make the robot's moves there, the eyes read it back. With hands.FastHands on a dry-run session (the twin
plans every robot move, nothing moves) this runs a whole match end to end without the rig."""
from __future__ import annotations

import chess

from .contracts import Played, Seen, Task


class World:
    def __init__(self, board: chess.Board | None = None):
        self.board = (board or chess.Board()).copy()


class TruthEyes:
    """Reads the world exactly; `drop` / `flip`: squares read empty / in the wrong colour (a bad read)."""

    def __init__(self, world: World, drop=(), flip=()):
        self.world, self.drop, self.flip = world, set(drop), set(flip)
        self.reads = 0

    def read(self, harder=False):
        self.reads += 1
        out = {}
        for s, p in self.world.board.piece_map().items():
            n = chess.square_name(s)
            if n not in self.drop:
                out[n] = Seen(white=(p.color == chess.WHITE) != (n in self.flip))
        return out

    def learn(self, board, read):
        pass


class ScriptedEngine:
    """Plays the given moves (uci) in order: a recorded game's moves for the robot's side."""

    def __init__(self, moves):
        self.moves = iter(moves)

    def choose(self, board):
        return chess.Move.from_uci(next(self.moves))

    def close(self):
        pass


class ScriptedHuman:
    """Makes its moves (uci) on the world when it is asked for its turn and hands over with Enter (or types them, typed=True).
    Does every task it is given: a move it is asked to make for the robot goes onto the world. Stops (StopIteration) when out of moves."""

    def __init__(self, world: World, moves, typed=False, echo=None):
        self.world, self.moves, self.typed = world, iter(moves), typed
        self.said, self.tasks, self.asked = [], [], []
        self.echo = echo or (lambda text: None)          # print: show the match as a person would see it

    def wait_turn(self, board):
        mv = chess.Move.from_uci(next(self.moves))
        self.world.board.push(mv)
        return mv.uci() if self.typed else ""

    def do(self, task: Task):
        self.tasks.append(task.text)
        self.echo(f"  [human does] {task.text}")
        if task.move is not None and self.world.board.move_stack[-1:] != [task.move]:
            self.world.board.push(task.move)

    def ask(self, question):
        self.asked.append(question)
        self.echo(f"  [human asked] {question}")
        return ""

    def say(self, text):
        self.said.append(text)
        self.echo(text)


class WorldHands:
    """Any Hands: a move it reports done is made on the world (dry-run FastHands plan in the twin; the world is what the eyes see)."""

    def __init__(self, inner, world: World):
        self.inner, self.world = inner, world

    def play(self, board, move, read=None, tray=()):
        p = self.inner.play(board, move, read, tray)
        if p.done:
            self.world.board.push(move)
        return p

    def rest(self, board):
        self.inner.rest(board)

    def recover(self, board, move):
        return self.inner.recover(board, move)

    def __getattr__(self, k):                  # everything else (the rest pose, where the arm is) is the inner hands'
        return getattr(self.inner, k)


class PerfectHands:
    """Every move done instantly; `miss` / `fail` / `stuck`: plies (0-based, the robot's) whose first pick misses / that cannot be planned /
    that stop mid-move; `no_way_back`: how many recovers find no way back to rest before one does."""

    def __init__(self, miss=(), fail=(), stuck=(), no_way_back=0):
        self.miss, self.fail, self.stuck, self.n, self.calls = set(miss), set(fail), set(stuck), 0, []
        self.no_way_back, self.recovers = no_way_back, 0

    def play(self, board, move, read=None, tray=()):
        self.calls.append((move.uci(), tuple(tray)))
        k = self.n
        if k in self.miss:
            self.miss.discard(k)
            return Played(False, missed=chess.square_name(move.from_square), plan_s=0.1, motion_s=2.0)
        self.n += 1
        if k in self.fail:
            return Played(False, why="no plan")
        if k in self.stuck:
            return Played(False, stuck=True, why="stall: the arm is 41 mm off its expected pose")
        return Played(True, plan_s=0.1, motion_s=3.0)

    def rest(self, board):
        pass

    def recover(self, board, move):
        self.recovers += 1
        if self.recovers <= self.no_way_back:
            return "no way back to rest: no clear way back to rest: up 0 cm: -1.0 mm (arm / w_P_2)"
        return ""
