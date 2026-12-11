"""A human-vs-robot match is four roles and the few values they pass between them. The loop (loop.py) is written against these
only; the real rig (eyes.py, hands.py, engine.py, human.py) and the test doubles (fakes.py) both implement them.

  Engine  picks the robot's move.
  Eyes    read the board from the fixed cameras: which squares hold a piece, its colour, where it stands.
  Hands   the robot arm: play one move on the board, start and end at rest (out of the cameras' way).
  Human   the person across the board: hands the turn over, is told things, is asked things.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import chess


class Stop(Exception):
    """The human ended the match (q at a prompt), or an e-stop: the arm holds where it is."""


@dataclass(frozen=True)
class Seen:
    """One occupied square as the cameras read it."""
    white: bool                                   # the piece's colour
    conf: float = 1.0                             # 0..1: how sure the reader is that a piece stands there at all
    sure_colour: bool = True                      # False: the colour read sits near the black / white split
    xy: tuple[float, float] | None = None         # where its base stands (m, the board layout's frame); None: not measured


Read = dict          # {square name: Seen}; a square that is not a key reads empty


@dataclass
class Played:
    """What the arm did with one move."""
    done: bool                     # the move stands on the board, made by the arm
    missed: str | None = None      # the square whose pick closed on nothing (the arm is back at rest, the board as before)
    stuck: bool = False            # stopped mid-move (an abort): the arm holds where it stopped, maybe holding a piece
    plan_s: float = 0.0
    motion_s: float = 0.0
    why: str = ""


class Engine(Protocol):
    def choose(self, board: chess.Board) -> chess.Move: ...
    def close(self) -> None: ...


class Eyes(Protocol):
    def read(self, harder: bool = False) -> Read: ...          # harder: more frames and passes, for a read that fits no move cleanly
    def learn(self, board: chess.Board, read: Read) -> None: ...  # the board is known to show `board`: re-fit the colour split on it


class Hands(Protocol):
    def play(self, board: chess.Board, move: chess.Move, read: Read | None = None, tray: tuple = ()) -> Played: ...
    # board: before the move; read: where the pieces stand (None: the square centres); tray: the robot's captures so far, in order
    def rest(self, board: chess.Board) -> None: ...             # to the rest pose (board: what stands on it now)
    def recover(self, board: chess.Board, move: chess.Move) -> str: ...    # after a stuck move, once the human has cleared the gripper:
    # back to rest; '' when there, else why not (the arm holds where it is: report and pause, never raise)


@dataclass
class Task:
    """Something the human does by hand before the match goes on (Enter when done)."""
    text: str
    move: chess.Move | None = None      # the robot's move the human makes for it (the arm could not)


class Human(Protocol):
    def wait_turn(self, board: chess.Board) -> str: ...         # blocks until the human hands over: '' = read the board, else a typed move
    def do(self, task: Task) -> None: ...
    def ask(self, question: str) -> str: ...
    def say(self, text: str) -> None: ...
