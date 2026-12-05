"""The person across the board, through a terminal: Enter hands the turn over, like pressing a chess clock."""
from __future__ import annotations

import chess

from .contracts import Stop, Task

QUIT = ("q", "quit", "exit", "stop")


class TerminalHuman:
    def __init__(self, inp=input, out=print):
        self.inp, self.out = inp, out

    def _in(self, prompt: str) -> str:
        a = self.inp(prompt).strip()
        if a.lower() in QUIT:
            raise Stop("the human stopped the match")
        return a

    def wait_turn(self, board: chess.Board) -> str:
        side = "White" if board.turn == chess.WHITE else "Black"
        return self._in(f"\nYour move ({side}, move {board.fullmove_number}): make it, take your hand away, press Enter "
                        "(or type it, e.g. e4; q = stop): ")

    def do(self, task: Task) -> None:
        self._in(f"  {task.text} Press Enter when done (q = stop): ")

    def ask(self, question: str) -> str:
        return self._in(question)

    def say(self, text: str) -> None:
        self.out(text)
