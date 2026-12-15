"""The match: the human and the robot take turns until the game ends. Written against the four roles in contracts.py only.

The clock (Jack, 2026-12-05): a robot move has 10 s from the human's hand-over (Enter) until the arm is back at rest. Reading the
human's move, the engine, planning and the motion all count. The board check after the robot's move runs while the human thinks.
A missed pick is retried once from a fresh read; after that, or when the arm cannot plan the move, the human makes it by hand."""
from __future__ import annotations

import time
from dataclasses import asdict, dataclass

import chess
import numpy as np

from .contracts import Engine, Eyes, Hands, Human, Read, Stop, Task
from .referee import Referee, infer, mismatches, parse_move, say, serious

CAP_S = 10.0


@dataclass
class RobotTiming:
    ply: int
    san: str
    read_s: float          # the human's move read from the cameras (0 when it was typed)
    engine_s: float
    plan_s: float
    motion_s: float
    total_s: float         # hand-over to the arm at rest
    retried: bool
    by_hand: bool

    @property
    def over_cap(self):
        return self.total_s > CAP_S


class Match:
    def __init__(self, ref: Referee, engine: Engine, eyes: Eyes, hands: Hands, human: Human, event=None, save=None, now=time.monotonic):
        self.ref, self.engine, self.eyes, self.hands, self.human = ref, engine, eyes, hands, human
        self.event = event or (lambda kind, **kw: None)
        self.save = save or (lambda ref: None)
        self.now = now
        self.timings: list[RobotTiming] = []

    # ---- the game ---------------------------------------------------------------------------------
    def run(self, max_plies: int = 400) -> chess.Outcome | None:
        side = "Black" if self.ref.robot == chess.BLACK else "White"
        self.human.say(f"You play {'White' if side == 'Black' else 'Black'}, the robot plays {side}. Put the pieces you capture "
                       "away from the board; the robot keeps its captures in its tray.")
        self.hands.rest(self.ref.board)
        self.check_board("before the start")
        handover, read, read_s = None, None, 0.0
        for _ in range(max_plies):
            if self.ref.over():
                break
            if self.ref.robot_to_move:
                self.robot_turn(handover, read, read_s)
                handover, read, read_s = None, None, 0.0
            else:
                handover, read, read_s = self.human_turn()
        out = self.ref.board.outcome(claim_draw=True)
        self.human.say(f"\nGame over: {out.result()} ({out.termination.name.lower().replace('_', ' ')})" if out else "\nstopped")
        self.human.say(self.summary())
        return out

    # ---- the human's turn -------------------------------------------------------------------------
    def human_turn(self) -> tuple[float, Read | None, float]:
        """-> (the hand-over time, the read the move came from (None if typed), the read's seconds)."""
        board = self.ref.board
        while True:
            typed = self.human.wait_turn(board)
            t0 = self.now()
            read = None
            if typed:
                mv = parse_move(board, typed)
                if mv is None:
                    self.human.say(f"  {typed!r} is not a legal move here")
                    continue
            else:
                mv, read = self.read_move()
                if mv is None:
                    continue
            read_s = self.now() - t0
            if mv.promotion:
                mv = chess.Move(mv.from_square, mv.to_square, promotion=self._promotion())
            self.event("human_move", uci=mv.uci(), san=board.san(mv), read_s=round(read_s, 3), typed=bool(typed))
            self.ref.push(mv)
            self.save(self.ref)
            return t0, read, read_s

    def read_move(self) -> tuple[chess.Move | None, Read]:
        board = self.ref.board
        read = self.eyes.read()
        inf = infer(board, read)
        if inf.move is None and not inf.seen_nothing:          # not a clean fit: a harder look before judging
            read = self.eyes.read(harder=True)
            inf = infer(board, read)
        self.event("read_move", move=inf.move.uci() if inf.move else None, cost=inf.cost, seen_nothing=inf.seen_nothing,
                   top=[(round(c, 2), m.uci()) for c, m, _ in inf.ranked[:3]])
        if inf.seen_nothing:
            off = serious(mismatches(board, read))
            self.human.say("  I don't see a move on the board yet" + (f" (the read is off on: {say(off)})" if off else ""))
            return None, read
        if inf.move is not None:
            mm = inf.ranked[0][2]
            self.human.say(f"  you played {board.san(inf.move)}" + (f"   (one square reads oddly: {say(mm)})" if mm else ""))
            return inf.move, read
        opts = inf.ranked[:3]
        lines = "\n".join(f"   {i}) {board.san(m):8s} {c:g} square(s) off" + (f": {say(mm, 3)}" if mm else "") for i, (c, m, mm) in enumerate(opts, 1))
        a = self.human.ask(f"  I am not sure what you played. Closest fits:\n{lines}\n  Enter = 1, or 2 / 3, or type your move, r = look again: ")
        if a.lower() == "r":
            return None, read
        if a in ("", "1", "2", "3"):
            return opts[int(a or 1) - 1][1], read
        mv = parse_move(board, a)
        if mv is None:
            self.human.say(f"  {a!r} is not a legal move here")
        return mv, read

    def _promotion(self) -> chess.PieceType:
        a = self.human.ask("  Promote to? q / r / b / n (Enter = queen): ").lower()
        return {"r": chess.ROOK, "b": chess.BISHOP, "n": chess.KNIGHT}.get(a[:1], chess.QUEEN)

    # ---- the robot's turn -------------------------------------------------------------------------
    def robot_turn(self, handover: float | None = None, read: Read | None = None, read_s: float = 0.0):
        board = self.ref.board
        t0 = handover if handover is not None else self.now()
        te = self.now()
        mv = self.engine.choose(board)
        engine_s = self.now() - te
        san = board.san(mv)
        self.human.say(f"\nRobot plays {san} ({mv.uci()}). Hands off the board.")
        played = self.hands.play(board, mv, read, tuple(self.ref.tray))
        retried = False
        if played.missed:                                      # the arm is back at rest, the board as before: look again, once
            retried = True
            self.human.say(f"  missed the piece on {played.missed}: looking again")
            self.event("robot_miss", uci=mv.uci(), square=played.missed)
            first = played
            played = self.hands.play(board, mv, self.eyes.read(), tuple(self.ref.tray))
            played.plan_s += first.plan_s
            played.motion_s += first.motion_s
        if played.stuck:
            self.event("robot_stuck", uci=mv.uci(), why=played.why)
            self.human.do(Task(f"The arm stopped mid-move ({played.why}). Take any piece out of the gripper and keep your hands clear; "
                               "the arm then goes back to rest."))
            lost = self.hands.recover(board, mv)
            if lost:                                           # no way back found: the arm holds where it is; say so, wait, try once more
                self.event("robot_recover", uci=mv.uci(), ok=False, why=lost)
                self.human.do(Task(f"The arm could not find its way back to rest ({lost}). It holds where it is: clear its way, "
                                   "then it tries once more."))
                lost = self.hands.recover(board, mv)
                if lost:
                    self.event("robot_recover", uci=mv.uci(), ok=False, why=lost)
                    self.human.say(f"  the arm is still not at rest ({lost}): the next move starts from where it stands")
        total_s = max(self.now() - t0, read_s + engine_s + played.plan_s + played.motion_s)   # a dry run only pretends to move
        if not played.done:
            self.event("robot_by_hand", uci=mv.uci(), why=played.why)
            self.human.do(Task(f"Please make my move {san} for me ({played.why or 'the arm could not'}).", move=mv))
        if mv.promotion:
            self.human.do(Task(f"Promotion: swap my pawn on {chess.square_name(mv.to_square)} for a "
                               f"{'black' if self.ref.robot == chess.BLACK else 'white'} {chess.piece_name(mv.promotion)}.", move=mv))
        tm = RobotTiming(len(board.move_stack), san, round(read_s, 3), round(engine_s, 3), round(played.plan_s, 3), round(played.motion_s, 2),
                         round(total_s, 2), retried, not played.done)
        self.timings.append(tm)
        self.event("robot_move", uci=mv.uci(), done=played.done, over_cap=tm.over_cap, **asdict(tm))
        self.human.say(f"  {'by hand' if tm.by_hand else 'done'} in {tm.total_s:.1f} s (read {tm.read_s:.1f}, engine {tm.engine_s:.1f}, "
                       f"plan {tm.plan_s:.1f}, motion {tm.motion_s:.1f})" + ("  OVER THE 10 s CAP" if tm.over_cap else ""))
        self.ref.push(mv)
        self.save(self.ref)
        self.check_board("after my move")

    # ---- the board check --------------------------------------------------------------------------
    def check_board(self, what: str):
        """Read the board until it shows the position (or the human says carry on); a clean read re-fits the colour split."""
        board = self.ref.board
        while True:
            read = self.eyes.read()
            mm = serious(mismatches(board, read))
            if mm:
                read = self.eyes.read(harder=True)
                mm = serious(mismatches(board, read))
            self.event("board_check", what=what, ok=not mm, mismatch=[(m.square, m.what) for m in mm])
            if not mm:
                self.eyes.learn(board, read)
                return
            a = self.human.ask(f"  board check ({what}): {say(mm, 8)}\n  Put the board right and press Enter to look again "
                               "(c = carry on as it is, q = stop): ")
            if a.lower() == "c":
                return

    def summary(self) -> str:
        t = self.timings
        if not t:
            return "no robot moves"
        tot = np.array([x.total_s for x in t])
        col = lambda k: np.array([getattr(x, k) for x in t])
        return (f"robot moves: {len(t)}, by hand {sum(x.by_hand for x in t)}, retried {sum(x.retried for x in t)}, over the {CAP_S:.0f} s cap "
                f"{int((tot > CAP_S).sum())}; total median {np.median(tot):.1f} s, max {tot.max():.1f} s; "
                + ", ".join(f"{k[:-2]} median {np.median(col(k)):.2f} s max {col(k).max():.2f} s" for k in ("read_s", "engine_s", "plan_s", "motion_s")))


def stop_message(ref: Referee) -> str:
    return f"stopped; the arm holds where it is (torque ON). Go on later from here with --fen '{ref.board.fen()}'"


__all__ = ["Match", "RobotTiming", "CAP_S", "Stop", "stop_message"]
