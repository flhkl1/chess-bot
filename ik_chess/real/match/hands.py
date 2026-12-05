"""The robot arm as the match's Hands (contracts.Hands): one fast plan per move (fastmove.py) from the rest pose through the pick(s) and
place(s) back to the rest pose, run by the session's Replayer with every safety layer (Session.execute).

The rest pose is the planner's ready pose (2026-12-05): the gripper ~23 cm over the board's centre, the forearm level at ~37 cm. The twin
puts no part of the arm in front of any square in either fixed camera there (25 mm margin), so the board can be read with the arm at rest;
the parking pose hid 41 squares from the overhead camera. A missed pick is backed out of (open, up, back to rest) and reported; any other
stop leaves the arm where it stopped, for the human to clear first."""
from __future__ import annotations

import time

import chess
import numpy as np

from .. import fastmove as FM
from ..safety import SafetyAbort
from .contracts import Played, Read, Stop
from .referee import WEAK

OFFSET_MIN_M = 0.0005           # a measured offset below this is noise: the piece is planned at its square centre
OFFSET_MAX_FRAC = 0.45          # beyond this fraction of a square a read is not an offset (a hand, a bad fit)
AT_REST_RAD = 0.03


def positions(board: chess.Board, read: Read | None, L) -> dict:
    """{square: (x, y) m}: where the cameras measured each piece of `board` that stands off its square centre. Not knights (an overhead
    fit of the asymmetric head is unreliable: g1 read 9-14 mm off when it was 3), not weak reads, nothing implausibly far off."""
    out = {}
    for sq, s in (read or {}).items():
        p = board.piece_at(chess.parse_square(sq))
        if p is None or p.piece_type == chess.KNIGHT or s.xy is None or s.conf < WEAK:
            continue
        c = np.asarray(L.square_xy(sq), float)
        d = float(np.hypot(s.xy[0] - c[0], s.xy[1] - c[1]))
        if OFFSET_MIN_M <= d <= OFFSET_MAX_FRAC * L.square:
            out[sq] = (float(s.xy[0]), float(s.xy[1]))
    return out


def memo_path(cfg):
    return f"calib/fast_ik_memo_{cfg.arm}.pkl"


class FastHands:
    def __init__(self, session, rest_q=None, landing=None, out=print):
        self.s, self.tw, self.out = session, session.twin, out
        self.rest_q = np.asarray(rest_q if rest_q is not None else self.tw.ready_q(), float).copy()
        if rest_q is None:
            self.rest_q[4] = 0.0        # the wrist roll in the middle of its range: every move may then turn it up to 170 deg either way
                                        # (the cable's 180 deg a plan, start and end included); roll 0 hides no square either (+45 hides b1, c1)
        self.landing = landing                  # xy -> xy: where to send the jaw to put a piece on xy (a calibration); None: xy
        v = FM.set_speeds(session.cfg)
        out(f"  fast mover: joint speeds up to {np.round(np.degrees(v)).astype(int).tolist()} deg/s")
        n = FM.load_memo(memo_path(session.cfg), FM.memo_key(session.cfg))
        out(f"  fast mover: {n} grasp IK solutions loaded" if n else f"  fast mover: no grasp IK file for this calibration "
            f"({memo_path(session.cfg)}): first visits to a square plan slower (scripts/long_arm/fast_warm.py)")

    def q_now(self):
        return np.asarray(self.s.q_now(), float)

    def at_rest(self, q=None):
        q = self.q_now() if q is None else q
        return float(np.abs(q[:5] - self.rest_q[:5]).max()) < AT_REST_RAD

    def _where(self, board, read):
        """The pieces' positions for the twin and the pick, and the aim for the places (both in the arm's own frame with a calibration)."""
        w = positions(board, read, self.tw.L)
        if self.landing is None:
            return w, None
        aim = self.landing.aim
        every = {chess.square_name(s): w.get(chess.square_name(s), self.tw.L.square_xy(chess.square_name(s))) for s in board.piece_map()}
        return {sq: tuple(map(float, aim(xy))) for sq, xy in every.items()}, aim

    def rest(self, board):
        """To the rest pose: from the parking pose by the planner's checked leave-home path, from anywhere else by a checked joint move."""
        q = self.q_now()
        if self.at_rest(q):
            return
        if self.s.at_home(q):
            self.s.go_ready(board)
            q = self.q_now()
            if self.at_rest(q):
                return
        self.s.execute(FM.transit(self.tw, board, q, np.r_[self.rest_q[:5], q[5]] if self.s.mode == "hover" else self.rest_q))

    def play(self, board, move, read=None, tray=()):
        mv = chess.Move(move.from_square, move.to_square) if move.promotion else move     # the pawn moves; the human swaps it
        self.tw.w.capture_order = list(tray)
        where, aim = self._where(board, read)
        t0 = time.monotonic()
        try:
            if not self.at_rest():
                self.rest(board)
            plan = FM.plan(self.tw, board, mv, self.q_now(), self.s.cfg, where=where, aim=aim, q_end=self.rest_q)
        except FM.FastPlanError as e:
            self.s.event("fast_plan", uci=mv.uci(), ok=False, why=str(e)[:2000])
            self.out(f"  no fast plan for {mv.uci()}: {str(e)[:400]}")
            return Played(False, plan_s=time.monotonic() - t0, why=f"no plan inside the cap ({str(e)[:160]})")
        t1 = time.monotonic()
        self.s.event("fast_plan", uci=mv.uci(), ok=True, plan_s=round(t1 - t0, 3), planned_motion_s=round(plan.duration_s, 2), offsets=len(where))
        try:
            self.s.execute(plan)
        except SafetyAbort as e:
            t2 = time.monotonic()
            why = str(e)
            if "E-STOP" in why or self.s.estop.tripped():
                raise Stop(f"e-stop during {mv.uci()}: the arm holds where it stopped")
            if "closed on nothing" not in why:
                return Played(False, stuck=True, plan_s=t1 - t0, motion_s=t2 - t1, why=why)
            sq = self._grasped_square(board, mv, why)
            try:
                self.s.execute(FM.escape(self.tw, board, self.q_now(), self.rest_q, where, ignore=[sq] if sq else []))
            except (FM.FastPlanError, SafetyAbort) as e2:
                return Played(False, stuck=True, plan_s=t1 - t0, motion_s=t2 - t1, why=f"{why}; no way out: {e2}")
            first = sq == self._first_pick(board, mv)
            return Played(False, missed=sq if first else None, plan_s=t1 - t0, motion_s=time.monotonic() - t1,
                          why=why if first else f"{why} (part of the move is done)")
        moved = plan.duration_s if self.s.mode == "dry-run" else time.monotonic() - t1        # a dry run only pretends: count the planned motion
        return Played(True, plan_s=t1 - t0, motion_s=moved)

    def recover(self, board, move):
        """The human has taken any piece out of the gripper: open, up, back to rest (the move's own squares not checked)."""
        sq = [chess.square_name(move.from_square), chess.square_name(move.to_square)]
        self.s.estop.reset()
        self.s.execute(FM.escape(self.tw, board, self.q_now(), self.rest_q, ignore=sq))

    # -- which pick missed ---------------------------------------------------------------------------
    @staticmethod
    def _first_pick(board, mv):
        if board.is_en_passant(mv):
            return chess.square_name(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
        return chess.square_name(mv.to_square if board.is_capture(mv) else mv.from_square)

    def _grasped_square(self, board, mv, why):
        """The square of the piece named in the grasp check that failed ('grasp b_N_0: the jaw closed on nothing ...')."""
        name = why.split(":")[0].replace("grasp", "").strip()
        for sq, n in self.tw.player.sq2name.items():
            if n == name:
                return sq
        return None
