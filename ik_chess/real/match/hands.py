"""The robot arm as the match's Hands (contracts.Hands): one fast plan per move (fastmove.py) from the rest pose through the pick(s) and
place(s) back to the rest pose, run by the session's Replayer with every safety layer (Session.execute).

The rest pose is the planner's ready pose (2026-12-05): the gripper ~23 cm over the board's centre, the forearm level at ~37 cm. The twin
puts no part of the arm in front of any square in either fixed camera there (25 mm margin), so the board can be read with the arm at rest;
the parking pose hid 41 squares from the overhead camera. A missed pick is backed out of (open, up, back to rest) and reported; any other
stop leaves the arm where it stopped, for the human to clear first (then recover; a recover that finds no way back reports it, never raises)."""
from __future__ import annotations

import time

import chess
import numpy as np

from .. import fastmove as FM
from ..safety import SafetyAbort
from ..session import FULL
from .contracts import Played, Read, Stop
from .referee import WEAK

LOOK_SETTLE_S = 0.3             # still at the hover before the wrist frame is taken (the frame must show where the arm IS)
NEIGHBOUR_M = 0.045             # pieces this near the one to pick make it a crowd: the look registers on them, and never grasps blind


class LookRefused(RuntimeError):
    """The wrist look could not confirm the piece among its neighbours (or it lies on its side): the arm does not descend."""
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
    def __init__(self, session, rest_q=None, landing=None, out=print, wrist_look=True):
        self.s, self.tw, self.out = session, session.twin, out
        self.look = None                        # wrist_aim.WristAim: the piece re-measured from the hover before every first pick
        self.cap_s = FM.CAP_S                   # a plan over this (planning + motion) is refused; the self-play game raises it and flags the moves over 10 s
        cam = (getattr(session, "rig", None) or {}).get("wrist")
        if wrist_look and getattr(session, "mode", None) == FULL and cam is not None and getattr(session, "mount", None) is not None:
            K = session.wrist_K if session.wrist_K is not None else getattr(getattr(cam, "undistort", None), "newK", None)
            if K is not None:
                from .wrist_aim import WristAim, load_bias
                bias = load_bias(session.cfg.arm) if wrist_look != "raw" else (0.0, 0.0)
                self.look = WristAim(self.tw, session.mount, K, bias=bias)
                self.look.warmup()
                out(f"  wrist aim: on (PiecePose from the hover over every first pick; bias along {bias[0] * 1000:+.1f}, across "
                    f"{bias[1] * 1000:+.1f} mm)")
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
            plan = FM.plan(self.tw, board, mv, self.q_now(), self.s.cfg, where=where, aim=aim, q_end=self.rest_q, cap_s=self.cap_s)
        except SafetyAbort as e:                    # stopped on the way to rest, before the move began: the board is as it was
            if "E-STOP" in str(e) or self.s.estop.tripped():
                raise Stop(f"e-stop before {mv.uci()}: the arm holds where it stopped")
            return Played(False, stuck=True, plan_s=time.monotonic() - t0, why=f"on the way to rest: {e}")
        except FM.FastPlanError as e:
            self.s.event("fast_plan", uci=mv.uci(), ok=False, why=str(e)[:2000])
            self.out(f"  no fast plan for {mv.uci()}: {str(e)[:400]}")
            return Played(False, plan_s=time.monotonic() - t0, why=f"no plan inside the cap ({str(e)[:160]})")
        t1 = time.monotonic()
        self.s.event("fast_plan", uci=mv.uci(), ok=True, plan_s=round(t1 - t0, 3), planned_motion_s=round(plan.duration_s, 2), offsets=len(where))
        if self.look is not None:
            try:
                plan, where = self._look(board, mv, plan, where, aim)
            except SafetyAbort as e:
                if "E-STOP" in str(e) or self.s.estop.tripped():
                    raise Stop(f"e-stop during {mv.uci()}: the arm holds where it stopped")
                return Played(False, stuck=True, plan_s=t1 - t0, motion_s=time.monotonic() - t1, why=f"on the way to the wrist look: {e}")
            except (FM.FastPlanError, LookRefused) as e:
                self.s.event("fast_plan", uci=mv.uci(), ok=False, why=f"after the wrist look: {str(e)[:2000]}")
                self.out(f"  no fast plan for {mv.uci()} from the wrist look: {str(e)[:400]}")
                try:
                    if not self.at_rest():
                        self.s.execute(FM.transit(self.tw, board, self.q_now(), self.rest_q, where))
                except (FM.FastPlanError, SafetyAbort) as e2:
                    return Played(False, stuck=True, plan_s=t1 - t0, motion_s=time.monotonic() - t1, why=f"{e}; no way back to rest: {e2}")
                return Played(False, plan_s=t1 - t0, motion_s=time.monotonic() - t1, why=f"no plan from the wrist look ({str(e)[:160]})")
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

    def _look(self, board, mv, plan, where, aim):
        """To the plan's own hover over the first piece it picks (a checked joint move that ends at rest there), one wrist frame, PiecePose,
        and the move planned again from the hover with that piece where the look put it (wrist_aim.py: the arm's own error cancels).
        Without a usable look the move is planned from the hover as before. -> (plan, where)."""
        sq = self._first_pick(board, mv)
        i_h = next((i for i, k in enumerate(plan.kinds or []) if k == "approach"), None)
        if i_h is None:
            return plan, where
        self.s.execute(FM.transit(self.tw, board, self.q_now(), plan.traj[i_h], where, ignore=[sq]))
        p = board.piece_at(chess.parse_square(sq))
        xy0 = np.asarray(where.get(sq, self.tw.L.square_xy(sq)), float)
        every = {chess.square_name(t): np.asarray(where.get(chess.square_name(t), self.tw.L.square_xy(chess.square_name(t))), float)
                 for t in board.piece_map()}
        crowd = sum(np.linalg.norm(v - xy0) < NEIGHBOUR_M for k, v in every.items() if k != sq)
        expected = [(v, board.piece_at(chess.parse_square(k)).symbol()) for k, v in every.items()] if crowd >= 2 else None
        for _ in range(2):                                  # a second frame when the first look finds nothing
            time.sleep(LOOK_SETTLE_S)
            img, q = self.s.rig["wrist"].latest(), self.q_now()
            xy, info = self.look.locate(img, q[:5], xy0, p.symbol() if p else None, expected=expected)
            if xy is not None or info.get("lying"):
                break
        info["crowd"] = crowd
        rec = getattr(self.s, "rec", None)
        if rec is not None:
            from .wrist_aim import save_look
            self._looks = getattr(self, "_looks", 0) + 1
            save_look(rec.dir / "looks" / f"look_{self._looks:03d}_{mv.uci()}_{sq}.jpg", self.look.annotate(img, self.look.cam_pose(q[:5]), xy0, xy, info))
        self.s.event("wrist_aim", uci=mv.uci(), square=sq, found=xy is not None, **info)
        where = dict(where)
        if xy is not None:
            # the look measures the arm's own error here: its neighbours stand off by the same amount in the arm's frame (game 1, d2: the pawn
            # alone moved 11.6 mm put the planned grasp into the king; every piece moved keeps the clearances the board really has)
            dxy = np.asarray(xy, float) - xy0
            every = {chess.square_name(t): where.get(chess.square_name(t), self.tw.L.square_xy(chess.square_name(t))) for t in board.piece_map()}
            where = {k: (float(v[0] + dxy[0]), float(v[1] + dxy[1])) for k, v in every.items()}
            self.out(f"  wrist aim: the {p.symbol() if p else '?'} on {sq} stands {info['shift_mm']} mm from the plan "
                     f"(read {info['letter']} {info['conf']}, {info['ms']:.0f} ms)")
        else:
            if crowd >= 2 or info.get("lying"):              # no blind grasp among neighbours (game 1, d2: it knocked the white side over)
                raise LookRefused(f"the wrist look could not confirm the {p.symbol() if p else 'piece'} on {sq}: {info.get('why')}")
            self.out(f"  wrist aim on {sq}: {info.get('why')}; aiming where it was planned")
        return FM.plan(self.tw, board, mv, self.q_now(), self.s.cfg, where=where, aim=aim, q_end=self.rest_q, cap_s=self.cap_s), where

    def recover(self, board, move) -> str:
        """The human has taken any piece out of the gripper: back to rest (fastmove.escape: out of a grasp it opens and rises first, from
        anywhere else a checked joint move), the move's own squares not checked. -> '' (at rest), or why not: the arm then holds where it
        is and the caller reports and pauses (12-07, 2. c4: an escape with no plan killed the self-play game). An e-stop raises Stop."""
        sq = [chess.square_name(move.from_square), chess.square_name(move.to_square)]
        self.s.estop.reset()
        if self.at_rest():
            return ""
        try:
            self.s.execute(FM.escape(self.tw, board, self.q_now(), self.rest_q, ignore=sq))
            return ""
        except FM.FastPlanError as e:
            why = f"no way back to rest: {e}"
        except SafetyAbort as e:
            if "E-STOP" in str(e) or self.s.estop.tripped():
                raise Stop(f"e-stop on the way back to rest after {move.uci()}: the arm holds where it stopped")
            why = f"stopped on the way back to rest: {e}"
        self.s.event("recover", uci=move.uci(), ok=False, why=why[:2000])
        self.out(f"  {why[:400]}")
        return why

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
