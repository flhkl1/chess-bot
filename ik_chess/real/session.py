"""One run: wires config + board model + twin + safety + driver + cameras + recorder, and implements the verbs
(play one move, hover test, whole game). Dependencies are injected so everything runs against mocks."""
from __future__ import annotations

import copy
import time
from dataclasses import dataclass

import chess
import chess.engine  # noqa: F401
import numpy as np

from . import perception as P
from .replay import Replayer
from .safety import EStop, Limits, SafetyAbort
from .twin import Plan, Twin

DRY, HOVER, FULL = "dry-run", "hover", "full"
SLOW_SCALE = 0.25


class PlanFailed(RuntimeError):
    pass


@dataclass
class MoveReport:
    uci: str
    mode: str
    plan: Plan | None
    executed: bool = False
    verified: bool | None = None
    note: str = ""


class Session:
    def __init__(self, cfg, board_model, mode=DRY, slow=False, driver=None, rig=None, recorder=None, estop=None,
                 input_fn=input, out=print, sleep=time.sleep, overhead_cam_model=None, wrist_mount=None, hw_limits=None, wrist_K=None):
        if mode != DRY and driver is None:
            raise ValueError("a real mode needs a driver; dry-run needs none")
        if mode == DRY and driver is not None:
            raise ValueError("dry-run must not be given a driver (it never touches hardware)")
        self.cfg, self.bm, self.mode = cfg, board_model, mode
        self.out, self.input, self.driver, self.rig, self.rec = out, input_fn, driver, rig or {}, recorder
        self.scale = min(cfg.time_scale, SLOW_SCALE) if slow else cfg.time_scale
        self.twin = Twin(cfg, board_model, hw_limits=hw_limits)
        self.base_lim = Limits.from_config(cfg, self.twin.jlo, self.twin.jhi)    # twin already merged the arm's range
        self.estop = estop or EStop()
        self.replayer = None
        if driver is not None:
            self.replayer = Replayer(driver, self.base_lim, self.twin.tcp_of, self.estop, self.scale,
                                     np.deg2rad(cfg.track_tol_deg), cfg.track_time_s, cfg.segment_timeout_s,
                                     cfg.grip_stall_margin_rad, log=out, sleep=sleep,
                                     hooks=[recorder.on_replay] if recorder else [])
        self.ready = self.twin.ready_q()
        self._sim_q = self.ready.copy()
        self.view = None
        if overhead_cam_model is not None:
            self.view = P.SquareView(overhead_cam_model, board_model)
        self.mount = wrist_mount
        self._move_deadline = None
        self.wrist_K = wrist_K
        self.event("session", mode=mode, scale=self.scale, color=cfg.robot_color)

    # ---- plumbing --------------------------------------------------------------------------------
    def event(self, kind, **kw):
        if self.rec:
            self.rec.event(kind, **kw)

    def q_now(self):
        return self.driver.read_q() if self.driver is not None else self._sim_q.copy()

    def execute(self, plan: Plan, floor=None, lock=None):
        """Dry-run: pretend. Otherwise: validate the WHOLE plan, then stream it."""
        self.out("  " + plan.summary())
        self.event("plan", name=plan.name, ok=plan.ok, ticks=len(plan.traj), why=plan.why)
        self.estop.check()          # an e-stop pressed while planning must not be forgotten (re-arm explicitly)
        if self._move_deadline is not None:
            self._move_deadline.check()
        if not plan.ok:
            raise PlanFailed(plan.why)
        if self.mode == DRY:
            self._sim_q = plan.traj[-1].copy()
            return []
        lim = copy.copy(self.base_lim)
        lim.z_floor, lim.lock_gripper = floor, lock
        self.replayer.lim = lim
        return self.replayer.run(plan)

    def go_ready(self, board=None):
        q = self.q_now()
        if np.abs(q[:5] - self.ready[:5]).max() < 0.05:
            return
        goal = self.ready.copy()
        if self.mode == HOVER:
            goal[5] = q[5]
        self.execute(self.twin.plan_joint_move(goal, q, board, "to ready pose"), lock=q[5] if self.mode == HOVER else None)

    # ---- verbs -----------------------------------------------------------------------------------
    def hover_squares(self, board, squares, height=None, empty=False):
        q = self.q_now()
        plan = self.twin.plan_hover(board, squares, q, height, empty)
        h = height or self.cfg.hover_height_m
        floor = self.twin.L.board_top + h - 0.004
        self.execute(plan, floor=floor, lock=q[5])

    def squares_of_move(self, board, mv):
        return [chess.square_name(s) for s in sorted(P.expected_changed(board, mv))]

    def robot_move(self, board: chess.Board, mv: chess.Move, offsets=None) -> MoveReport:
        """Plan + (dry | hover | full) one robot move. `board` is BEFORE the move and is not modified."""
        from .safety import Deadline
        self._move_deadline = Deadline(self.cfg.move_timeout_s, f"move {mv.uci()}")
        self.out(f"robot move {board.san(mv)} ({mv.uci()}) mode={self.mode} speed x{self.scale:g}")
        if self.mode == HOVER:
            sqs = self.squares_of_move(board, mv)
            self.go_ready(board)
            self.hover_squares(board, sqs)
            return MoveReport(mv.uci(), self.mode, None, True, note=f"hovered over {sqs}")
        self.go_ready(board)
        if offsets is None and self.cfg.wrist_refine and self.mode == FULL:
            offsets = self.wrist_offsets(board, mv)
        plan = self.twin.plan_move(board, mv, self.q_now(), offsets)
        before = self._frame("overhead")
        try:
            self.execute(plan)
        except SafetyAbort:
            self.event("abort", move=mv.uci())
            raise
        rep = MoveReport(mv.uci(), self.mode, plan, self.mode == FULL)
        if self.mode == FULL:
            after_board = board.copy()
            after_board.push(mv)
            self.go_ready(after_board)
            rep.verified, rep.note = self.verify(board, mv, before)
        return rep

    def _frame(self, cam="overhead"):
        c = self.rig.get(cam)
        return c.latest(raw=True) if c is not None else None   # raw: the Camera model carries the distortion

    def verify(self, board_before, mv, before_img):
        after = self._frame("overhead")
        if self.view is None or before_img is None or after is None:
            ans = self.input("Overhead verification unavailable. Is the board correct (y/n)? ")
            return ans.strip().lower().startswith("y"), "operator-confirmed"
        ok, unexp, miss = P.verify_robot_move(board_before, mv, P.square_change_scores(before_img, after, self.view))
        note = "overhead camera: board matches" if ok else f"MISMATCH: unexpected changes {unexp}, expected-but-unchanged {miss}"
        self.out("  " + note)
        self.event("verify", ok=ok, unexpected=unexp, missing=miss)
        return ok, note

    def read_human_move(self, board: chess.Board, before_img=None, confirm=True):
        """After the human moved: wait until the board is still, infer the move, confirm at the keyboard."""
        kb = P.KeyboardMoves(self.input, self.out)
        guess = None
        cam = self.rig.get("overhead")
        if cam is not None and self.view is not None and before_img is not None:
            self.input("Make your move (and press your clock), take your hand away, then press Enter... ")
            frame = P.wait_still(lambda: cam.latest(raw=True))
            mv, margin, ok = P.DiffMoveReader(self.view, before_img).read(board, frame)
            self.out(f"  camera reads: {board.san(mv) if mv else '?'} (margin {margin:.1f}{'' if ok else ', UNSURE'})")
            guess = mv
            if ok and not confirm:
                return mv
        return kb.ask(board, suggestion=guess)

    def pick_robot_move(self, board, engine=None):
        if engine is not None:
            return engine.play(board, chess.engine.Limit(time=0.3)).move
        return P.KeyboardMoves(self.input, self.out).ask(board, "Robot's move (SAN/UCI): ")

    def play_game(self, board=None, engine=None, max_moves=200, confirm_human=True, offsets_fn=None):
        board = board or chess.Board()
        robot = chess.BLACK if self.cfg.robot_color == "black" else chess.WHITE
        reports = []
        for _ in range(max_moves):
            if board.is_game_over():
                break
            if board.turn == robot:
                mv = self.pick_robot_move(board, engine)
                if mv is None:
                    break
                rep = self.robot_move(board, mv, offsets_fn(board, mv) if offsets_fn else None)
                reports.append(rep)
                if self.mode == FULL and rep.verified is False:
                    self.out("STOP: the board does not match the plan. Fix the pieces by hand, then restart.")
                    break
                board.push(mv)
            else:
                before = self._frame("overhead")
                mv = self.read_human_move(board, before, confirm_human)
                if mv is None:
                    break
                board.push(mv)
        return board, reports

    # ---- wrist-guided grasp refinement -------------------------------------------------------------
    def pickup_squares(self, board, mv):
        out = []
        if board.is_capture(mv) and not board.is_en_passant(mv):
            out.append(chess.square_name(mv.to_square))
        if board.is_en_passant(mv):
            out.append(chess.square_name(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))))
        out.append(chess.square_name(mv.from_square))
        if board.is_castling(mv):
            rf, _ = self.twin.player._rook_squares(board, mv)
            out.append(rf)
        return out

    def wrist_offsets(self, board, mv):
        """Hover over every square we will pick from, look with the wrist camera and locate the piece. Returns
        {square: (x, y)} for the squares where the locator was confident; others fall back to the model centre.
        Placement is NOT refined (it relies on the board model)."""
        from . import refine as R
        from .twin import PROFILES
        cam = self.rig.get("wrist")
        if cam is None or self.mount is None or self.wrist_K is None and getattr(cam, "undistort", None) is None:
            self.out("  wrist refinement requested but the wrist camera, hand-eye or K is missing: using the board model")
            return None
        K = self.wrist_K if self.wrist_K is not None else cam.undistort.newK
        offsets = {}
        for sq in self.pickup_squares(board, mv):
            pc = board.piece_at(chess.parse_square(sq))
            if pc is None:
                continue
            self.hover_squares(board, [sq])
            self.estop.check()
            q = self.q_now()
            xy, info = R.locate_piece(cam.latest(), R.camera_pose_base(self.twin.kin, q[:5], self.mount), K,
                                      self.twin.L.square_xy(sq), self.twin.L.square, self.twin.L.board_top,
                                      PROFILES[chess.piece_name(pc.piece_type)]["h"] * self.twin.L.piece_scale)
            self.out(f"  wrist refine {sq}: {'offset %.1f mm' % info.get('offset_mm', 0) if xy is not None else 'rejected: ' + info.get('why', '?')}")
            self.event("wrist_refine", square=sq, accepted=xy is not None, **{k: v for k, v in info.items() if k != "why"})
            if xy is not None:
                offsets[sq] = xy
        return offsets or None

    # ---- end of session ----------------------------------------------------------------------------
    def finish(self, board=None):
        """Normal end: validated move back to the ready pose, then ask before releasing torque (the arm falls)."""
        if self.driver is None:
            return
        try:
            self.go_ready(board)
        except Exception as e:           # never release after a problem
            self.out(f"could not return to the ready pose ({e}); torque stays ON")
            return
        if self.input("Support the arm with your hand. Release torque now (arm goes limp)? [y/N] ").strip().lower().startswith("y"):
            self.driver.torque_off()
            self.out("torque released")

    def close(self):
        """Disconnect. NEVER cuts torque (an aborted arm keeps holding its pose); see finish()."""
        self.estop.close()
        if self.driver is not None:
            self.driver.close()
        for c in self.rig.values():
            c.close()
        if self.rec:
            self.rec.close()
