"""Chess layer: turns a python-chess move into pick/place/press primitives and scores it against ground truth.

Move types: normal, capture (victim to the graveyard first), castling (king then rook), en passant (the captured pawn
is removed from its own square), promotion (pawn to the graveyard, spare queen onto the square).
Perception modes for where a piece is: "oracle" (ground truth - FLAGGED, upper bound), "nowrist" (square centre from
the overhead camera), "wrist" (see ik_chess.wrist: eye-in-hand refinement)."""
from __future__ import annotations

import os
import time
import weakref
from dataclasses import dataclass, field

import chess
import numpy as np

from .hooks import add_weak_hook
from .arm import SimOverflow
from .motion import Fail, Skills


@dataclass
class MoveResult:
    uci: str
    kind: str
    ok: bool
    phase: str = ""
    why: str = ""
    knocked: list = field(default_factory=list)
    err_mm: float = float("nan")
    sim_s: float = 0.0
    wall_s: float = 0.0
    timeline: list = field(default_factory=list)
    motion: dict = field(default_factory=dict)
    adjusts: list = field(default_factory=list)
    events: list = field(default_factory=list)
    err_king_mm: float = float('nan')
    min_clear_mm: float = float('nan')
    grasps: list = field(default_factory=list)
    place: list = field(default_factory=list)          # per release: error in the jaws before it, error after it, in-jaw tilt (deg), height, open shift
    touches: dict = field(default_factory=dict)
    arm_touched: dict = field(default_factory=dict)      # #568: bystander piece -> deepest arm contact (mm, negative = overlap) any arm geom made with it during the move, whether or not the piece moved
    drag: dict = field(default_factory=dict)
    place_tries: list = field(default_factory=list)          # #373: the put-down re-plan's attempts (heading, error), empty when none was needed
    tray_tilted: list = field(default_factory=list)
    nontarget_max_disp_mm: float = 0.0
    clear_violations: list = field(default_factory=list)
    err_rook_mm: float = float('nan')
    max_tilt: float = 0.0


def move_kind(board: chess.Board, mv: chess.Move) -> str:
    if board.is_castling(mv):
        return "castle"
    if board.is_en_passant(mv):
        return "en_passant"
    k = "capture" if board.is_capture(mv) else "normal"
    return "promo_" + k if mv.promotion else k


CASTLE_ADJUST = float(__import__("os").environ.get("IK_CASTLE_ADJUST", "0.005"))      # m: re-centre a castled piece only when the wrist camera measures MORE than this (the castle gate; the camera's own error is of this order, and a re-centre onto a noisy estimate turned a 2.6 mm king into 8.3 mm)


CASTLE_GRASP_HIGH_FIRST = __import__("os").environ.get("IK_CASTLE_HIGH_FIRST", "1") == "1"     # castle rook: try the standard grasp height first (default ON: the low grasp loses the black O-O-O rook at jaw mu 0.3; all four castles pass high-first)

class Player:
    strict_touch = os.environ.get("IK_STRICT_TOUCH") == "1"        # #568: True (tests): a move during which any arm geom touched a piece it was not handling FAILS (phase 'touch'); the planner only prefers paths without one and never stops the arm
    def __init__(self, world, skills, mode="oracle", refiner=None):
        """skills: one Skills (single robot) or a list, one per robot (index = robot k of the layout)."""
        self.w, self.mode, self.refiner = world, mode, refiner
        self.skills = skills if isinstance(skills, (list, tuple)) else [skills]
        self.mo = self.skills[0]
        for s in self.skills:
            s.mode = mode
            if mode == "wrist" and refiner is not None:
                s.refiner = refiner
        self.sq2name: dict[str, str] = {}
        self.adjust = False
        self.adjust_log = []
        self.attempt_log = []
        self.ctx, self.paused, self.n74, self._retrying, self.attempt, self.t_ply = None, False, 0, False, 0, 0.0
        self.tray_tilted = set()                       # captured pieces lying tilted in the tray (reported, not a violation)
        self.rel_pos = {}                              # piece -> xy at its release (drag metric: it must not move before it is grasped again)
        self.touch, self.handled = {}, set()          # touch metric: arm/gripper contacts with pieces that are not being handled (ticks per piece)
        self._arm_g, self._piece_of = None, None
        w_ = self.w
        add_weak_hook(w_.clock.hooks, self._touch_hook)          # weak: one Player per move/replan must not pile up on the world's clock
        self.scan, self.scan_log = None, []
        self.percept = None                          # cb-rix3: a boardscan.Percept: what the planner believes about every piece's position (None = the physics' true poses, as before)
        self.verify_policy = None                    # cb-rix3: a ScanPolicy; when set (with `scan`), each moved piece is camera-verified before the move is committed and re-centred in the same ply (announced) if over its trigger
        self.scan_robot = None                       # issue #128: when set, only this arm checks/adjusts (both colours' pieces), on its own turns
        self.scan_policy = None                      # ScanPolicy (issue #112): when to check and which offsets to act on; None = the legacy every-turn check
        self.scan_recentre = False                    # the board scan only FLAGS (logs 'would re-centre X') until a crowded-start test passes with 0 touches and 0 drags          # BoardScan (overhead + diagonal locate_pieces) when enabled; per-check records
        self.events, self.attempt, self.t_ply = [], 0, 0.0
        _me = weakref.ref(self)          # WEAK: the Skills outlive-or-equal the Player, and a closure over `self` made a Player <-> Skills cycle that kept the whole world alive until the cyclic GC ran
        for _k, _s in enumerate(self.skills):
            _s.emit = self._make_emit(_me, _k)

    @staticmethod
    def _make_emit(me, k):
        def emit(typ, piece=None, sq=None, text=""):
            p = me()
            return None if p is None else p.emit(typ, k, piece, sq, text)
        return emit

    def robot_for(self, white: bool) -> int:
        return self.w.L.robot_of_color(white)

    def reset(self, board):
        self.sq2name = self.w.setup(board)

    # ---- perception ------------------------------------------------------------------------------
    def estimate(self, name, sq):
        """World xy believed for piece `name` standing on square `sq`."""
        if self.mode == "oracle":
            return self.w.pos(name)[:2]
        per = getattr(self.w, "perceived", None)
        if per and name in per:                    # cb-rix3: the planner's believed position (scan estimate, or the square centre for the assume-centres planner)
            return np.array(per[name][:2], float)
        c = self.w.L.square_xy(sq)
        return c        # ("wrist": Motion.pick refines it while hovering)

    def _take_spare(self, white):
        """(body name, 0-based spare number) of the first spare queen of this colour still standing in its pool/tray slot. A promotion CONSUMES it (it leaves the slot for the
        board). None left (the shared row pool holds 2 per colour): log the event 'spare_queen_pool_empty' and fail the promotion cleanly, before anything is touched, so the
        caller can ask the human for a queen."""
        L = self.w.L
        pool = self.w.spare_pool
        if pool is not None:                              # the row's SHARED pool: a slot another board consumed is gone here too (S11)
            n = pool.take(white, self.w.board_id, usable=lambda k: self.w.where.get(f"{'w' if white else 'b'}_Q_{k + 1}", ("",))[0] == "tray")
            if n is not None:
                return f"{'w' if white else 'b'}_Q_{n + 1}", n
        else:
            for k in range(L.spare_per_colour):
                name = f"{'w' if white else 'b'}_Q_{k + 1}"
                if name in self.w.where and self.w.where[name][0] == "tray":
                    return name, k
        self.emit("spare_queen_pool_empty", self.rk, sq=None, text=f"no {'white' if white else 'black'} spare queen left in the pool: ask the human for a queen")
        raise Fail("promotion", f"spare queen pool empty ({'white' if white else 'black'}): ask the human for a queen")

    # ---- primitives --------------------------------------------------------------------------------
    def _to_graveyard(self, name, sq):
        rk = self.rk
        if self.w.L.graveyard_slots and self.w.tray_next[rk] >= len(self.w.L.graveyard_slots):
            raise Fail("graveyard", "no free graveyard slot")            # refused BEFORE touching the piece: nothing is in the jaws, the carriage stays at the station
        self.mo.pick(name, self.estimate(name, sq))
        if self.w.L.graveyard_slots:                # sliding graveyard (user 2026-11-25): carry the piece over the carriage plate, slide to the slot, place it, slide back to the station
            idx = self.w.tray_next[rk]
            self.w.tray_next[rk] += 1
            slot = self.w.L.tray_slot(rk, idx)
            self.mo.graveyard_leg(name, slot[:2], self.w.L.slot_carriage_x(idx), where=("tray", rk, idx))
            return
        while True:           # reachability filter: skip graveyard slots the arm cannot reach, then try the rest
            idx = self.w.tray_next[rk]
            try:
                slot = self.w.L.tray_slot(rk, idx)
            except IndexError:
                raise Fail("graveyard", "no free graveyard slot")
            self.w.tray_next[rk] += 1
            if not self.mo.reachable(slot[:2], name):
                continue
            try:
                self.mo.place(slot[:2], where=("tray", rk, idx))
                return
            except Fail as e:
                if e.phase not in ("plan_place",):
                    raise

    def _relocate(self, name, sq_from, sq_to, adjust=True):
        self.mo.pick(name, self.estimate(name, sq_from))
        self.mo.place(self.w.L.square_xy(sq_to), where=("sq", sq_to))
        if adjust:
            self.maybe_adjust(name, sq_to)

    def _relocate_low(self, name, a, b, sc, adjust=True):
        """relocate with a LOW grasp first (lowest carry height, what the arm can reach next to its own base), less low and finally the
        normal grasp when the neighbours do not leave room for the low one (only failures before the grasp are retried)."""
        last, oe0 = None, self.mo.open_extra
        order = ((-0.016, 0.0006), (-0.011, 0.0006), (-0.006, 0.0006), (0.0, 0.0006), (-0.016, 0.0004), (-0.011, 0.0004))
        if CASTLE_GRASP_HIGH_FIRST:      # at jaw mu 0.3 a low grasp puts the pads on the rook's flared base (contact normals 20-22 deg > atan(mu)) and the rook squeezes out of the jaws during the lift:
            order = ((0.0, 0.0006), (-0.006, 0.0006), (-0.011, 0.0006), (-0.016, 0.0006), (0.0, 0.0004), (-0.006, 0.0004), (-0.011, 0.0004))      # the highest grasp the arm can reach first, lower only when planning fails
        for bias, mc in order:
            self.mo.gh_bias = bias * sc
            self.mo.open_extra = min(oe0, 0.004)        # open the jaws only as wide as the piece needs (+4 mm): the fingers stay away from the neighbour
            self.mo.release_extra = 0.010               # ... but at the release open 10 mm wider, so the rook flange cannot catch the pad and ride up with the retreat
            self.mo.lean_search = False
            self.mo.slide_in = True
            self.mo.min_clear = mc          # the rook next to the king leaves ~0.5 mm of jaw clearance: still no contact
            self.mo.nb_min = 0.0004         # castling rook beside the king: positive clearance only (the stock jaws leave 0.3-0.6 mm there; slim tips 8 mm)
            try:
                self._relocate(name, a, b, adjust=adjust)
                self.mo.gh_bias, self.mo.min_clear, self.mo.lean_search, self.mo.slide_in, self.mo.open_extra, self.mo.release_extra, self.mo.nb_min = 0.0, 0.0006, False, False, oe0, 0.0, 0.0006
                return
            except Fail as e:
                last = e
                if self.mo.held is not None or e.phase not in ("plan_grasp", "travel_to_pick"):
                    break
        self.mo.gh_bias, self.mo.min_clear, self.mo.lean_search, self.mo.slide_in, self.mo.open_extra, self.mo.release_extra, self.mo.nb_min = 0.0, 0.0006, False, False, oe0, 0.0, 0.0006
        raise last

    # ---- adjust: re-centre a piece that is notably off-centre ------------------------------------------
    adjust_frac = 0.18            # re-centre when the wrist camera measures more than this fraction of a square

    def maybe_adjust(self, name, sq, force=False, thresh=None):
        """Look at the piece on `sq` from the hover pose with the wrist camera; if it is more than `adjust_frac` of a
        square off-centre (or `force`), grasp it and set it down on the square centre (a small grasp-lift-place)."""
        if not getattr(self, "adjust", False) or self.refiner is None:
            return False
        mo, w = self.mo, self.w
        c = w.L.square_xy(sq)
        mo.flush()
        typ = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}[w.typ[name]]
        est, sc = self.refiner(mo, name, c, typ=typ)
        off = float(np.linalg.norm(est - c))
        rec = dict(sq=sq, score=float(sc), measured_mm=off * 1000, before_mm=float(np.linalg.norm(w.pos(name)[:2] - c) * 1000))
        lo_ = self.adjust_frac * w.L.square if thresh is None else thresh
        if (lo_ < off < 0.5 * w.L.square and sc > (0.45 if thresh is None else 0.1)) or force:
            self.emit("announce", self.rk, name, sq, f"j'adoube {sq}")          # Art. 4.2: announce before touching a piece to adjust it
            self.emit("adjust", self.rk, name, sq, f"re-centre {sq}")
            mo.no_relax = True
            try:
                mo.pick(name, est)
                mo.place(c, where=("sq", sq))
                rec["after_mm"] = float(np.linalg.norm(w.pos(name)[:2] - c) * 1000)
                rec["adjusted"] = True
            except Fail as e:               # a failed re-centring must not fail the (already completed) move
                rec["adjusted"] = False
                rec["failed"] = f"{e.phase}: {e.why}"
                if mo.held is not None:                    # grasped but could not be set down on the centre: put it back where it was picked, never leave it in the jaws
                    try:
                        mo.put_down()
                        rec["put_back"] = True
                    except Fail as e2:
                        rec["put_back"] = f"failed: {e2.phase}: {e2.why}"
                        mo.held = None
                        raise
            finally:
                mo.no_relax = False
        else:
            rec["adjusted"] = False
        self.adjust_log.append(rec)
        return rec["adjusted"]

    # ---- one move ------------------------------------------------------------------------------------
    def _arm_touch_monitor(self, involved):
        """#568: (dict, hook): the hook, run every servo tick, records into the dict the deepest contact (m, <= 0) between any ARM geom of the working robot and any piece that is not `involved` (the mover, its victim,
        the castling rook; the live set, which the move fills in as it goes): the knock check only sees a piece that MOVED more than 5 mm, and the twin's go_home touched a spare queen by 2 mm without that."""
        w, cl = self.w, self.mo.cl
        arm = set(int(g) for g in cl.arm_g)
        owner = {int(g): n for n, gs in cl.piece_g.items() for g in gs}
        out = {}

        def hook(srv):
            d = w.d
            for i in range(d.ncon):
                c = d.contact[i]
                g1, g2 = int(c.geom1), int(c.geom2)
                if g1 in arm and g2 in owner:
                    n = owner[g2]
                elif g2 in arm and g1 in owner:
                    n = owner[g1]
                else:
                    continue
                if n in involved or n == self.mo.held or c.dist > 0.0:
                    continue
                if c.dist < out.get(n, 1.0):
                    out[n] = float(c.dist)
        return out, hook

    def play(self, board: chess.Board, mv: chess.Move) -> MoveResult:
        w = self.w
        kind = move_kind(board, mv)
        f, t = chess.square_name(mv.from_square), chess.square_name(mv.to_square)
        white = board.turn
        res = MoveResult(mv.uci(), kind, False)
        ctx = self.ctx if self.ctx is not None else {}
        self.ctx = ctx
        if "before" not in ctx:
            ctx["before"] = w.snapshot()
        before = ctx["before"]            # knocks are judged against the state at the START of the ply (a retry continues from the real state)
        for s_ in self.skills:
            s_.clear_log = []
            s_.grasp_log = []
            s_.place_log = []
        if self.attempt == 0:
            self.touch, self.handled, self.rel_pos = {}, set(), {}
            self.recentred = set()                    # pieces re-centred (j'adoube) by this ply's board check: they moved on purpose
        self.mo.ev = []
        self.adjust_log = []
        self.mo.tilt_used = []
        t0, s0 = time.time(), w.srv.t
        self.rk = self.robot_for(white)
        self.events, self.t_ply = [], w.clock.t
        self.emit("ply_start", self.rk, None, None, mv.uci())
        self.mo = self.skills[self.rk]
        if self.scan is not None and self.attempt == 0 and not ctx.get("scanned"):
            ctx["scanned"] = True
            self.start_of_turn_check(board)
        if self.percept is not None and self.attempt == 0:
            self.percept.refresh(self)                   # the planner's view of the board for this ply (after any announced j'adoube above)
        mover = ctx.get("mover") or self.sq2name.get(f)
        ctx["mover"] = mover
        involved = {mover} | set(getattr(self, "recentred", ()))      # a j'adoube'd piece is not a knock victim of the move check (the tilt / centring invariants still apply to it)
        phase = "start"
        touched, touch_hook = self._arm_touch_monitor(involved)
        w.srv.hooks.append(touch_hook)
        try:
            if ctx.get("committed"):          # a retry after the commit point: only the go_home leg runs again (never pick/place: that would be a second move)
                phase = "go_home"
                self.mo.go_home()
                res.ok = True
            else:
                if mover is None or (f not in w.truth_squares() and self._sq_of(mover) is None):
                    raise Fail("verify_source", f"source square {f} not occupied")
                if kind in ("capture", "promo_capture"):
                    victim = ctx.get("victim") or self.sq2name.get(t)
                    if victim is None:              # the record has a piece on t, the board does not (an earlier ply failed and the game went on): fail the ply, never crash (PR #610)
                        raise Fail("verify_victim", f"nothing to capture: {t} is empty")
                    ctx["victim"] = victim
                    involved.add(victim)
                    phase = "remove_victim"
                    if self._sq_of(victim) is not None:          # not yet removed (a retry may find it already in the tray)
                        self._to_graveyard(victim, self._sq_of(victim))
                    self.sq2name.pop(t, None)
                elif kind == "en_passant":
                    vsq = chess.square_name(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
                    victim = ctx.get("victim") or self.sq2name.get(vsq)
                    if victim is None:
                        raise Fail("verify_victim", f"nothing to capture en passant: {vsq} is empty")
                    ctx["victim"] = victim
                    involved.add(victim)
                    phase = "remove_victim"
                    if self._sq_of(victim) is not None:
                        self._to_graveyard(victim, self._sq_of(victim))
                    self.sq2name.pop(vsq, None)
                if kind == "castle":
                    # FIDE Art. 3.8.2 / 4.4(b): the KING moves first (two squares towards the rook, over the empty crossing square), THEN the rook
                    # is transferred to the square the king crossed (over the king). Never rook first.
                    rf, rt = self._rook_squares(board, mv)
                    sc_ = self.w.L.tallest / 0.063          # relative to the tallest real piece (the reference king the constants were tuned on)
                    phase = "king"
                    if self._sq_of(mover) != t:
                        self._relocate(mover, self._sq_of(mover) or f, t, adjust=False)         # Art. 4.7.2: no adjusting between the king's release and the rook's
                    rook = ctx.get("rook") or self.sq2name.get(rf)
                    ctx["rook"] = rook
                    involved.add(rook)
                    phase = "rook"
                    if self._sq_of(rook) != rt:
                        self._relocate_low(rook, self._sq_of(rook) or rf, rt, sc_, adjust=False)       # grip the rook LOW: its bottom only has to clear the king, which is all the arm can reach near its base
                    self.sq2name[rt] = rook
                    # castling finished (king released, rook released): j'adoube both pieces on our own move (FIDE 4.2, announced + logged) whenever either
                    # is more than 3 mm off-centre; the errors from the carry (about 5 mm slip in the jaws) and the release must not survive to a later ply
                    # rook first, king LAST: the logs show the king (centred to 1.6-1.9 mm by its own re-centring) being pushed 10 mm off again by the rook's
                    # look/grasp next to it, so whatever is handled last must be the piece that is hardest to leave alone. No second pass (it moves the neighbour again).
                    self.maybe_adjust(rook, rt, thresh=CASTLE_ADJUST)
                    self.maybe_adjust(mover, t, thresh=CASTLE_ADJUST)
                elif mv.promotion:
                    phase = "promote_pawn"
                    spare, spare_n = (self._take_spare(white) if mv.promotion == chess.QUEEN else (None, 0))     # BEFORE the pawn moves: an empty pool must leave the board untouched
                    self._to_graveyard(mover, f)
                    if mv.promotion != chess.QUEEN:             # only spare QUEENS exist in the scene: never play an under-promotion as a queen (Art. 3.7.3.3)
                        raise Fail("promotion", f"no spare piece for under-promotion to {chess.piece_name(mv.promotion)}")
                    involved.add(spare)
                    phase = "promote_queen"
                    slot = self.w.L.tray_slot(*self.w.L.spare_slot(white, spare_n))
                    self.mo.pick(spare, self.estimate(spare, None) if self.mode == "oracle" else slot[:2])
                    self.mo.place(self.w.L.square_xy(t), where=("sq", t))
                    self.maybe_adjust(spare, t)
                    self.sq2name[t] = spare
                else:
                    phase = "move"
                    if self._sq_of(mover) != t:
                        self._relocate(mover, self._sq_of(mover) or f, t)
                self.sq2name = {s_: n_ for s_, n_ in w.truth_squares().items()}     # book-keeping follows what is really on the board (oracle: flagged in REPORT)
                if kind == "castle":
                    self.sq2name[t] = mover
                # verify BEFORE the move is committed (a failed move must never be committed):
                # let the deferred retreat run, then check the target squares, knocks and the physical invariants
                self.mo.flush()
                pre = self._pre_press_check(board, mv, kind, t, before, involved)
                if pre:
                    raise Fail(*pre)
                if self.scan is not None:
                    moved = [(mover, t)]
                    if kind == "castle":
                        moved.append((ctx.get("rook"), self._rook_squares(board, mv)[1]))
                    self.sq2name = {s_: n_ for s_, n_ in w.truth_squares().items()}     # book-keeping after the move (oracle flagged)
                    self.post_place_check(board, mv, moved)
                    self.verify_placement(board, mv, moved)
                ctx["committed"] = True          # the move is made (piece released and verified): no failure after this point may re-run pick or place
                self.mo.go_home()
                res.ok = True
        except Fail as e:
            res.phase, res.why = e.phase, e.why
        except SimOverflow as e:                 # #432: a MuJoCo arena / stack overflow outside a trajectory run (a settle step): the same clear failed move
            res.phase, res.why = "sim_overflow", str(e)
        finally:
            if touch_hook in w.srv.hooks:
                w.srv.hooks.remove(touch_hook)
        res.arm_touched = {n: round(d * 1000, 2) for n, d in touched.items()}
        if os.environ.get("IK_TOUCH_CENSUS") == "1":          # diagnostic (#568): every move's arm-vs-bystander contacts, whether or not the 5 mm knock check sees the piece
            print(f"TOUCHCENSUS {mv.uci()} touched={res.arm_touched} ok={res.ok}", flush=True)
        if res.ok:
            occ = w.truth_squares()
            if t not in occ:
                res.ok, res.phase, res.why = False, "verify_target", f"target {t} not occupied afterwards"
            elif occ[t] != self._expected_on_target(kind, ctx, white):
                res.ok, res.phase, res.why = False, "verify_target", f"{t} holds {occ[t]}, not the moved piece {self._expected_on_target(kind, ctx, white)}"
            else:
                res.err_mm = float(np.linalg.norm(w.pos(occ[t])[:2] - w.L.square_xy(t)) * 1000)
                if kind == "castle":                      # the rook too: error is the worse of the two pieces
                    rf, rt = self._rook_squares(board, mv)
                    res.err_king_mm = float(np.linalg.norm(w.pos(occ[t])[:2] - w.L.square_xy(t)) * 1000)
                    res.err_rook_mm = float(np.linalg.norm(w.pos(occ[rt])[:2] - w.L.square_xy(rt)) * 1000) if rt in occ else float('nan')
                    if occ.get(rt) != ctx.get("rook"):
                        res.ok, res.phase, res.why = False, "verify_rook", f"rook is not on {rt} afterwards"
                    elif rt in occ:
                        res.err_mm = max(res.err_mm, float(np.linalg.norm(w.pos(occ[rt])[:2] - w.L.square_xy(rt)) * 1000))
        if res.ok:
            viol = self.check_invariants(board, mv)
            if viol:
                res.ok, res.phase, res.why = False, "invariant", "; ".join(viol[:4])
                self.emit("invariant_violation", self.rk, None, None, res.why)
        if res.arm_touched and self.strict_touch and res.ok:
            res.ok, res.phase, res.why = False, "touch", f"the arm touched {sorted(res.arm_touched)} ({res.arm_touched}) without moving them 5 mm"
        res.knocked = w.knocked(before, {n for n in involved if n})
        if res.knocked:
            res.ok = False
            res.phase = res.phase or "knock"
            res.why = res.why or f"knocked {res.knocked}"
        res.sim_s, res.wall_s = w.srv.t - s0 , time.time() - t0
        self.emit("ply_end", self.rk, None, None, mv.uci() + (" ok" if res.ok else " FAIL " + res.phase))
        res.events = list(self.events)
        res.adjusts = list(self.adjust_log)
        res.grasps = [g_ for s_ in self.skills for g_ in s_.grasp_log]
        res.place = [dict(p_) for s_ in self.skills for p_ in s_.place_log]
        res.touches = dict(self.touch)
        res.tray_tilted = sorted(self.tray_tilted)
        res.drag = {n_: round(float(np.linalg.norm(w.pos(n_)[:2] - xy_) * 1000), 2) for n_, xy_ in self.rel_pos.items() if np.linalg.norm(w.pos(n_)[:2] - xy_) * 1000 > 0.5}
        if res.drag:                                    # a released piece that moved before its next grasp was dragged: a touch
            for n_ in res.drag:
                res.touches.setdefault(n_, 0)
        res.nontarget_max_disp_mm = float(max([np.linalg.norm(w.pos(n_)[:2] - before[n_][0][:2]) * 1000 for n_ in before if n_ not in self.handled and n_ not in {x for x in ctx.values() if isinstance(x, str)}] or [0.0]))
        cl_ = [x for s_ in self.skills for x in s_.clear_log]
        res.min_clear_mm = min([x[1] for x in cl_], default=float('nan'))
        res.clear_violations = [x for x in cl_ if x[1] < 5.0]
        res.max_tilt = float(max(self.mo.tilt_used, default=0.0))
        res.timeline = [(a, round(t - s0, 2)) for a, t in self.mo.ev]
        if not self._retrying:
            self.ctx = None
        return res

    def _recentre_flagged(self, flagged, board, tag):
        """j'adoube every flagged square (announced and logged by maybe_adjust), wrist-measured before the grasp; then one re-scan to record the result."""
        done = []
        for sq, e in flagged:
            name = self.sq2name.get(sq)
            if name is None:
                continue
            ok = self._recentre_one(name, sq, e)
            done.append(dict(sq=sq, piece=name, scan_mm=round(e["magnitude_mm"], 1), sigma_mm=round(e["sigma_mm"], 1), adjusted=bool(ok),
                             true_mm=round(float(np.linalg.norm(self.w.pos(name)[:2] - self.w.L.square_xy(sq)) * 1000), 1)))
        self.scan_log.append(dict(tag=tag, ply=self.ctx.get("ply") if self.ctx else None, flagged=done))

    def _recentre_one(self, name, sq, e):
        """j'adoube one piece found by the board scan: announce, grasp it where the scan puts it (the wrist camera refines that at the hover, as in any pick),
        set it down on the square centre. (The old path measured with the wrist camera first, but from the parking pose the piece is not in view: score -1e9.)"""
        mo, w = self.mo, self.w
        c = w.L.square_xy(sq)
        est = c + np.array([e["dx_mm"], e["dy_mm"]]) / 1000.0
        rec = dict(sq=sq, score=float(e.get("conf", 0.0)), measured_mm=float(e["magnitude_mm"]), before_mm=float(np.linalg.norm(w.pos(name)[:2] - c) * 1000), source="scan")
        n_ref0 = len(getattr(mo, "refine_log", []))
        snap0 = w.snapshot()                                # SCORING ONLY (never a decision): per-piece before/after, tilt, bystanders
        self.emit("announce", self.rk, name, sq, f"j'adoube {sq}")
        self.emit("adjust", self.rk, name, sq, f"re-centre {sq}")
        if hasattr(self, "recentred"):
            self.recentred.add(name)
        if getattr(self, "on_adjust", None) is not None:
            self.on_adjust(name)                           # a harness (scorecard's Tap) learns that this piece is being handled on purpose (announced j'adoube)
        mo.no_relax = True
        loc_ = self.refiner.loc[mo.k] if self.refiner is not None and hasattr(self.refiner, "loc") else None
        if loc_ is not None:
            loc_.fill_holes = True                          # glare holes in a dark piece's mask must not sink the look's score (issue #112, a8)
        pol = self.scan_policy
        if pol is not None and pol.confirm_mm is not None:
            def gate(nm, est_, sc_, c=c, rec=rec, pol=pol):
                off = float(np.linalg.norm(np.asarray(est_) - c) * 1000)
                rec["hover_off_mm"] = round(off, 2)
                if not pol.hover_confirms(off, sc_):
                    why = (f"wrist look unusable (score {sc_:.2f}); it reads {off:.1f} mm from the centre" if sc_ <= 0.12 else
                           f"wrist look: {off:.1f} mm from the square centre, under the {pol.confirm_mm:.1f} mm confirm gate")
                    rec["hover_blocked"] = "unusable_look" if sc_ <= 0.12 else "within_confirm"
                    raise Fail("hover_confirm", why + ": not grasped")
            mo.hover_gate = gate
        nb0, mo.nb_min = mo.nb_min, 0.0025                  # a re-centring must not touch the neighbours (a queen's adjust pushed the king 16 mm): no safe grasp -> leave the piece
        try:
            mo.pick(name, est)
            mo.place(c, where=("sq", sq))
            rec["after_mm"] = float(np.linalg.norm(w.pos(name)[:2] - c) * 1000)
            rec["adjusted"] = True
        except Fail as ex:
            rec["adjusted"], rec["failed"] = False, f"{ex.phase}: {ex.why}"
            if ex.phase in ("plan_grasp", "travel_to_pick"):
                rec["note"] = "left off-centre, no safe grasp"
            if ex.phase == "hover_confirm":
                rec["note"] = "false trigger averted by the wrist look (not grasped)" if rec.get("hover_blocked") == "within_confirm" else "not grasped: the wrist look was unusable (low score), piece left as it is"
            if mo.held is not None:
                try:
                    mo.put_down()
                    rec["put_back"] = True
                except Fail:
                    mo.held = None
                    raise
        finally:
            mo.no_relax = False
            if loc_ is not None:
                loc_.fill_holes = False
            mo.hover_gate = None
            mo.nb_min = nb0
        try:
            mo.flush()                                      # the deferred retreat belongs to this j'adoube: score after it (a retreat that knocks a bystander counts)
        except Fail as ex:
            rec["retreat_failed"] = f"{ex.phase}: {ex.why}"
        self._score_adjust(rec, name, c, snap0, getattr(mo, "refine_log", [])[n_ref0:], mo.k)
        self.adjust_log.append(rec)
        return rec["adjusted"]

    CAPTURE_S = 0.2        # assumed real-camera cost of one check besides compute: two exposures + transfer (ASSUMPTION, no hardware measurement yet)

    def _prev_kind(self, board):
        if not board.move_stack:
            return None
        b0 = board.copy()
        mv0 = b0.pop()
        return move_kind(b0, mv0)

    def _score_adjust(self, rec, name, c, snap0, looks=(), arm_k=0):
        """Gate metrics of one j'adoube (issue #112/#128), from the simulator's true poses (scoring only): error before/after in mm, toppled (tilt > 10 deg at rest),
        worsened (error after > error before + 0.5 mm), and the bystanders (non-target pieces that moved > 0.5 mm)."""
        w = self.w
        rec["err_before_mm"] = round(float(np.linalg.norm(snap0[name][0][:2] - c) * 1000), 2)
        rec["err_after_mm"] = round(float(np.linalg.norm(w.pos(name)[:2] - c) * 1000), 2)
        rec["tilt_after_deg"] = round(float(w.tilt_deg(name)), 1)
        rec["toppled"] = bool(rec["tilt_after_deg"] > 10.0)
        rec["worsened"] = bool(rec["err_after_mm"] > rec["err_before_mm"] + 0.5)
        true_xy = snap0[name][0][:2]
        if looks:                                           # the wrist look at the hover (in Skills.pick): error of the aim (scan estimate) and of the wrist estimate, vs the true pose before the grasp
            lk = looks[0]
            rec["hover"] = dict(aim_err_mm=round(float(np.linalg.norm(np.asarray(lk["guess"]) - true_xy) * 1000), 2),
                                wrist_err_mm=round(float(np.linalg.norm(np.asarray(lk["est"]) - true_xy) * 1000), 2), score=round(lk["score"], 2),
                                applied=lk.get("applied", False), looks=len(looks), wrist_cam=f"r{arm_k}_wrist",
                                wrist_cam_pos_in_body=[round(float(x), 4) for x in w.m.camera(f"r{arm_k}_wrist").pos])
        rec["bystanders"] = {n: round(float(np.linalg.norm(w.pos(n)[:2] - v[0][:2]) * 1000), 1) for n, v in snap0.items()
                             if n != name and np.linalg.norm(w.pos(n)[:2] - v[0][:2]) * 1000 > 0.5}

    def _check(self, board, tag, exclude=()):
        """One board check -> (selected [(sq, est)], est, record). The record carries the check's cost and, for SCORING ONLY (never a decision), the true
        offset of every selected piece: a selected piece whose true offset is under the threshold is a false trigger, a piece over it that was not selected a miss."""
        w, pol = self.w, self.scan_policy
        if pol is not None:
            est = self.scan.scan(board)
            sel = pol.select(est, exclude)
        else:
            sel, est = self.scan.flagged(board, min_conf=0.4, max_n=8)
        thr = pol.thresh_mm if pol is not None else 3.0           # (legacy every-turn check keeps its fixed 3 mm)
        true_ = lambda sq: (lambda n: None if n is None else round(float(np.linalg.norm(w.pos(n)[:2] - w.L.square_xy(sq)) * 1000), 2))(self.sq2name.get(sq))
        rec = dict(tag=tag, ply=len(board.move_stack), compute_s=round(self.scan.last_compute_s, 2), cost_s=round(self.scan.last_compute_s + self.CAPTURE_S, 2),
                   selected=[dict(sq=sq, scan_mm=round(e["magnitude_mm"], 2), sigma_mm=round(e["sigma_mm"], 2), conf=round(e["conf"], 2), true_mm=true_(sq)) for sq, e in sel])
        sel_sq = {sq for sq, _ in sel}
        rec["not_found"] = list(est.get("_meta", {}).get("not_found", []))
        rec["false_triggers"] = [d["sq"] for d in rec["selected"] if d["true_mm"] is not None and d["true_mm"] < thr]
        rec["missed"] = [sq for sq in self.sq2name if sq not in sel_sq and (true_(sq) or 0.0) > thr + 1.0]      # +1 mm: a piece right at the threshold is not a clear miss
        return sel, est, rec

    def start_of_turn_check(self, board):
        """FIDE 4.2.1: only the player on the move may adjust, announced (j'adoube). Scan the board with the overhead + diagonal cameras and re-centre any
        piece, ours or the opponent's, more than 3 mm off its square centre, before the move. Default: FLAG ONLY (log 'would re-centre'), see `scan_recentre`.
        With a `scan_policy` the check runs only when due (every N plies, after a capture or castling) and decides with the threshold and sigma."""
        if self.scan_robot is not None and self.rk != self.scan_robot:
            return
        if self.scan_policy is not None:
            why = self.scan_policy.due(len(board.move_stack), self._prev_kind(board))
            if why is None:
                return
        else:
            why = "every_turn"
        sel, est, rec = self._check(board, f"start_of_turn:{why}")
        rec["why"] = why
        if not self.scan_recentre:
            rec["mode"] = "flag_only"
            rec["flagged"] = [dict(sq=d["sq"], scan_mm=d["scan_mm"], conf=d["conf"], note=f"would re-centre {d['sq']}") for d in rec["selected"]]
            self.scan_log.append(rec)
            return
        self.scan_log.append(rec)
        tried, prev = set(), {}
        for rnd in range(2):               # round 0: re-centre what is selected; round 1: re-scan to VERIFY (and re-centre only pieces not yet tried, e.g. beyond max_n)
            if rnd:
                sel, est, rec = self._check(board, f"start_of_turn:{why}:verify", exclude=tried)
                for sq in tried:           # per-piece verdict: a piece that got worse is never touched again by this check
                    e1 = est.get(sq)
                    if e1 is not None:
                        rec.setdefault("verify", []).append(dict(sq=sq, scan_before_mm=round(prev[sq], 2), scan_after_mm=round(e1["magnitude_mm"], 2),
                                                                 worse=bool(e1["magnitude_mm"] > prev[sq] + 1.0)))
                self.scan_log.append(rec)
                break                      # the verifying scan only RECORDS: at most max_n (3) pieces are touched per check
            if not sel:
                break
            tried |= {sq for sq, _ in sel}
            prev.update({sq: e["magnitude_mm"] for sq, e in sel})
            self.mo.flush()
            self._recentre_flagged(sel, board, f"start_of_turn_r{rnd}")

    def verify_placement(self, board, mv, names_sqs):
        """cb-rix3, offset-aware planner: after the move and BEFORE it is committed, look at what the robot just placed; a piece whose perceived offset is over the policy's trigger (and
        its sigma gate) is re-centred in the same ply, announced (FIDE 4.2.1: the player on the move, before the press)."""
        pol = self.verify_policy
        if pol is None or self.scan is None:
            return
        after = board.copy()
        after.push(mv)
        est = self.scan.scan(after)
        sel = []
        for _n, sq in names_sqs:
            if sq in est and pol.select({sq: est[sq]}):
                sel.append((sq, est[sq]))
        self.scan_log.append(dict(tag="verify_place", checked=[sq for _n, sq in names_sqs], selected=[sq for sq, _ in sel]))
        if sel:
            self._recentre_flagged(sel, after, "verify_place")

    def post_place_check(self, board, mv, names_sqs):
        """After the move is complete and BEFORE the commit: scan, and re-centre the moved pieces if more than 3 mm off. (With a scan_policy the
        scheduled start-of-turn check replaces this one.)"""
        if self.scan_policy is not None:
            return
        after = board.copy()
        after.push(mv)
        est = self.scan.scan(after)
        flagged = [(sq, est[sq]) for _n, sq in names_sqs if sq in est and est[sq].get("magnitude_mm", 0) > 3.0 and est[sq].get("conf", 0) >= 0.3]
        if flagged and not self.scan_recentre:
            self.scan_log.append(dict(tag="post_place", mode="flag_only", flagged=[dict(sq=sq, scan_mm=round(e["magnitude_mm"], 1), note=f"would re-centre {sq}") for sq, e in flagged]))
        elif flagged:
            self._recentre_flagged(flagged, after, "post_place")

    @staticmethod
    def _expected_on_target(kind, ctx, white):
        """The piece that must stand on the target square after the move: the mover; after a promotion the spare queen that was put there (the pawn is in the graveyard)."""
        return f"{'w' if white else 'b'}_Q_1" if kind.startswith("promo") else ctx.get("mover")

    def _pre_press_check(self, board, mv, kind, t, before, involved):
        """Checks that must hold before the move is committed. -> None, or (phase, why)."""
        w = self.w
        occ = w.truth_squares()
        if t not in occ:
            return "verify_target", f"target {t} not occupied afterwards"
        exp = self._expected_on_target(kind, self.ctx or {}, board.turn)
        if occ[t] != exp:                       # #334: the occupant must be the moved piece, not any piece
            return "verify_target", f"{t} holds {occ[t]}, not the moved piece {exp}"
        if kind == "castle":
            rf, rt = self._rook_squares(board, mv)
            if occ.get(rt) != (self.ctx or {}).get("rook"):
                return "verify_rook", f"rook is not on {rt} afterwards"
        kn = w.knocked(before, {n for n in involved if n})
        if kn:
            return "knock", f"knocked {kn}"
        viol = self.check_invariants(board, mv)
        if viol:
            return "invariant", "; ".join(viol[:4])
        return None

    def check_invariants(self, board, mv):
        """Physical invariants after every ply (sim ground truth; on the real robot the same checks run on the overhead/diagonal cameras and the
        gripper encoder): (a) no arm geometry touches any piece once the arm has retreated (nothing stuck in the jaws), (b) every piece rests on the
        board/tray surface (base z within 1.5 mm, tilt <= 3 deg), (c) every piece on the board is within 0.5 square of the centre of its square,
        (d) the logical position equals the physical one: same occupied squares, same piece type and colour on each.  -> list of violations."""
        import mujoco
        w = self.w
        bad = []
        L = w.L
        for n in w.names:
            if w.where.get(n, ("",))[0] == "off":
                continue
            if w.where.get(n, ("",))[0] == "tray":          # a captured piece lying in the tray is out of play (FIDE): it must not fail the move or pause the robot
                if w.tilt_deg(n) > 3.0:
                    self.tray_tilted.add(n)
                continue
            p_ = w.pos(n)
            on_board = L.square_of_xy(p_[:2]) is not None
            if abs(p_[2] - (L.top_at(p_[:2]) if on_board else L.board_top)) > 0.0015:
                bad.append(f"(b) {n} base z {1000*p_[2]:.1f} mm is not resting on a surface")
            if w.tilt_deg(n) > 3.0:
                bad.append(f"(b) {n} tilted {w.tilt_deg(n):.1f} deg")
            if on_board:
                sq_ = L.square_of_xy(p_[:2])
                if np.linalg.norm(p_[:2] - L.square_xy(sq_)) > 0.5 * L.square:
                    bad.append(f"(c) {n} is {1000*np.linalg.norm(p_[:2]-L.square_xy(sq_)):.0f} mm from the centre of {sq_}")
        # (a) arm-vs-piece contacts
        arm_g = set()
        for s_ in self.skills:
            arm_g |= set(int(g) for g in s_.cl.arm_g)
        piece_g = {int(g): n for s_ in self.skills[:1] for n, gs in s_.cl.piece_g.items() for g in gs}
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in arm_g and g2 in piece_g) or (g2 in arm_g and g1 in piece_g):
                bad.append(f"(a) arm touches {piece_g.get(g1) or piece_g.get(g2)} after the ply")
                break
        # (d) logical vs physical
        after = board.copy()
        after.push(mv)
        truth = w.truth_squares()
        want = {chess.square_name(s_): pc.symbol() for s_, pc in after.piece_map().items()}
        got = {sq_: ("P" if False else w.typ[n]) for sq_, n in truth.items()}
        if set(want) != set(got):
            bad.append(f"(d) occupied squares differ: logical-only {sorted(set(want) - set(got))}, physical-only {sorted(set(got) - set(want))}")
        else:
            for sq_, sym in want.items():
                if sym.upper() != got[sq_] or (sym.isupper() != truth[sq_].startswith("w")):
                    bad.append(f"(d) {sq_}: logical {sym}, physical {truth[sq_]}")
        return bad

    def _touch_hook(self, srv):
        """Per control tick: any MuJoCo contact between an arm/gripper geom and a piece that is neither being handled nor the one just placed counts as a touch."""
        w = self.w
        if self._arm_g is None:
            ag = set()
            for s_ in self.skills:
                ag |= set(int(g) for g in s_.cl.arm_g)
            self._arm_g = ag
            self._piece_of = {int(g): n for n, gs in self.skills[0].cl.piece_g.items() for g in gs}
        if w.d.ncon == 0:
            return
        ok = self.handled | {s_.focus for s_ in self.skills if s_.focus} | {s_.held for s_ in self.skills if s_.held} | {x for x in (self.ctx or {}).values() if isinstance(x, str)}
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            n = self._piece_of.get(g2) if g1 in self._arm_g else (self._piece_of.get(g1) if g2 in self._arm_g else None)
            if n is not None and n not in ok and c.dist < 0.0005:
                self.touch[n] = self.touch.get(n, 0) + 1

    def emit(self, typ, arm, piece=None, sq=None, text=""):
        """FIDE-arbiter event: dict(type, frame, t, arm, piece, sq, text, attempt) (frame = absolute trace frame)."""
        tr = getattr(self.skills[min(arm, len(self.skills) - 1)], "trace", None)
        if typ == "grasp" and piece:
            self.handled.add(piece)
            self.rel_pos.pop(piece, None)                  # grasped again on purpose (re-centring): no longer 'released'
        if typ == "release" and piece:
            self.rel_pos[piece] = self.w.pos(piece)[:2].copy()      # drag metric: where the piece stands when the jaws let go
        e = dict(type=typ, frame=(tr.frames() if tr is not None else -1), t=round(self.w.clock.t - self.t_ply, 3), arm=arm, piece=piece,
                 sq=sq, text=text, attempt=self.attempt)
        self.events.append(e)
        if tr is not None:
            tr.events.append(e)

    # ---- checkpoint / retry -----------------------------------------------------------------------------
    def checkpoint(self):
        import copy
        w = self.w
        return dict(qpos=w.d.qpos.copy(), qvel=w.d.qvel.copy(), ctrl=w.d.ctrl.copy(), act=w.d.act.copy(), where=copy.deepcopy(w.where),
                    tray_next=list(w.tray_next), sq2name=dict(self.sq2name), t=w.clock.t,
                    skills=[(s.held, s.rel, s.at_home if hasattr(s, "at_home") else True, None if s.srv.q_cmd is None else s.srv.q_cmd.copy(),
                             s.gh_bump) for s in self.skills])

    def restore(self, c):
        import mujoco
        w = self.w
        mujoco.mj_resetData(w.m, w.d)            # clears warm-start / contact history (a plain copy of qpos gave NaNs after a retry)
        w.d.qpos[:], w.d.qvel[:], w.d.ctrl[:] = c["qpos"], c["qvel"], c["ctrl"]
        w.d.act[:] = c["act"]
        import copy
        w.where, w.tray_next, self.sq2name = copy.deepcopy(c["where"]), list(c["tray_next"]), dict(c["sq2name"])   # copies: a retry must not corrupt the checkpoint
        for s, (h, rel, ah, qc, gb) in zip(self.skills, c["skills"]):
            s.held, s.rel, s.at_home, s.gh_bump = h, rel, ah, gb
            s._pq, s._pc = [], []
            if qc is not None:
                s.srv.q_cmd = qc
        mujoco.mj_forward(w.m, w.d)

    def _sq_of(self, name):
        """Square the piece really stands on (ground truth, flagged), None when it is off the board squares (tray, floor, toppled)."""
        for s_, n_ in self.w.truth_squares().items():
            if n_ == name:
                return s_
        return None

    def recover(self, board, mv):
        """After a failed attempt, WITHOUT any simulator restore: let go of whatever is held, go home, let things settle, then look at
        the board (FIDE 7.4). Pieces the arm displaced: upright and shifted < half a square -> announce and restore them (own move,
        `displaced`/`announce`/`restore` events); toppled or shifted further -> announce and PAUSE (return False: the robot stops and
        waits for a person). -> True when the retry may continue."""
        import mujoco
        w, mo = self.w, self.mo
        try:
            released = None
            if mo.held is not None:
                released = mo.held
                mo._emit("release", mo.held, None, "failed-attempt drop")
                mo._open(mo.g_for_gap(2 * mo.spec(mo.held)[2] + 0.02))
                mo.held, mo.rel = None, None
            mo.go_home(released=released)          # #322: the way home starts straight up, the piece just let go of exempt from the margin only while the arm moves away from it (Skills._straight_up_ok)
        except Fail:
            pass
        for _ in range(int(0.6 / w.srv.dt)):
            w.srv.tick(w.srv.q_cmd)
        ctx, ok = self.ctx, True
        transit = {ctx.get("mover"), ctx.get("victim"), ctx.get("rook")}
        for n, (p0, t0) in ctx["before"].items():
            p, t = w.pos(n), w.tilt_deg(n)
            fell = p[2] < w.L.top_at(p[:2]) - 0.004 and w.where.get(n, ("",))[0] == "sq"
            toppled = t > 25.0 or fell
            moved = float(np.linalg.norm(p[:2] - p0[:2]))
            if n in transit and not toppled:
                continue
            if not toppled and moved < 0.005:
                continue
            sq = w.L.square_of_xy(p[:2]) or w.where.get(n, ("", ""))[1]
            self.n74 += 1
            self.emit("displaced", self.rk, n, sq, f"{n} displaced ({moved * 1000:.0f} mm, tilt {t:.0f} deg)")
            self.emit("announce", self.rk, n, sq, f"piece {n} displaced, please restore")
            home_sq = w.L.square_of_xy(p0[:2])
            if toppled or moved > 0.5 * w.L.square or home_sq is None:
                ok = False
                continue
            self.emit("restore", self.rk, n, home_sq, f"restore {n} to {home_sq}")
            try:
                self._relocate(n, sq or home_sq, home_sq, adjust=False)
                mo.go_home()
            except Fail:
                ok = False
        self.sq2name = {s_: n_ for s_, n_ in w.truth_squares().items()}
        return ok

    def play_placed(self, board, mv):
        """play(), then the put-down re-plan of #338 (shared with the real-rig Twin, #373): when the moved piece ends more than PLACE_TOL_MM from its square centre the move is played again from the same
        start state (checkpoint / restore) with the put-down heading that landed too far excluded, up to PLACE_TRIES times; the attempt with the smallest error stays and the world ends in its state. Castles
        are not retried. Discarded attempts leave nothing in the event log.

        THIS IS A PREDICTION, NOT EXECUTED PLAY. A real arm cannot undo a put-down: the checkpoint restore and the replay never happened in the world (#88: retries run from the REAL post-failure
        state). It exists for plan-ahead use of the simulator only (a dry run that is planned before anything is executed, like the real-rig Twin's). Scorecards, demos, games and every path that claims to
        show what the robot DID must never enable it; `play_with_retries` calls it only with `placement_replan_predictive=True` (#373 follow-up; default False)."""
        from .placement import replan_for_placement
        ck0, ev0 = self.checkpoint(), len(self.events)
        res = self.play(board, mv)
        if res.kind == "castle":
            return res

        def run():
            self.restore(ck0)
            del self.events[ev0:]
            (self.ctx or {}).pop("committed", None)          # a predicted replay starts from the checkpoint: the move is not made yet
            return self.play(board, mv)

        def yaw():
            for s in self.skills:
                if s.place_log:
                    return s.place_log[-1].get("yaw_deg")
            return None

        def set_avoid(a):
            for s in self.skills:
                s.avoid_place_yaws = a
        ck = lambda: (self.checkpoint(), list(self.events))

        def rs(c):
            self.restore(c[0])
            self.events[:] = c[1]
        best, tried = replan_for_placement(res, run, lambda r: r.err_mm, lambda r: r.ok, yaw, set_avoid, ck, rs)
        if tried is not None:
            best.place_tries = tried
        return best

    def play_with_retries(self, board, mv, retries=3, on_restore=None, placement_replan_predictive=False):
        """play(); on failure retry from the REAL post-failure state (no simulator restore: a real arm cannot undo, #88). `placement_replan_predictive=True` additionally re-plans a put-down that missed by more than 3 mm by restoring a checkpoint and replaying it (`play_placed`): a PREDICTION, never executed play; scorecards, demos and games leave it False. Between attempts the
        arm lets go, homes, and checks for displaced pieces (FIDE 7.4: restore upright shifted ones, announce + pause on toppled ones).
        Other grasp headings / narrower jaws on retries. -> (MoveResult of the last attempt, number of failed attempts before it);
        self.paused is True when a 7.4 pause ended the retries; self.n74 counts 7.4 events."""
        r = None
        self.attempt_log, self.ctx, self.paused, self.n74, self._retrying = [], None, False, 0, True
        for k in range(retries + 1):
            for s in self.skills:
                s.yaw_offset = np.deg2rad((0.0, 5.0, 2.5, 7.5, 1.25, 6.25)[min(k, 5)])
                s.open_extra = (0.009, 0.006, 0.004, 0.0025, 0.0025, 0.0025)[min(k, 5)]     # retries also narrow the jaw opening
            self.attempt = k
            r = self.play_placed(board, mv) if placement_replan_predictive else self.play(board, mv)
            if r.ok:
                break
            self.attempt_log.append(dict(attempt=k, phase=r.phase, why=r.why, knocked=list(r.knocked)))
            if (self.ctx or {}).get("committed"):          # the move is made: never re-run pick or place; only the go_home leg is retried
                if k < retries:
                    continue
                break
            if r.phase in ("tracking", "torque", "facing"):          # the arm froze / the trajectory is infeasible: do NOT keep moving (no recovery, no retry): pause and announce
                self.paused = True
                self.emit("announce", self.rk, None, None, f"robot stopped: {r.phase} fault ({r.why[:80]})")
                break
            if k < retries:
                if not self.recover(board, mv):
                    self.paused = True
                    r.why = f"paused_7.4 (piece displaced / toppled; announced) after {r.phase}: {r.why}"
                    r.phase = "paused_7.4"
                    break
        self.ctx, self._retrying = None, False
        for s in self.skills:
            s.yaw_offset = 0.0
            s.open_extra = 0.009
        return r, k

    @staticmethod
    def _rook_squares(board, mv):
        r = chess.square_rank(mv.from_square)
        if chess.square_file(mv.to_square) == 6:
            return chess.square_name(chess.square(7, r)), chess.square_name(chess.square(5, r))
        return chess.square_name(chess.square(0, r)), chess.square_name(chess.square(3, r))
