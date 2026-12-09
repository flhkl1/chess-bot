"""A whole game on the real board: you play White with your hands, the robot plays Black with Stockfish.

Turns are handed over at the keyboard: make your move, take your hand off the board, press Enter (or type the move).
The board is then READ with the overhead camera (board_reader.py: occupancy and colour, never the piece type).
Your move is the legal move whose resulting position matches the read on all 64 squares; when the read fits two moves
about equally, or fits none, you are asked.

After each robot move the board is read again and compared with the expected position. A move the planner finds no safe
way to do is handed to you ("please make Nf6 for me"); so is a capture once the robot's graveyard (the 12 spots on the
grey mat left of the h-file) is full. A promotion is finished by you: swap the pawn for a queen.
"""
from __future__ import annotations

import shutil
import time
from pathlib import Path

import chess
import chess.engine
import chess.pgn

from .board_reader import BoardReader, expect, make_reader
from .safety import SafetyAbort
from .session import PlanFailed

STOCKFISH = ("stockfish", "/usr/games/stockfish", str(Path.home() / "Desktop/chess/chess-bot/third_party/stockfish/usr/games/stockfish"))
ELO_RANGE = (1320, 3190)          # Stockfish 16's UCI_Elo range
SURE_MARGIN = 2.0                 # two different legal moves differ on >= 2 squares; a clean read fits one of them exactly
OFFSET_MIN_MM = 0.5               # an offset below this is within what the overhead fit can tell from noise: leave the piece at the centre
OFFSET_MAX_FRAC = 0.45            # beyond this fraction of a square the read is not an offset (a hand, a bad fit)
SURE = 0.15                       # read confidence from which a box counts as a piece (board_reader.WEAK: as "maybe a piece")


class Stop(Exception):
    pass


def _colour(c):
    return "white" if c else "black"


def compare(board, seen, reader):
    """[(square, what is wrong, cost)]: the position `board` against a read. A weak box (YOLO under SURE) is enough
    for an expected piece, and only a small cost where the square should be empty."""
    exp = {chess.square_name(s): p.color for s, p in board.piece_map().items()}
    out = []
    for sq in sorted(set(exp) | set(seen)):
        e, o = exp.get(sq), seen.get(sq)
        weak = o is not None and o.get("conf", 1.0) < SURE
        if o is None:
            out.append((sq, f"no piece seen (expected {_colour(e)})", 1.0))
        elif e is None:
            out.append((sq, f"a {_colour(reader.white(o))} piece seen (expected empty)", 0.25 if weak else 1.0))
        elif reader.white(o) != e:
            near = abs(o["L"] - reader.thr) < 20
            out.append((sq, f"the piece looks {_colour(not e)} (expected {_colour(e)})", 0.5 if near or weak else 1.0))
    return out


def real(mm):
    """The mismatches worth a person's attention (not a weak box on an empty square)."""
    return [m for m in mm if m[2] >= 0.5]


def rank_moves(board, seen, reader):
    """Legal moves, best fit to the read first: [(cost, move, mismatches)]. Promotions: one entry (queen); the read
    cannot tell the promoted piece."""
    out = []
    for mv in board.legal_moves:
        if mv.promotion not in (None, chess.QUEEN):
            continue
        b = board.copy(stack=False)
        b.push(mv)
        mm = compare(b, seen, reader)
        out.append((sum(c for *_, c in mm), mv, mm))
    out.sort(key=lambda r: r[0])
    return out


def _says(mm, n=4):
    return "; ".join(f"{s} {w}" for s, w, _ in mm[:n]) + (f" (+{len(mm) - n} more)" if len(mm) > n else "")


def parse_move(board, text):
    t = text.strip()
    for f in (board.parse_san, board.parse_uci):
        try:
            return f(t)
        except ValueError:
            pass
    try:
        return board.parse_san(t[0].upper() + t[1:]) if t[0] in "nbrqk" else None      # 'nf3' -> 'Nf3'
    except ValueError:
        return None


# ---- the game ------------------------------------------------------------------------------------------------
class Game:
    def __init__(self, session, board, engine, think, reader: BoardReader | None = None, ask=input, out=print, log_dir=None):
        self.s, self.board, self.engine, self.think = session, board, engine, think
        self.reader, self.ask, self.out = reader, ask, out
        self.log_dir = Path(log_dir) if log_dir else None
        L = session.twin.L
        self.robot = chess.BLACK if session.cfg.robot_color == "black" else chess.WHITE
        # the robot's graveyard holds only what it captured (layout human_keeps_captures); the twin parks the absent
        # pieces in slots first_free_slot.. and keeps 2 free, so a capture is safe while fewer than (slots - 3) are there
        self.tray_cap = len(L.tray_slots(0)) - 3

    # -- prompts --
    def _ask(self, prompt):
        a = self.ask(prompt).strip()
        if a.lower() in ("q", "quit", "exit", "stop"):
            raise Stop()
        return a

    def save(self):
        if self.log_dir is None:
            return
        self.log_dir.mkdir(parents=True, exist_ok=True)
        g = chess.pgn.Game.from_board(self.board)
        g.headers.update(Event="real board", White="human", Black=f"robot (Stockfish)", Date=time.strftime("%Y.%m.%d"))
        (self.log_dir / "game.pgn").write_text(str(g) + "\n")
        (self.log_dir / "game.fen").write_text(self.board.fen() + "\n")

    def event(self, kind, **kw):
        self.s.event(kind, **kw)

    # -- board checks --
    def check_board(self, what):
        """Read the board until it matches the position (or the human says carry on)."""
        if self.reader is None:
            return
        while True:
            expect(self.reader, self.board)
            seen = self.reader.read()
            if real(compare(self.board, seen, self.reader)):
                seen = self.reader.more(seen)
            self.reader.calibrate(self.board, seen)
            mm = real(compare(self.board, seen, self.reader))
            self.event("board_check", what=what, ok=not mm, mismatch=[m[:2] for m in mm], thr=round(self.reader.thr, 1))
            if not mm:
                self.out(f"  board check ({what}): all {len(seen)} pieces where they should be")
                return
            self.out(f"  board check ({what}): {_says(mm, 8)}")
            a = self._ask("  Put the board right and press Enter to look again (c = carry on anyway, q = stop): ")
            if a.lower() == "c":
                return

    # -- the human --
    def human_move(self):
        board = self.board
        while True:
            a = self._ask(f"\nYour move ({'White' if board.turn else 'Black'}, move {board.fullmove_number}): make it, take "
                          "your hand off the board, press Enter (or type it, e.g. e4; q = stop): ")
            if a:
                mv = parse_move(board, a)
                if mv is None:
                    self.out(f"  {a!r} is not a legal move here")
                    continue
                return self._promotion(mv)
            if self.reader is None:
                self.out("  no camera in this mode: type the move")
                continue
            expect(self.reader, board)              # the position BEFORE the human's move: a move out of date, the tone fit is robust to it
            seen = self.reader.read()
            ranked = rank_moves(board, seen, self.reader)
            if ranked[0][0] > 0:                    # not a clean fit: look at more frames before judging
                seen = self.reader.more(seen)
                ranked = rank_moves(board, seen, self.reader)
            still = sum(c for *_, c in compare(board, seen, self.reader))
            best_cost, best, mm = ranked[0]
            second = ranked[1][0] if len(ranked) > 1 else float("inf")
            self.event("read_move", best=best.uci(), cost=best_cost, second=second, unchanged=still,
                       thr=round(self.reader.thr, 1), seen=len(seen))
            if still <= best_cost:
                self.out("  I don't see a move on the board yet" + (f" (the read is off on: {_says(mm)})" if still else ""))
                continue
            if best_cost <= 1.0 and second - best_cost >= SURE_MARGIN:
                self.out(f"  you played {board.san(best)}" + (f"   (one square reads oddly: {_says(mm)})" if mm else ""))
                return self._promotion(best)
            self.out("  I am not sure what you played. Closest fits:")
            for i, (c, mv, m) in enumerate(ranked[:3], 1):
                self.out(f"   {i}) {board.san(mv):8s} {c:g} square(s) off" + (f": {_says(m, 3)}" if m else ""))
            b = self._ask("  Enter = 1, or 2 / 3, or type your move, r = look again: ")
            if b.lower() == "r":
                continue
            if b in ("", "1", "2", "3"):
                return self._promotion(ranked[int(b or 1) - 1][1])
            mv = parse_move(board, b)
            if mv is not None:
                return self._promotion(mv)
            self.out(f"  {b!r} is not a legal move here")

    def _promotion(self, mv):
        if mv.promotion is None:
            return mv
        a = self._ask("  Promote to? q / r / b / n (Enter = queen): ").lower()
        p = {"r": chess.ROOK, "b": chess.BISHOP, "n": chess.KNIGHT}.get(a[:1], chess.QUEEN)
        return chess.Move(mv.from_square, mv.to_square, promotion=p)

    # -- where every piece really stands (cb-rix3) --
    def piece_offsets(self, seen):
        """{square: (x, y) m}: the cameras' measured position of every piece of the CURRENT position that stands more than OFFSET_MIN_MM off its square centre, for the twin to plan with.
        The planner then grasps at the measured centre and checks the neighbours against where they really are (Twin._begin puts every piece at its offset), and still places on the exact
        target square centre. Skipped: weak boxes, knights (an overhead-only fit of their asymmetric head is unreliable: g1 read 9-14 mm off when it was 3), and reads further than
        OFFSET_MAX_FRAC of a square from the centre (a bad fit or a hand, never an offset the robot should plan around)."""
        L = self.s.twin.L
        out, why = {}, {}
        for sq, o in seen.items():
            p = self.board.piece_at(chess.parse_square(sq))
            if p is None or p.piece_type == chess.KNIGHT or o.get("conf", 1.0) < SURE or "xy_mm" not in o:
                continue
            c = L.square_xy(sq) * 1000.0
            d = float(((o["xy_mm"][0] - c[0]) ** 2 + (o["xy_mm"][1] - c[1]) ** 2) ** 0.5)
            if d < OFFSET_MIN_MM:
                continue
            if d > OFFSET_MAX_FRAC * L.square * 1000.0:
                why[sq] = round(d, 1)
                continue
            out[sq] = (o["xy_mm"][0] / 1000.0, o["xy_mm"][1] / 1000.0)
        self.event("piece_offsets", n=len(out), squares={sq: round(float(((x * 1000 - L.square_xy(sq)[0] * 1000) ** 2 + (y * 1000 - L.square_xy(sq)[1] * 1000) ** 2) ** 0.5), 1) for sq, (x, y) in out.items()}, ignored_far=why)
        return out

    # -- the robot --
    def captured_by_robot(self):
        mine = not self.robot
        return 16 - sum(len(self.board.pieces(t, mine)) for t in chess.PIECE_TYPES)

    def robot_move(self):
        board = self.board
        res = self.engine.play(board, chess.engine.Limit(time=self.think))
        mv = res.move
        san = board.san(mv)
        self.out(f"\nRobot ({'Black' if self.robot == chess.BLACK else 'White'}) plays {san}  ({mv.uci()}).  Hands off the board.")
        self.event("robot_choice", move=mv.uci(), san=san)
        by_hand = None
        if board.is_capture(mv) and self.captured_by_robot() >= self.tray_cap:
            by_hand = "my graveyard is full"
        plan_mv = chess.Move(mv.from_square, mv.to_square) if mv.promotion else mv     # the pawn moves; you swap it
        offsets = None
        if by_hand is None and self.reader is not None:
            try:                                 # the start of the robot's own turn: a fresh look at every piece (the opponent's hand and move invalidate any earlier scan)
                expect(self.reader, self.board)
                offsets = self.piece_offsets(self.reader.read()) or None
            except Exception as e:               # a perception hiccup must never stop the move: plan from the square centres, say so
                self.out(f"  (could not measure the pieces' positions: {type(e).__name__}: {e}; planning from the square centres)")
        if by_hand is None:
            try:
                rep = self.s.robot_move(board, plan_mv, verify=False, scan_offsets=offsets)
                if not rep.executed:
                    by_hand = "this is a dry run: the arm did not move"
            except PlanFailed as e:
                by_hand = f"I found no safe way to do it ({e})"
                self.event("robot_by_hand", move=mv.uci(), why=str(e))
            except SafetyAbort as e:
                self._recover(mv, san, e)
        if by_hand:
            cap = board.piece_at(mv.to_square) or (board.is_en_passant(mv) and "pawn")
            self.out(f"  Please make my move {san} for me by hand{' (and put the captured piece aside)' if cap else ''}: "
                     f"{by_hand}.")
            self._ask("  Press Enter when it is on the board: ")
        if mv.promotion:
            self._ask(f"  Promotion: swap my pawn on {chess.square_name(mv.to_square)} for a "
                      f"{'black' if self.robot == chess.BLACK else 'white'} {chess.piece_name(mv.promotion)}, then press Enter: ")
        board.push(mv)
        return mv

    def _recover(self, mv, san, err):
        """An abort mid-move: the arm holds where it stopped. The human puts the board right, then the arm goes home."""
        self.event("robot_abort", move=mv.uci(), why=str(err))
        self.out(f"  STOPPED mid-move: {err}")
        self.out("  The arm is holding where it stopped (torque ON). Take any piece out of the gripper and keep your "
                 "hands clear of the arm.")
        self._ask("  Press Enter and the arm goes back to its rest (q = stop the game here): ")
        after = self.board.copy()
        after.push(mv)
        self.s.estop.reset()
        self.s.snap_home(after)
        # game 1: the board was read while the knight was still being put on f6 by hand: ask first, then read
        self._ask(f"  The arm is at rest. Finish my move {san} by hand, take your hand away, then press Enter: ")

    # -- the loop --
    def run(self, max_plies=400):
        self.out(f"\nYou play {'White' if self.robot == chess.BLACK else 'Black'}; the robot plays "
                 f"{'Black' if self.robot == chess.BLACK else 'White'}. q at any prompt stops the game (the arm stays "
                 "where it is, torque ON). Put the black pieces you capture away from the board, not on its left: "
                 "that grey mat is the robot's graveyard.")
        self.check_board("before the start")
        for _ in range(max_plies):
            if self.board.is_game_over(claim_draw=True):
                break
            if self.board.turn == self.robot:
                self.robot_move()
                self.save()
                self.check_board("after my move")
            else:
                mv = self.human_move()
                self.board.push(mv)
                self.event("human_move", move=mv.uci())
                self.save()
            self.out(f"  position: {self.board.fen()}")
        o = self.board.outcome(claim_draw=True)
        self.out(f"\nGame over: {o.result() if o else '*'} ({o.termination.name.lower().replace('_', ' ') if o else 'stopped'})")
        return self.board


def find_engine(name=None):
    for c in ([name] if name else []) + list(STOCKFISH):
        p = shutil.which(c) or (c if Path(c).is_file() else None)
        if p:
            return p
    raise SystemExit("no Stockfish found: pass --engine /path/to/stockfish")


def open_engine(path, elo):
    eng = chess.engine.SimpleEngine.popen_uci(path)
    if elo:
        e = int(min(max(elo, ELO_RANGE[0]), ELO_RANGE[1]))
        eng.configure({"UCI_LimitStrength": True, "UCI_Elo": e})
        return eng, f"{eng.id.get('name', 'engine')} at Elo {e}"
    return eng, f"{eng.id.get('name', 'engine')} at full strength"


def play(s, args, ask=input, out=print):
    """run.py play: the session `s` is built (dry run: you type every move and the twin only plans the robot's)."""
    board = chess.Board(args.fen) if args.fen else chess.Board()
    path = find_engine(args.engine)
    eng, desc = open_engine(path, args.elo)
    out(f"engine: {desc} ({path}), {args.think:g} s per move")
    reader = None
    cam = s.rig.get("overhead")
    if cam is not None and not args.no_read:
        reader = make_reader(s.cfg, cam, (s.rec.dir / "reads") if s.rec else None)
    elif not args.no_read:
        out("no overhead camera in this mode: you type every move (and the robot's moves are only planned)")
    log_dir = s.rec.dir if s.rec else Path("runs") / f"play_{time.strftime('%Y%m%d_%H%M%S')}"
    g = Game(s, board, eng, args.think, reader, ask, out, log_dir)
    over = False
    try:
        g.run()
        over = True
    except Stop:            # q: the arm stays where it is (normally parked: every prompt comes with the arm at rest)
        out(f"\nstopped; the arm stays where it is, torque ON. To go on later from here: run.py play --execute "
            f"--fen '{board.fen()}'")
    finally:
        g.save()
        eng.quit()
        out(f"game saved in {log_dir}/game.pgn")
    if over:
        s.finish(board)
    return board
