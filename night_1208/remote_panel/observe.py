#!/usr/bin/env python3
"""What the robot is doing right now: the panel's Observe tab (Firestore observe/*). Runs as chessbot-observe.service.

READ-ONLY on the robot: it never opens the serial port or takes the arm lock, and opens a camera only for an idle grab (below).
Everything else comes from files the robot programs already write and from /proc:
  processes   play_loop.py / run_real.py (Yuan's wrist closed loop), rig_pnp.py / play_game.py (the slow open-loop planner,
              Session.robot_move), rig_pnp_fast.py / selfplay.py / ik_chess/real/run.py (the fast mover)
  the log     the live process's own stdout file (/proc/PID/fd/1, or the `tee FILE` of its pipeline), else the newest run log in
              ~/Desktop/chess/run_logs, yuan-closed-loop/out, the Claude scratchpad (LOG_DIRS); a job started from the Robot tab:
              the agent's status/log document
  recording   the runner's `recording to DIR`: joints.jsonl (motion phase, servo temperatures), verify_*_overhead.jpg, reads/*.jpg
  wrist loop  yuan-closed-loop/out/NAME/looks.jsonl (the stage of every look) and loop_NNN_TAG(_ann).jpg (wrist frames)
  arm lock    /proc/locks (who holds ${XDG_RUNTIME_DIR}/ik_long_arm.lock; the file itself is only stat()ed)
  live frames ~/Desktop/chess/run_logs/live/<cam>.jpg/.json (+ <cam>_full.jpg): written about once a second per camera by
              ik_chess/real/cameras.py in every robot program, and by IdleGrabber when no program has the cameras: while someone
              watches the Observe tab (observe_watch/{uid} heartbeats) or a consumer touches run_logs/live/REQUEST, it takes
              ${XDG_RUNTIME_DIR}/chess_cameras.lock exclusively without waiting (cameras.py holds it shared), grabs one frame from
              every camera (~1 s), lets go, and writes the same files (undistorted, the rig's colour settings)

Documents (only the allowlist may read them, firestore.rules):
  observe/current   the hero state, planner, live move with its stages, board, temperatures, lock, processes (small, often)
  observe/history   the run's moves and important events          observe/log  the run's log tail (noise lines dropped)
  observe/frame_wrist, frame_overhead, frame_side   480 px JPEG thumbnails of the newest saved frames
  observe/board     the board-state service's newest read (run_logs/board_state/state.json: tracked FEN, last moves, the fused and
                    per-camera reads), only while someone watches, when its read counter moved: every 2.5 s if a letter or the
                    position changed, else every 7.5 s
  observe/eval      Stockfish 16 (UCI_Elo 2500, ~1 s, nice 15) on the board-state service's tracked FEN while the page's toggle
                    (observe/controls.stockfish_eval, written by the page) is on: one engine process (sf_eval.py) from on to off,
                    one search per new position while someone watches; written when it changes
  observe/trace     the Pipeline view: a traced game's (traced_play_loop.py) per-stage latency and accuracy, from its span file
                    run_logs/trace/*.jsonl (trace_view.py), only while someone watches, at most every 5 s when new spans arrived
  observe/live      the live frame of every camera (640 px, ~30 KB each, one document), at most every 2 s when one changed, else
                    every 15 s, and only while someone watches (a viewer's heartbeat in observe_watch/{uid}, written by the page)

Writes are throttled per document and counted per day (WRITE_BUDGET): past the soft limit everything slows 4x, past the hard
limit only a slow heartbeat goes out, so a long session can never use up the project's free daily Firestore writes that the
Robot and Terminal tabs need.

    .venv/bin/python observe.py run              # the service
    .venv/bin/python observe.py parse LOG [...]  # parse a log offline and print the documents (no Firestore, no /proc)
    .venv/bin/python observe.py once             # one tick against the live PC, print the documents (no Firestore)
    .venv/bin/python observe.py grab             # one idle grab now (refused while a robot program runs), print what it wrote
"""
import json
import math
import os
import re
import signal
import socket
import sys
import threading
import time
from collections import deque
from pathlib import Path

HOME = Path.home()
CHESS = HOME / "Desktop/chess"
REPO = Path(os.environ.get("CHESSBOT_REPO", CHESS / "chess-bot-long-arm")).expanduser()
YUAN = CHESS / "yuan-closed-loop"
KEY = Path(os.environ.get("CHESSBOT_REMOTE_KEY", "~/.config/chessbot-remote/service-account.json")).expanduser()
LOCK = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / "ik_long_arm.lock"
SCRATCH = "/tmp/claude-1000/-home-jack-Desktop-chess/*/scratchpad"      # every Claude session's scratchpad (a glob)
LOG_DIRS = [p for p in os.environ.get("OBSERVE_LOG_DIRS", f"{CHESS}/run_logs:{YUAN}/out:{SCRATCH}").split(":") if p]
STATE_DIR = HOME / ".cache/chessbot-observe"
GAMES = REPO / "ik_chess/games/world_championships.jsonl"

TICK_S = 1.0
MIN_S = {"current": 2.0, "log": 5.0, "history": 4.0}     # per-document minimum interval between writes
FRAME_CAM_S, FRAME_ANY_S = 5.0, 3.0                       # a camera's thumbnail at most every 5 s, any thumbnail every 3 s
HEARTBEAT_S = 120.0
SOFT, HARD = (int(x) for x in os.environ.get("OBSERVE_WRITE_BUDGET", "9000,14000").split(","))
THUMB_W, THUMB_Q = 480, 68
# live cameras: the files cameras.py writes during a run (and IdleGrabber when idle) -> observe/live, only while someone watches
LIVE_DIR = Path(os.environ.get("CHESS_LIVE_DIR", CHESS / "run_logs/live"))
LIVE_REQUEST = LIVE_DIR / "REQUEST"                       # touched (at least once a minute) by a consumer: idle grabs go on unwatched
CAM_LOCK = Path(os.environ.get("XDG_RUNTIME_DIR") or "/tmp") / "chess_cameras.lock"     # the same lock ik_chess/real/cameras.py holds
CAM_WANT = CAM_LOCK.with_suffix(".want")
CAM_CONFIG = REPO / "calib/ik_real_long.json"             # the rig's camera paths (cam_overhead / cam_diagonal / cam_wrist)
LIVE_CAMS = {"overhead": "overhead", "diagonal": "side", "wrist": "wrist"}     # the rig's name -> the panel's tile
LIVE_PUB_S, LIVE_KEEP_S, LIVE_MAX_AGE = 2.0, 15.0, 300.0  # observe/live: at most every 2 s when a camera changed, else every 15 s
WATCH_S = 100.0                                           # a viewer's heartbeat (the page writes one every 40 s) counts this long
# the board-state service's newest read -> observe/board, only while someone watches and only when its read counter n moved:
# at most every 2.5 s when the position or a read letter changed, else every 7.5 s (so the page's 15 s stale warning means it)
BOARD_STATE = Path(os.environ.get("OBSERVE_BOARD_STATE", CHESS / "run_logs/board_state/state.json"))
BOARD_PUB_S, BOARD_KEEP_S = 2.5, 7.5
BOARD_KEYS = ("t", "n", "ok", "fen", "moves", "ages", "cams", "still_cost", "best", "candidate", "streak", "fused", "per_cam", "why", "seconds")
IDLE_CYCLE_S, GRAB_MAX_S, GRAB_SETTLE = 3.0, 2.5, 4
# Stockfish on the tracked position (the Observe tab's toggle, observe/controls.stockfish_eval): sf_eval.py with python-chess from
# the chess-bot-ik-real venv, under nice -n 15, one engine process while the toggle is on, one ~1 s search per new FEN while watched
SF_PY = Path(os.environ.get("OBSERVE_SF_PY", CHESS / "chess-bot-ik-real/.venv/bin/python"))
SF_HELPER = Path(__file__).resolve().with_name("sf_eval.py")       # idle grabs: every 3 s, at most 2.5 s each, 4 frames to settle
START_FEN = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w"
# the Pipeline view: a traced game's spans (traced_play_loop.py -> run_logs/trace/*.jsonl, read by trace_view.py) -> observe/trace,
# only while someone watches: at most every 5 s when new spans arrived (x4 past the soft budget), and once when the run starts or ends
TRACE_PUB_S, TRACE_MAX_BYTES = 5.0, 700_000

SCRIPT_RE = re.compile(r"(?:^|[\s/])(traced_play_loop|play_loop|run_real|rig_pnp_fast|rig_pnp|play_game|selfplay)\.py\b|ik_chess/real/(run)\.py\b")
MODES = {
    "play_loop": ("loop", "whole game"), "traced_play_loop": ("loop", "whole game (traced)"), "run_real": ("loop", "single pick (go.sh)"),
    "rig_pnp": ("slow", "pick-and-place list (rig_pnp)"), "play_game": ("slow", "whole game (play_game)"),
    "rig_pnp_fast": ("fast", "pick-and-place list (rig_pnp_fast)"), "selfplay": ("fast", "self-play (selfplay)"),
    "run": ("fast", "runner (ik.sh run.py)"),
}
MODE_LABEL = {"loop": "Closed loop (Yuan's wrist loop)", "slow": "Open loop: slow planner", "fast": "Open loop: fast mover"}

STAGES = [("leave", "Leave home"), ("hover", "Hover"), ("look", "Look · read piece"), ("descend", "Descend"), ("close", "Close jaw"),
          ("check", "Grasp check"), ("carry", "Lift · carry"), ("place", "Place"), ("release", "Release · post look"),
          ("home", "Go home"), ("verify", "Board verify")]
SIDX = {k: i for i, (k, _) in enumerate(STAGES)}
PHASE_STAGE = {"approach": "hover", "descent": "descend", "close": "close", "lift": "check", "carry": "carry", "place": "place",
               "release": "release", "retreat": "home"}
LOOK_TAG = [(re.compile(r"^(hover|nadir)"), "look"), (re.compile(r"^(orient_clear|reorient)"), "look"),
            (re.compile(r"^(pre|final)\d"), "descend"), (re.compile(r"^jaw_close"), "close"), (re.compile(r"^carry"), "carry"),
            (re.compile(r"^(orient_place|phover|ppre|pfinal)"), "place"), (re.compile(r"^(jaw_release|post)"), "release")]
TAG_LABEL = [("hoverC", "hover look (re-centred)"), ("hoverT", "hover look (turned)"), ("hover", "hover look"), ("nadir", "nadir look"),
             ("pre", "pre-grasp look"), ("final", "final look before the close"), ("phover", "place: hover look"),
             ("ppre", "place: pre look"), ("pfinal", "place: final look"), ("post", "post-release look")]
PIECE_NAME = {"p": "pawn", "n": "knight", "b": "bishop", "r": "rook", "q": "queen", "k": "king"}

ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
NOISE = re.compile(r"^\s*(clearance:|clearance search|timing \(topp|WARNING:root:|\{\s+'|'safe goal_pos'|/tmp/ik_chess_meshes|={20,}|\s*\* |"
                   r"amdgpu\.ids|servo gains )|^\s+'\w+': \{|^\s+'safe goal_pos'")
UCI = r"[a-h][1-8][a-h][1-8][qrbn]?"
R = {k: re.compile(v) for k, v in {
    "real": r"REAL ARM MODE: (\w+)\s+speed x([\d.]+)",
    "rec": r"^recording to (\S+)",
    "hdr": r"^(?:moves (?P<moves>\S+)|game (?P<game>\S+) (?P<players>.*?)), (?P<n>\d+) plies; from ply (?P<from>\d+): (?P<fen>.+)$",
    "selfplay": r"^selfplay: (?P<game>\S+) (?P<rest>.*?), (?P<n>\d+) plies",
    "plan": r"^\s+(?P<name>[^:]+?): (?P<ok>OK|FAILED(?: \((?P<why>.*)\))?); (?P<ticks>\d+) ticks = (?P<dur>[\d.]+) s planned"
            r"(?:, (?P<ck>\d+) grasp checkpoint\(s\), planned in (?P<pt>[\d.]+) s)?",
    "scale": r"^\s+planner speed is above the .*running this segment at x([\d.]+)",
    "timing": r"^\s+timing \(.*?\): ([\d.]+) s planned -> ([\d.]+) s over",
    "robot_move": rf"^robot move (?P<name>.+?) \((?P<uci>{UCI})\) mode=(?P<mode>\S+) speed x(?P<speed>[\d.]+)",
    "home_first": r"^\s+the arm is (\d+) deg from its rest",
    "grasp": r"^\s+grasp(?: (?P<ck>\S+))?: jaw (?P<jaw>-?[\d.]+) deg, planned squeeze (?P<sq>-?[\d.]+) deg -> (?P<v>holding a piece|CLOSED ON NOTHING)",
    "stall": r"^\s+jaw stalled on the piece at (-?[\d.]+) deg: holding it at (-?[\d.]+) deg",
    "cams": r"^\s+cameras \((?P<cams>[^)]*)\): (?P<res>.*)$",
    "move_skip": rf"^MOVE (?P<uci>{UCI}): SKIPPED(?P<why>.*)$",
    "move": rf"^MOVE (?P<uci>{UCI}) \((?P<pc>\w)\): (?P<rest>.*)$",
    "ply": r"^PLY (?P<ply>\d+) (?P<san>\S+): (?P<rest>.*)$",
    "pause": r"^PAUSE: (.*)$",
    "your_move": rf"^YOUR MOVE \((?P<side>\w+)\): (?P<san>\S+) \((?P<uci>{UCI})\)",
    "waiting": r"^\s+waiting (\d+) s: (.*)$",
    "hot": r"^\s+HOT \[([-\d., ]+)\]",
    "cooling": r"^\s+cooling (\d+) min: \[?([-\d., ]*)\]?",
    "cooled": r"^\s+cooled: \[?([-\d., ]*)\]?",
    "stop": r"^STOP: (.*)$",
    "stopped": r"^STOPPED (.*)$",
    "loop_stop": r"^loop stopped: (.*)$",
    "hop": rf"^\s+hop (?P<frm>[a-h][1-8]) -> (?P<to>[a-h][1-8]|table) \((?P<pc>\w)\): (?P<res>done|STOPPED at (?P<stage>\w+): (?P<why>.*?)) "
           r"in (?P<s>[\d.]+) s(?:; seen \[(?P<err>[-\d., e]+)\] mm from the centre)?$",
    "handoff": rf"^\s+the runner's open-loop planner makes (?P<uci>{UCI}) \((?P<why>.*)\)$",
    "pick": r"^pick: piece at \[(-?[\d.]+), (-?[\d.]+)\] mm",
    "jaw_closed": r"^jaw closed: commanded (-?[\d.]+) deg, reads (-?[\d.]+) deg",
    "gcheck": r"^grasp check: (?P<v>held|MISSED|missed)\b:?\s*(?P<rest>.*)$",
    "carry": r"^\s+carry at (\d+) mm",
    "neigh": r"^\s+(among neighbours|grasp orientation|gripper held vertical):",
    "place_or": r"^\s+place orientation:",
    "post": r"^post-release look: .*'seen_err_mm': \[(-?[\d.e-]+), (-?[\d.e-]+)\]",
    "looks": r"^(\d+) looks, (\d+) without a board pose; frames and log in (\S+)",
    "game": r"^GAME: (.*)$",
    "game_done": r"^(GAME DONE|GO DONE|SUMMARY DONE)",
    "pnp": r"^(PNP|PNP-FAST|SELFPLAY): (.*)$",
    "exit": r"^EXIT (-?\d+)",
    "exc": r"^(?:[\w.]+\.)?(\w*(?:Error|Abort|Exception|EStop|Interrupt))(?:: (.*))?$",
    "fast_noplan": rf"^\s+no fast plan for (?P<uci>{UCI}):",
    "models": r"^(perception on|models warmed up|  fast mover: )",
    "rr_hdr": r"^board frame: square .*?; (pawn|knight|bishop|rook|queen|king) on [a-h][1-8]",
    "rr_sag": r"^expected sag: \d+ mm over ([a-h][1-8]), \d+ mm over ([a-h][1-8])",
    "final_fen": r"final ((?:[pnbrqkPNBRQK1-8]+/){7}[pnbrqkPNBRQK1-8]+ [wb])",
}.items()}


def now():
    return time.time()


def rnd(x, n=1):
    return None if x is None else round(float(x), n)


# ---------------------------------------------------------------------------------------------------------------- the board
class Board:
    """Piece placement only (no legality): enough to draw the diagram and replay a game's moves."""

    def __init__(self, fen=START_FEN):
        parts = fen.split()
        self.sq, self.turn = {}, (parts[1] if len(parts) > 1 else "w")
        for r, row in enumerate(parts[0].split("/")):
            f = 0
            for ch in row:
                if ch.isdigit():
                    f += int(ch)
                else:
                    self.sq["abcdefgh"[f] + str(8 - r)] = ch
                    f += 1

    def apply(self, uci):
        a, b = uci[:2], uci[2:4]
        p = self.sq.pop(a, None)
        if p is None:
            return False
        if p in "Kk" and abs(ord(a[0]) - ord(b[0])) == 2:                       # castling: the rook too
            rf, rt = ("h", "f") if b[0] == "g" else ("a", "d")
            r = self.sq.pop(rf + a[1], None)
            if r:
                self.sq[rt + a[1]] = r
        if p in "Pp" and a[0] != b[0] and b not in self.sq:                       # en passant
            self.sq.pop(b[0] + a[1], None)
        if len(uci) == 5:
            p = uci[4].upper() if p.isupper() else uci[4].lower()
        self.sq[b] = p
        self.turn = "b" if p.isupper() else "w"
        return True

    def fen(self):
        rows = []
        for r in range(8, 0, -1):
            row, gap = "", 0
            for f in "abcdefgh":
                p = self.sq.get(f + str(r))
                if p:
                    row += (str(gap) if gap else "") + p
                    gap = 0
                else:
                    gap += 1
            rows.append(row + (str(gap) if gap else ""))
        return "/".join(rows) + " " + self.turn


_games = {}


def game_moves(gid):
    if gid not in _games:
        _games[gid] = None
        try:
            with open(GAMES) as f:
                for line in f:
                    if f'"id": "{gid}"' in line or f'"id":"{gid}"' in line:
                        g = json.loads(line)
                        mv = g.get("moves") or g.get("uci")
                        _games[gid] = mv.split() if isinstance(mv, str) else list(mv)
                        break
        except OSError:
            pass
    return _games[gid]


# ---------------------------------------------------------------------------------------------------------------- one move
class Move:
    def __init__(self, ply, uci, san, piece, by, t, mode, sub="", tries=1):
        self.ply, self.uci, self.san, self.piece, self.by, self.t0, self.tries = ply, uci, san, piece, by, t, tries
        na = set()
        if mode in ("slow", "fast"):
            na.add("look")
        if sub.startswith("single pick"):
            na.add("verify")
        self.stages = [{"k": k, "label": l, "st": "na" if k in na else "todo", "t0": None, "t1": None, "note": ""} for k, l in STAGES]
        self.cur = -1
        self.plan_s = self.motion_s = 0.0
        self.held = False
        self.err_mm = None
        self.hops, self.notes = [], []
        self.result = None
        self.done = False
        self.sub_planner = False      # the closed loop handed this move to the open-loop planner

    def stage(self, key, t, note=None, back=False):
        i = SIDX[key]
        s = self.stages[i]
        if s["st"] == "na":
            return
        if i == self.cur:
            if note:
                s["note"] = note
            return
        if i < self.cur:
            if not back:
                return
            for x in self.stages[i:]:
                if x["st"] != "na":
                    x.update(st="todo", t0=None, t1=None, note="")
        elif self.cur >= 0 and self.stages[self.cur]["st"] == "live":
            self.stages[self.cur].update(st="done", t1=t)
        for x in self.stages[max(self.cur + 1, 0):i]:
            if x["st"] == "todo":
                x["st"] = "skip"
        s.update(st="live", t0=t, t1=None)
        if note:
            s["note"] = note
        self.cur = i

    def mark(self, key, st, note=None, t=None):
        s = self.stages[SIDX[key]]
        if s["st"] == "na":
            return
        if SIDX[key] > self.cur:              # a result for a stage not reached in the log (printed after the motion): reach it
            self.stage(key, t)
        s["st"] = st
        if st != "live" and s["t1"] is None and s["t0"] is not None:
            s["t1"] = t
        if note:
            s["note"] = note

    def finish(self, t, ok=True):
        if 0 <= self.cur and self.stages[self.cur]["st"] == "live":
            failed_before = any(x["st"] == "bad" for x in self.stages)
            self.stages[self.cur].update(st="done" if ok or failed_before else "bad", t1=t)
        self.done = True

    def doc(self):
        return {"ply": self.ply, "uci": self.uci, "san": self.san, "piece": self.piece, "piece_name": PIECE_NAME.get((self.piece or "").lower(), ""),
                "white": bool(self.piece and self.piece.isupper()), "by": self.by, "try": self.tries, "since": rnd(self.t0, 2),
                "stages": self.stages, "cur": SIDX_KEYS[self.cur] if self.cur >= 0 else None, "plan_s": rnd(self.plan_s), "motion_s": rnd(self.motion_s),
                "hops": self.hops[-4:], "notes": self.notes[-6:], "err_mm": rnd(self.err_mm), "done": self.done, "result": self.result,
                "planner": self.sub_planner}


SIDX_KEYS = [k for k, _ in STAGES]


def move_doc(mv, live):
    d = mv.doc()
    if not live:      # the run is over: nothing is still going on
        d["stages"] = [{**x, "st": "done"} if x["st"] == "live" else x for x in d["stages"]]
    return d


# ---------------------------------------------------------------------------------------------------------------- the log parser
class Run:
    """Everything one run's log says, fed line by line. t = when the line arrived (None while catching up on an old log)."""

    def __init__(self, name, mode=None, sub="", args=None, log_path=None):
        self.name, self.mode, self.sub, self.log_path = name, mode, sub, log_path
        self.args = args or {}
        self.real = None
        self.speed = None
        self.rec_dir = self.out_dir = None
        self.title = ""
        self.moves_list, self.from_ply, self.start_fen = None, 0, None
        self.board = Board(self.args["fen"]) if self.args.get("fen") else None
        self.board_src = "command line" if self.board else None
        self.last_uci = None
        self.next_ply = None
        self.move = None
        self.rows, self.events = [], deque(maxlen=50)
        self.tail = deque(maxlen=90)
        self.pause = None
        self.handoff = None
        self.stop = None
        self.summary = None
        self.ended = None             # "done" / "stopped" / "failed"
        self.state_hint = ("STARTING", "starting up", None)
        self.motion_until = 0.0
        self.last_seg = None
        self.temps = None
        self.cooling = False
        self.t_first = self.t_last = None
        self.n_lines = 0
        self.looks_t = 0.0
        self.look_tag = None
        if self.args.get("moves"):
            self.moves_list = [m for m in self.args["moves"].split(",") if m]
        if self.args.get("game") and not self.moves_list:
            self.moves_list = game_moves(self.args["game"])
            if self.args.get("from_ply") is not None:
                self.from_ply = int(self.args["from_ply"])

    # ---- helpers
    def ev(self, t, k, s):
        self.events.append({"t": rnd(t, 2), "k": k, "s": s[:260]})

    def infer_mode(self, line):
        if self.mode:
            return
        if re.match(r"^(pieces \(mm|\s+hop |pick: piece at|post-release look|\d+ looks,|\s+among neighbours|board frame: square)", line):
            self.mode, self.sub = "loop", self.sub or ("whole game" if self.moves_list else "")
        elif re.match(r"^(\s+fast mover:|PNP-FAST|SELFPLAY|selfplay:)", line) or re.match(rf"^\s+fast {UCI}:", line):
            self.mode = "fast"
        elif re.match(r"^(robot move |PNP: )", line):
            self.mode = "slow"

    def board_at(self, ply):
        """The game's board before ply `ply` (replayed from the header's position)."""
        if self.moves_list is None or self.start_fen is None:
            return
        b = Board(self.start_fen)
        last = None
        for u in self.moves_list[self.from_ply:ply]:
            if b.apply(u):
                last = u
        self.board, self.board_src, self.last_uci = b, "replayed from the log", last

    def apply(self, uci):
        if self.board is not None and self.board.apply(uci):
            self.last_uci = uci

    def piece_on(self, sq):
        return self.board.sq.get(sq) if self.board else None

    def cur_ply_uci(self):
        if self.moves_list is not None and self.next_ply is not None and self.next_ply < len(self.moves_list):
            return self.next_ply, self.moves_list[self.next_ply]
        return self.next_ply, None

    def open_move(self, t, uci=None, san=None, by=None, ply=None):
        if self.move is not None and not self.move.done and self.move.uci == uci and uci:
            return self.move
        prev = self.move
        if ply is None and uci is None:
            ply, uci = self.cur_ply_uci()
        tries = 1
        if prev is not None and uci and prev.uci == uci and prev.result in ("retry", "missed", "failed"):
            tries = prev.tries + 1
        pc = self.piece_on(uci[:2]) if uci else None
        by = by or {"loop": "loop", "slow": "planner", "fast": "fast mover"}.get(self.mode, "?")
        self.move = Move(ply, uci, san, pc, by, t, self.mode, self.sub, tries)
        self.pause = None
        self.cooling = False
        return self.move

    def need_move(self, t):
        """A line that only happens inside a move: the move it belongs to (opened if none is)."""
        if self.move is None or self.move.done:
            if self.mode == "loop" and not (self.summary or self.ended):
                return self.open_move(t)
            return None
        return self.move

    def row(self, t, mv, by, result, ok, total=None, plan=None, motion=None, note="", san=None, ply=None, uci=None, tries=None, piece=None):
        r = {"ply": ply if ply is not None else (mv.ply if mv else None), "uci": uci or (mv.uci if mv else None),
             "san": san or (mv.san if mv else None), "piece": piece or (mv.piece if mv else None), "by": by,
             "tries": tries or (mv.tries if mv else 1), "plan_s": rnd(plan if plan is not None else (mv.plan_s if mv else None)),
             "motion_s": rnd(motion if motion is not None else (mv.motion_s if mv else None)), "total_s": rnd(total),
             "result": result, "ok": ok, "err_mm": rnd(mv.err_mm) if mv else None, "note": note[:200], "t": rnd(t, 1)}
        if r["plan_s"] == 0 and r["motion_s"] == 0 and by == "person":
            r["plan_s"] = r["motion_s"] = None
        self.rows.append(r)
        if len(self.rows) > 80:
            del self.rows[0]
        return r

    # ---- the parser
    def feed(self, raw, t):
        line = ANSI.sub("", raw).replace("\r", "").rstrip()
        if not line.strip():
            return
        self.n_lines += 1
        if t is not None:
            self.t_first = self.t_first or t
            self.t_last = t
        self.infer_mode(line)
        k = self.handle(line, t)
        if not NOISE.match(line):
            self.tail.append({"t": rnd(t, 1), "s": line[:240], "k": k or classify(line)})

    def handle(self, line, t):
        m = R["real"].search(line)
        if m:
            self.real, self.speed = True, float(m.group(2))
            return "info"
        m = R["rec"].match(line)
        if m:
            p = Path(m.group(1))
            self.rec_dir = p if p.is_absolute() else (Path(self.args.get("cwd") or REPO) / p)
            self.ev(t, "info", f"recording to {m.group(1)}")
            return "info"
        if R["models"].match(line):
            self.state_hint = ("STARTING", line.strip()[:120], t)
            return "info"
        m = R["hdr"].match(line)
        if m:
            self.from_ply = int(m["from"])
            self.next_ply = self.from_ply
            self.start_fen = m["fen"]
            if m["moves"]:
                self.moves_list = [x for x in m["moves"].split(",") if x]
                self.title = f"moves {m['moves']}"
            else:
                self.moves_list = game_moves(m["game"]) or self.moves_list
                self.title = f"game {m['game']} {m['players']}"
            self.board, self.board_src, self.last_uci = Board(m["fen"]), "the run's start position", None
            self.ev(t, "run", f"{self.title}: {m['n']} plies from ply {m['from']}")
            return "move"
        m = R["selfplay"].match(line)
        if m:
            self.mode = self.mode or "fast"
            self.moves_list = game_moves(m["game"])
            self.from_ply = int(self.args.get("from_ply") or 0)
            self.next_ply = self.from_ply
            self.start_fen = START_FEN
            self.board_at(self.from_ply)
            self.title = f"self-play {m['game']} {m['rest']}"
            self.ev(t, "run", self.title)
            return "move"

        # ---- plans and motion
        m = R["plan"].match(line)
        if m:
            return self.on_plan(m, t)
        m = R["scale"].match(line)
        if m and self.last_seg:
            sc = float(m.group(1))
            seg = self.last_seg
            if seg.get("mv") is not None and sc > 0:
                seg["mv"].motion_s += seg["dur"] / sc - seg["dur"] * seg["scale"]
            seg["scale"] = 1 / sc if sc > 0 else 1
            if seg.get("t") is not None:
                self.motion_until = seg["t"] + seg["dur"] / max(sc, 0.05)
            return "plan"
        m = R["timing"].match(line)
        if m and self.last_seg:          # the retimed motion (topp, the real joint limits): how long it really runs
            seg, real_s = self.last_seg, float(m.group(2))
            if seg.get("mv") is not None:
                seg["mv"].motion_s += real_s - seg["dur"] * seg["scale"]
            seg["scale"] = real_s / seg["dur"] if seg["dur"] else 1.0
            if seg.get("t") is not None:
                self.motion_until = seg["t"] + real_s
            return "plan"
        m = R["robot_move"].match(line)
        if m:
            uci, name = m["uci"], m["name"]
            if self.mode == "loop" and self.move is not None and not self.move.done:
                mv = self.move
                mv.sub_planner = True
                mv.stage("leave", t, back=True)
                mv.stages[SIDX["leave"]]["st"] = "todo"
                mv.stages[SIDX["look"]]["st"] = "na"      # the open-loop planner does not look
                mv.cur = -1
            else:
                san = None if name.startswith("relocate") else name
                mv = self.open_move(t, uci=uci, san=san, by="planner")
                if self.moves_list is not None and self.next_ply is not None and self.mode == "slow" and self.next_ply < len(self.moves_list) \
                        and self.moves_list[self.next_ply] == uci:
                    mv.ply = self.next_ply
            self.state_hint = ("PLANNING", f"planning {name} ({uci})", t)
            self.ev(t, "move", f"{'open-loop planner: ' if mv.sub_planner else ''}robot move {name} ({uci})")
            return "move"
        m = R["home_first"].match(line)
        if m:
            if self.move is not None and not self.move.done:
                self.move.notes.append(f"the arm was {m.group(1)} deg from rest: home first")
            return "plan"
        m = R["fast_noplan"].match(line)
        if m:
            mv = self.move if (self.move and not self.move.done and self.move.uci == m["uci"]) else self.open_move(t, uci=m["uci"], by="fast mover")
            mv.notes.append("no fast plan inside the cap")
            self.ev(t, "bad", f"no fast plan for {m['uci']}")
            return "bad"

        # ---- grasp
        m = R["stall"].match(line)
        if m and self.move:
            self.move.mark("close", "done", f"jaw stalled at {m.group(1)}°, holding at {m.group(2)}°", t)
            return "good"
        m = R["grasp"].match(line)
        if m:
            mv = self.move
            ok = m["v"].startswith("holding")
            if mv:
                mv.mark("check", "done" if ok else "bad", f"jaw {m['jaw']}° (squeeze {m['sq']}°): {'holding' if ok else 'CLOSED ON NOTHING'}", t)
                mv.held = ok
                mv.result = "held" if ok else "missed"
            self.ev(t, "good" if ok else "bad", f"grasp: {'holding the piece' if ok else 'CLOSED ON NOTHING (miss)'}, jaw {m['jaw']}°")
            return "good" if ok else "bad"
        m = R["pick"].match(line)
        if m:
            mv = self.need_move(t)
            if mv:
                mv.stage("close", t, f"piece seen at ({m.group(1)}, {m.group(2)}) mm")
            self.state_hint = ("MOVING", "closing the jaw", t)
            return "look"
        m = R["jaw_closed"].match(line)
        if m:
            mv = self.need_move(t)
            if mv:
                mv.stage("check", t, f"jaw cmd {m.group(1)}°, reads {m.group(2)}°")
            return "plan"
        m = R["gcheck"].match(line)
        if m:
            mv = self.need_move(t)
            ok = m["v"] == "held"
            if mv:
                mv.mark("check", "done" if ok else "bad", ("held: " if ok else "MISSED: ") + m["rest"][:120], t)
                mv.held = ok
                mv.result = "held" if ok else "missed"
                if ok:
                    mv.stage("carry", t)
            self.ev(t, "good" if ok else "bad", f"grasp check: {'held' if ok else 'MISSED'}: {m['rest'][:150]}")
            return "good" if ok else "bad"
        m = R["carry"].match(line)
        if m:
            mv = self.need_move(t)
            if mv:
                mv.stage("carry", t, f"carry at {m.group(1)} mm")
            return "plan"
        if R["neigh"].match(line):
            mv = self.need_move(t)
            if mv:
                mv.stage("look", t, line.strip().split(":")[0])
            return "look"
        if R["place_or"].match(line):
            mv = self.need_move(t)
            if mv:
                mv.stage("place", t)
            return "plan"
        m = R["post"].match(line)
        if m:
            dx, dy = float(m.group(1)), float(m.group(2))
            mv = self.need_move(t)
            if mv:
                mv.err_mm = math.hypot(dx, dy)
                mv.stage("release", t, f"post look: {dx:+.1f}, {dy:+.1f} mm off the centre")
                mv.held = False
            return "look"
        m = R["looks"].match(line)
        if m:
            self.out_dir = Path(m.group(3))
            return "look"
        m = R["hop"].match(line)
        if m:
            mv = self.need_move(t)
            ok = m["res"] == "done"
            err = None
            if m["err"]:
                try:
                    dx, dy = (float(v) for v in m["err"].split(",")[:2])
                    err = math.hypot(dx, dy)
                except ValueError:
                    pass
            h = {"frm": m["frm"], "to": m["to"], "piece": m["pc"], "ok": ok, "s": float(m["s"]), "err_mm": rnd(err),
                 "why": (f"{m['stage']}: {m['why']}" if not ok else "")[:160]}
            if mv:
                mv.hops.append(h)
                if err is not None and m["to"] != "table":
                    mv.err_mm = err
                if ok:
                    mv.stage("release", t)
                    mv.held = False
                else:
                    mv.notes.append(f"loop stopped at {m['stage']}")
                    if mv.cur >= 0:              # where the loop gave up: that stage failed, the rest never happened
                        mv.stages[mv.cur].update(st="bad", t1=t, note=f"loop stopped: {m['why'][:140]}")
            self.ev(t, "good" if ok else "warn", f"hop {m['frm']} → {m['to']} ({m['pc']}): {'done' if ok else 'STOPPED at ' + m['stage']} in {m['s']} s"
                    + (f", {err:.1f} mm from the centre" if err is not None else ""))
            return "good" if ok else "warn"
        m = R["loop_stop"].match(line)
        if m:
            self.ev(t, "warn", f"loop stopped: {m.group(1)}")
            return "warn"
        m = R["handoff"].match(line)
        if m:
            mv = self.need_move(t)
            self.handoff = {"uci": m["uci"], "why": m["why"][:200], "since": rnd(t, 2)}
            if mv:
                mv.sub_planner = True
                mv.by = "planner" if not mv.hops or not any(h["ok"] for h in mv.hops) else "loop+planner"
            self.ev(t, "handoff", f"closed loop → open-loop planner for {m['uci']}: {m['why']}")
            return "warn"
        m = R["cams"].match(line)
        if m:
            ok = "matches" in m["res"]
            if self.move:
                self.move.mark("verify", "done" if ok else "bad", f"{m['cams']}: {m['res'][:120]}", t)
            self.ev(t, "good" if ok else "bad", f"overhead check: {m['res'][:160]}")
            return "good" if ok else "bad"

        # ---- move ends
        m = R["move_skip"].match(line)
        if m:
            self.row(t, None, {"slow": "planner", "fast": "fast mover"}.get(self.mode, "?"), "skipped", False, note=m["why"].strip(" ,:()"), uci=m["uci"])
            self.ev(t, "warn", line)
            return "warn"
        m = R["move"].match(line)
        if m:
            return self.on_move_line(m, t)
        m = R["ply"].match(line)
        if m:
            return self.on_ply(m, t)
        m = R["your_move"].match(line)
        if m:
            self.pause = {"text": f"Your move ({m['side']}): make {m['san']} ({m['uci']}) on the board. The camera is watching.",
                          "since": rnd(t, 2), "kind": "your_move"}
            self.ev(t, "pause", f"your move ({m['side']}): {m['san']} ({m['uci']})")
            return "pause"
        m = R["waiting"].match(line)
        if m:
            if self.pause:
                self.pause["sub"] = f"waiting {m.group(1)} s: {m.group(2)[:160]}"
            return "pause"
        m = R["pause"].match(line)
        if m:
            txt = m.group(1)
            self.pause = {"text": txt[:400], "since": rnd(t, 2), "kind": "enter"}
            if self.move is not None and "after ply" in txt and "does not read" in txt:
                self.move.mark("verify", "bad", "board off: " + txt[:120], t)
            if self.move is not None and "your move" in txt.lower():
                self.move = None
            self.ev(t, "pause", txt)
            return "pause"
        m = R["hot"].match(line)
        if m:
            self.temps = {"c": [int(float(x)) for x in m.group(1).split(",") if x.strip()], "at": rnd(t, 1), "src": "log"}
            self.cooling = True
            self.ev(t, "hot", line.strip())
            return "hot"
        m = R["cooling"].match(line)
        if m:
            if m.group(2).strip():
                self.temps = {"c": [int(float(x)) for x in m.group(2).split(",") if x.strip()], "at": rnd(t, 1), "src": "log"}
            self.cooling = True
            return "hot"
        m = R["cooled"].match(line)
        if m:
            self.cooling = False
            self.ev(t, "good", line.strip())
            return "good"
        m = R["stop"].match(line)
        if m:
            self.stop = {"text": m.group(1)[:400], "since": rnd(t, 2)}
            self.abandon(t, "stopped", m.group(1))
            self.ev(t, "stop", line)
            return "stop"
        m = R["stopped"].match(line)
        if m:
            self.stop = {"text": line[:400], "since": rnd(t, 2)}
            pm = re.match(r"STOPPED before (?:pushing )?ply (\d+)", line)
            if pm and self.moves_list is not None and self.start_fen:
                self.board_at(int(pm.group(1)))
                self.next_ply = int(pm.group(1))
            self.pause = None
            self.ev(t, "stop", line)
            return "stop"
        m = R["game"].match(line) or R["pnp"].match(line)
        if m:
            self.summary = line[:400]
            fm = R["final_fen"].search(line)
            if fm:
                self.board, self.board_src = Board(fm.group(1)), "the run's final position"
            if self.move and not self.move.done:
                self.move.finish(t)
            self.ended = self.ended or ("stopped" if self.stop else "done")
            self.pause = None
            self.ev(t, "run", line)
            return "good"
        if R["game_done"].match(line):
            self.ended = self.ended or ("stopped" if self.stop else "done")
            self.pause = None
            return "good"
        m = R["exit"].match(line)
        if m:
            rc = int(m.group(1))
            self.ended = "done" if rc == 0 and not self.stop else "stopped"
            self.pause = None
            if rc:
                self.ev(t, "stop", f"exited with code {rc}")
            return "good" if rc == 0 else "stop"
        m = R["exc"].match(line)
        if m and not line.startswith(" "):
            self.stop = {"text": line[:400], "since": rnd(t, 2)}
            self.abandon(t, "failed", line)
            self.ev(t, "stop", line)
            return "stop"
        m = R["rr_hdr"].search(line)
        if m:
            mv = self.need_move(t)
            if mv and not mv.piece:
                mv.piece = {v: k for k, v in PIECE_NAME.items()}.get(m.group(1), None)
            return "info"
        m = R["rr_sag"].match(line)
        if m:
            mv = self.need_move(t)
            if mv and not mv.uci:
                mv.uci = m.group(1) + m.group(2)
            return "info"
        return None

    def abandon(self, t, result, why):
        """The run stopped inside a move (STOP, an exception): the move ends there, with a row in the history."""
        mv = self.move
        if mv is None or mv.done:
            return
        mv.finish(t, ok=False)
        mv.result = result if mv.result != "missed" else "missed"
        if mv.uci or mv.ply is not None:
            self.row(t, mv, mv.by, mv.result, False, note=why[:200])

    def on_plan(self, m, t):
        name, ok = m["name"].strip(), m["ok"].startswith("OK")
        dur, pt = float(m["dur"]), float(m["pt"] or 0.0)
        mv = self.move if (self.move and not self.move.done) else None
        if not ok:
            self.ev(t, "bad", f"plan refused: {name} ({(m['why'] or '')[:150]})")
        stage, note = None, f"planned in {pt:.1f} s · {dur:.1f} s of motion"
        fast = re.match(rf"fast ({UCI})$", name)
        if self.mode == "loop" and not (mv and mv.sub_planner):
            if self.summary or self.ended:
                pass
            elif name == "leave home":
                mv = mv or self.open_move(t)
                stage = "leave"
            elif name.startswith("hover "):
                mv = mv or self.open_move(t)
                sq = name.split()[1]
                carrying = mv.held or mv.cur >= SIDX["close"]
                stage, note = ("carry", f"to {sq} · " + note) if carrying else ("hover", f"over {sq} · " + note)
            elif name == "go home":
                if mv is not None and mv.cur >= SIDX["check"]:
                    stage = "home"
            elif name == "jog":
                mv = mv or self.open_move(t)
        else:
            if fast:
                uci = fast.group(1)
                if mv is None or (mv.uci and mv.uci != uci):
                    mv = self.open_move(t, uci=uci, by="fast mover")
                mv.uci = mv.uci or uci
                if mv.piece is None:
                    mv.piece = self.piece_on(uci[:2])
                stage = "hover"
            elif name.startswith("move ") and re.match(UCI, name[5:]):
                stage = "hover"
            elif name in ("leave home", "fast transit"):
                if mv is None and self.mode == "fast" and name == "fast transit" and not (self.stop or self.summary):
                    mv = self.open_move(t, by="fast mover")
                if mv is not None:
                    stage = "leave" if mv.cur < SIDX["hover"] else "home"
            elif name in ("go home", "fast escape", "onto the parking pose", "rest"):
                if mv is not None:
                    stage = "leave" if mv.cur < SIDX["hover"] else "home"
        if mv is not None:
            mv.plan_s += pt
            mv.motion_s += dur
            if stage:
                mv.stage(stage, t, note)
        self.last_seg = {"name": name, "dur": dur, "pt": pt, "scale": 1.0, "t": t, "mv": mv}
        if t is not None:
            self.motion_until = t + dur
        self.state_hint = ("MOVING", f"{name}: planned in {pt:.1f} s", t)
        return "plan" if ok else "bad"

    def on_move_line(self, m, t):
        """MOVE uci (p): ... (rig_pnp: the slow planner; rig_pnp_fast: the fast mover)."""
        uci, rest = m["uci"], m["rest"]
        mv = self.move if (self.move and self.move.uci == uci) else None
        by = "fast mover" if self.mode == "fast" else "planner"
        tm = re.search(r" in ([\d.]+) s", rest)
        total = float(tm.group(1)) if tm else None
        pm = re.search(r"\(plan ([\d.]+) s, motion ([\d.]+) s\)", rest)
        tr = re.search(r"try (\d+)", rest)
        tries = int(tr.group(1)) if tr else None
        if rest.startswith("FAILED"):
            result, ok = "failed", False
        elif rest.startswith("done"):
            result, ok = ("done" if not rest.startswith("done, board off") else "board off"), not rest.startswith("done, board off")
        elif rest.startswith("missed"):
            result, ok = ("retry" if "retry" in rest else "missed"), False
        elif rest.startswith("aborted after"):
            result, ok = "done (after abort)", True
        else:
            result, ok = rest.split(" in ")[0].split(" (")[0][:60], False
        if mv:
            mv.result = result if result != "done" else (mv.result if mv.result == "held" else "done")
            mv.piece = mv.piece or m["pc"]
            mv.finish(t, ok)
        if ok:
            self.apply(uci)
        why = ""
        wm = re.search(r"\((.*)\)\s*$", rest) if not tm else None
        if wm:
            why = wm.group(1)
        note = why or (rest.split("; ", 1)[1] if "; " in rest else "")
        self.row(t, mv, by, result, ok, total=total, plan=float(pm.group(1)) if pm else None, motion=float(pm.group(2)) if pm else None,
                 note=note, uci=uci, tries=tries, piece=m["pc"])
        self.ev(t, "good" if ok else "bad", f"MOVE {uci} ({m['pc']}): {rest[:200]}")
        self.state_hint = ("LOOKING", "reading the board", t)
        return "good" if ok else "bad"

    def on_ply(self, m, t):
        ply, san, rest = int(m["ply"]), m["san"], m["rest"]
        uci = self.moves_list[ply] if self.moves_list is not None and ply < len(self.moves_list) else None
        mv = self.move if (self.move and not self.move.done) else None
        if mv and mv.ply is None:
            mv.ply = ply
        if mv:
            mv.san = san
        tm = re.search(r"\bin ([\d.]+) s", rest)
        total = float(tm.group(1)) if tm else None
        tr = re.search(r"\(tr(?:y|ies) (\d+)\)|tries (\d+)", rest)
        tries = int(next(g for g in tr.groups() if g)) if tr else None
        pushed, kind = False, "move"
        if re.match(r"(made by hand|confirmed by the person|seen on the board)", rest):
            self.row(t, None, "person", "by hand", True, total=None, note=rest[:120], san=san, ply=ply, uci=uci,
                     piece=self.piece_on(uci[:2]) if uci else None)
            pushed = True
            self.pause = None
            self.ev(t, "good", f"PLY {ply} {san}: {rest}")
        elif rest.startswith("the board does not read as expected"):
            self.ev(t, "warn", f"PLY {ply} {san}: {rest[:200]}")
            return "warn"
        elif rest.startswith("FAILED"):
            if mv:
                mv.finish(t, ok=False)
                mv.result = "failed"
            self.row(t, mv, mv.by if mv else "?", "failed", False, total=total, note=rest[:200], san=san, ply=ply, uci=uci, tries=tries)
            self.ev(t, "bad", f"PLY {ply} {san}: {rest[:200]}")
            kind = "bad"
        else:
            bym = re.match(r"(loop\+runner|loop\+hand|loop|runner|hand|DONE|OK|by hand)\b", rest)
            who = bym.group(1) if bym else "?"
            by = {"loop": "loop", "runner": "planner", "loop+runner": "loop+planner", "loop+hand": "loop+person", "hand": "person",
                  "DONE": "planner", "OK": "fast mover", "by hand": "person"}.get(who, who)
            pm = re.search(r"\(plan ([\d.]+), motion ([\d.]+)", rest)
            note = rest.split("; ", 1)[1] if "; " in rest else ""
            result = "done"
            if mv:
                if mv.result in ("held",):
                    result = "held"
                mv.by = by
                mv.finish(t)
                if self.mode == "loop" and mv.stages[SIDX["verify"]]["st"] == "todo" and by not in ("person", "loop+person"):
                    mv.stage("verify", t)
                if mv.result is None:
                    mv.result = "done"
            if by in ("person", "loop+person"):
                result = "by hand"
            off = "board OFF" in rest or "MISMATCH" in rest
            self.row(t, mv, by, "board off" if off else result, not off, total=total, plan=float(pm.group(1)) if pm else None,
                     motion=float(pm.group(2)) if pm else None, note=note, san=san, ply=ply, uci=uci, tries=tries)
            self.handoff = None
            pushed = True
            self.ev(t, "good" if not off else "warn", f"PLY {ply} {san}: {rest[:200]}")
            kind = "good"
        if pushed:
            self.next_ply = ply + 1
            if self.moves_list is not None and self.start_fen:
                self.board_at(ply + 1)
            elif uci:
                self.apply(uci)
            self.state_hint = ("LOOKING", "reading the board after the move", t)
        return kind

    # ---- the looks of the wrist loop (looks.jsonl), with their own times
    def on_look(self, rec):
        tag, t = str(rec.get("tag") or ""), rec.get("t")
        if not tag:
            return
        mv = self.need_move(t)
        if mv is None or mv.sub_planner:
            return
        for rx, st in LOOK_TAG:
            if rx.match(tag):
                note = None
                if st in ("look", "descend", "place") and rec.get("frame"):
                    note = tag_label(tag) + ("" if rec.get("board") else " · no board pose")
                if tag == "jaw_close":
                    note = f"jaw cmd {rec.get('deg_cmd')}°, reads {rec.get('deg_read')}°"
                if tag == "carry" and rec.get("z_mm") is not None:
                    note = f"carry at {rec.get('z_mm'):.0f} mm"
                mv.stage(st, t, note)
                break
        if rec.get("frame"):
            self.looks_t, self.look_tag = t or now(), tag

    # ---- what the hero says
    def hero(self, live, moving, phase, t_now):
        if not live:
            return {"state": "IDLE", "detail": "", "since": rnd(self.t_last, 1)}
        if self.pause:
            return {"state": "WAITING", "detail": self.pause["text"], "since": self.pause["since"]}
        if self.cooling:
            return {"state": "COOLING", "detail": "servos hot: parked until they cool", "since": rnd(self.state_hint[2], 1)}
        if self.stop and (self.move is None or self.move.done):
            return {"state": "STOPPED", "detail": self.stop["text"], "since": self.stop["since"]}
        mv = self.move
        what = ""
        if mv and mv.cur >= 0:
            what = STAGES[mv.cur][1].lower()
        if moving or t_now < self.motion_until:      # the recording's joints are streaming, or a planned motion has not had its time yet
            det = (f"{what}" if what else "moving") + (f" · phase {phase}" if phase else "")
            return {"state": "MOVING", "detail": det, "since": rnd(self.state_hint[2], 1)}
        if t_now - (self.looks_t or 0) < 2.5 and self.look_tag:
            return {"state": "LOOKING", "detail": "wrist camera: " + tag_label(self.look_tag), "since": rnd(self.looks_t, 1)}
        st, det, since = self.state_hint
        if mv and mv.done and self.mode == "loop" and mv.stages[SIDX["verify"]]["st"] == "live":
            return {"state": "LOOKING", "detail": "overhead camera: checking the board", "since": rnd(since, 1)}
        if st == "MOVING":      # the motion is over: the next thing is a plan or a look
            st, det = ("LOOKING", "wrist camera look") if self.mode == "loop" and not (mv and mv.sub_planner) else ("PLANNING", "planning the next segment")
        if st == "STARTING" and mv is not None:
            st, det = "PLANNING", "planning"
        return {"state": st, "detail": det, "since": rnd(since, 1)}


def tag_label(tag):
    for p, label in TAG_LABEL:
        if tag.startswith(p):
            return label + f" ({tag})"
    return tag


def classify(line):
    if line.startswith("PAUSE") or line.startswith("YOUR MOVE"):
        return "pause"
    if re.search(r"STOP|Traceback|Error|Abort|FAILED|MISSED|CLOSED ON NOTHING|MISMATCH", line):
        return "bad"
    if re.search(r"HOT|cooling", line):
        return "hot"
    if R["plan"].match(line):
        return "plan"
    return "info"


# ---------------------------------------------------------------------------------------------------------------- the PC
HZ = os.sysconf("SC_CLK_TCK")
BOOT = next(int(line.split()[1]) for line in open("/proc/stat") if line.startswith("btime"))


def procs():
    """{pid: {ppid, sid, name, start, cmd}} of this user's processes."""
    out, uid = {}, os.getuid()
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            if os.stat(f"/proc/{d}").st_uid != uid:
                continue
            st = Path(f"/proc/{d}/stat").read_text()
            f = st[st.rindex(")") + 2:].split()
            cmd = Path(f"/proc/{d}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
            out[int(d)] = {"ppid": int(f[1]), "sid": int(f[3]), "name": st[st.index("(") + 1:st.rindex(")")],
                           "start": BOOT + int(f[19]) / HZ, "cmd": cmd}
        except (OSError, ValueError, IndexError):
            continue
    return out


def arg(cmd, name):
    m = re.search(rf"(?:^|\s){re.escape(name)}(?:=|\s+)(\"[^\"]*\"|'[^']*'|\S+)", cmd)
    return m.group(1).strip("'\"") if m else None


def robot_procs(ps):
    me, out = os.getpid(), []
    for pid, p in ps.items():
        if pid == me or not p["name"].startswith("python"):
            continue
        m = SCRIPT_RE.search(p["cmd"])
        if not m:
            continue
        script = m.group(1) or m.group(2)
        mode, sub = MODES[script]
        cmd = p["cmd"]
        if script == "run":
            sc = re.search(r"run\.py\s+(\w+)", cmd)
            sub = f"runner: ik.sh {sc.group(1) if sc else ''}".strip()
        args = {"fen": arg(cmd, "--fen"), "moves": arg(cmd, "--moves"), "game": arg(cmd, "--game"), "from_ply": arg(cmd, "--from-ply"),
                "out": arg(cmd, "--out"), "square": arg(cmd, "--square"), "to": arg(cmd, "--to")}
        try:
            args["cwd"] = os.readlink(f"/proc/{pid}/cwd")
        except OSError:
            args["cwd"] = None
        if script in ("play_loop", "traced_play_loop") and re.search(r"play_loop\.py\s+dry\b", cmd):
            sub += " · dry"
        if script == "run_real" and re.search(r"run_real\.py\s+dry\b", cmd):
            sub += " · dry"
        out.append({"pid": pid, "script": script, "mode": mode, "sub": sub, "start": p["start"], "cmd": cmd, "sid": p["sid"], "args": args,
                    "dry": " dry " in f" {cmd} " or ("--execute" not in cmd and script not in ("play_loop", "traced_play_loop", "run_real"))})
    return sorted(out, key=lambda r: r["start"])


def proc_logs(rp, ps):
    """The log files a robot process writes: its own stdout/stderr if a file, else a file its pipeline writes (tee FILE / >> FILE)."""
    cands = set()
    for pid, p in ps.items():
        if p["sid"] != rp["sid"] and pid != rp["pid"]:
            continue
        for fd in (1, 2):
            try:
                tgt = os.readlink(f"/proc/{pid}/fd/{fd}")
            except OSError:
                continue
            if tgt.startswith("/") and not tgt.startswith(("/dev/", "/proc/")) and os.path.isfile(tgt):
                cands.add(tgt)
        if p["name"] == "tee":
            for a in p["cmd"].split()[1:]:
                if not a.startswith("-") and os.path.isfile(a):
                    cands.add(a)
    return sorted(cands, key=lambda f: os.path.getmtime(f) if os.path.exists(f) else 0, reverse=True)


def agent_child(rp, ps):
    """True when the robot program is a job of agent.py (the Robot tab): its log is the agent's status/log document."""
    p = rp["pid"]
    for _ in range(40):
        q = ps.get(p)
        if q is None or p <= 1:
            return False
        if "remote-panel/agent.py" in q["cmd"]:
            return True
        p = q["ppid"]
    return False


RUN_MARK = re.compile(r"^(recording to |robot move |PLY \d|MOVE [a-h][1-8]|PNP|GAME|selfplay:|moves \S+, \d+ plies|game \S+ .*plies; from ply"
                      r"|\s+hop [a-h][1-8]|\s+fast [a-h][1-8]|pieces \(mm|board frame: square)", re.M)
_is_run = {}


def is_run_log(path):
    try:
        st = os.stat(path)
    except OSError:
        return False
    key = (path, st.st_size if st.st_size < 65536 else 65536)
    if key not in _is_run:
        try:
            with open(path, "rb") as f:
                head = f.read(65536).decode(errors="replace")
        except OSError:
            return False
        _is_run[key] = bool(RUN_MARK.search(head))
    return _is_run[key]


def log_dirs():
    import glob
    out = []
    for p in LOG_DIRS:
        p = os.path.expanduser(str(p))
        out += glob.glob(p) if any(c in p for c in "*?[") else [p]
    return out


def newest_run_log(after=0.0):
    best = None
    for d in log_dirs():
        try:
            it = os.scandir(d)
        except OSError:
            continue
        with it:
            for e in it:
                if not e.name.endswith(".log") or not e.is_file():
                    continue
                mt = e.stat().st_mtime
                if mt >= after and (best is None or mt > best[0]) and is_run_log(e.path):
                    best = (mt, e.path)
    return best[1] if best else None


def lock_holder(ps, robots=()):
    try:
        st = os.stat(LOCK)
    except OSError:
        return {"held": False, "exists": False}
    key = f"{os.major(st.st_dev):02x}:{os.minor(st.st_dev):02x}:{st.st_ino}"
    try:
        lines = Path("/proc/locks").read_text().splitlines()
    except OSError:
        return {"held": None}
    for line in lines:
        f = line.split()      # "1: FLOCK  ADVISORY  WRITE 4242 00:3f:207 0 EOF" (a waiter: "1: -> FLOCK ...")
        if len(f) >= 6 and f[1] == "FLOCK" and f[5] == key:
            try:
                pid = int(f[4])
            except ValueError:
                continue
            if pid not in ps:      # flock(1) took it and exited: the descriptor lives on in the program it started
                for rp in robots:
                    try:
                        if any(os.readlink(f"/proc/{rp['pid']}/fd/{fd}") == str(LOCK) for fd in os.listdir(f"/proc/{rp['pid']}/fd")):
                            pid = rp["pid"]
                            break
                    except OSError:
                        continue
            p = ps.get(pid, {})
            return {"held": True, "pid": pid, "cmd": short_cmd(p.get("cmd", "(the process that took it has exited)")), "since": rnd(p.get("start"), 0)}
    return {"held": False, "exists": True}


def short_cmd(cmd, n=200):
    cmd = re.sub(r"\S*/(\.venv|chess-bot-ik-real)/bin/python3?\S*", "python", cmd)
    cmd = cmd.replace(str(HOME), "~")
    return cmd[:n]


class Tail:
    """New complete lines of a growing file; .reset is set when the file was replaced or truncated."""

    def __init__(self, path, from_end=False, max_first=4 << 20):
        self.path, self.pos, self.ino, self.buf, self.reset = path, 0, None, b"", False
        try:
            st = os.stat(path)
            self.ino = st.st_ino
            self.pos = st.st_size if from_end else max(0, st.st_size - max_first)
        except OSError:
            pass

    def read(self):
        self.reset = False
        try:
            st = os.stat(self.path)
        except OSError:
            return []
        if (self.ino is not None and st.st_ino != self.ino) or st.st_size < self.pos:
            self.pos, self.buf, self.reset = 0, b"", True
        self.ino = st.st_ino
        if st.st_size == self.pos:
            return []
        with open(self.path, "rb") as f:
            f.seek(self.pos)
            data = f.read(min(st.st_size - self.pos, 4 << 20))
        self.pos += len(data)
        parts = (self.buf + data).split(b"\n")
        self.buf = parts.pop()
        return [p.decode(errors="replace") for p in parts]


def last_joint_rows(path, nbytes=40000):
    """(latest row, latest row with temps, file mtime) of a runner joints.jsonl, from its last bytes."""
    try:
        st = os.stat(path)
        with open(path, "rb") as f:
            f.seek(max(0, st.st_size - nbytes))
            lines = f.read().split(b"\n")
    except OSError:
        return None, None, 0
    last = temp = None
    for raw in reversed(lines[1:] if len(lines) > 1 else lines):
        if not raw.strip():
            continue
        try:
            d = json.loads(raw)
        except ValueError:
            continue
        if last is None:
            last = d
        if d.get("temp"):
            temp = d
            break
    return last, temp, st.st_mtime


# ---------------------------------------------------------------------------------------------------------------- frames
FRAME_RE = re.compile(r"^loop_(\d+)_(.+?)(_ann)?\.jpg$")


def newest_frames(run):
    """{cam: (mtime, path, tag, label)} of the newest saved frames of this run."""
    out = {}
    if run.out_dir and Path(run.out_dir).is_dir():
        raw = ann = None
        try:
            with os.scandir(run.out_dir) as it:
                for e in it:
                    m = FRAME_RE.match(e.name)
                    if not m:
                        continue
                    mt = e.stat().st_mtime
                    if m.group(3):
                        if ann is None or mt > ann[0]:
                            ann = (mt, e.path, m.group(2))
                    elif raw is None or mt > raw[0]:
                        raw = (mt, e.path, m.group(2))
        except OSError:
            pass
        pick = ann if ann and (raw is None or ann[0] >= raw[0] - 4) else raw
        if pick:
            tag = re.sub(r"_f\d+$", "", pick[2])
            out["wrist"] = (pick[0], pick[1], tag, "wrist · " + tag_label(tag) + (" · annotated" if pick is ann else ""))
    if run.rec_dir and Path(run.rec_dir).is_dir():
        for d in (Path(run.rec_dir), Path(run.rec_dir) / "reads"):
            try:
                with os.scandir(d) as it:
                    for e in it:
                        if not e.name.endswith(".jpg"):
                            continue
                        n = e.name.lower()
                        cam = "wrist" if ("wrist" in n or n.startswith("loop_")) else "side" if ("side" in n or "diag" in n) else "overhead"
                        mt = e.stat().st_mtime
                        if cam not in out or mt > out[cam][0]:
                            if n.startswith("verify_"):
                                vm = re.match(r"verify_\d+_(\w+?)_", n)
                                label = f"{cam} · board check after {vm.group(1) if vm else 'the move'}"
                            elif n.startswith("read_"):
                                label = f"{cam} · board read {n[5:-4]}"
                            else:
                                label = f"{cam} · {e.name}"
                            out[cam] = (mt, e.path, n[:-4], label)
            except OSError:
                continue
    return out


def thumb(path):
    import cv2
    cv2.setNumThreads(1)
    img = cv2.imread(str(path), cv2.IMREAD_REDUCED_COLOR_2)
    if img is None:
        return None
    h, w = img.shape[:2]
    if w > THUMB_W:
        img = cv2.resize(img, (THUMB_W, round(h * THUMB_W / w)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, THUMB_Q])
    return (buf.tobytes(), img.shape[1], img.shape[0]) if ok else None


# ---------------------------------------------------------------------------------------------------------------- board state
def fs_safe(x, in_list=False):
    """A JSON value Firestore stores as is: no arrays directly inside arrays (those become JSON text), no NaN / infinity."""
    if isinstance(x, dict):
        return {str(k) or "_": fs_safe(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return json.dumps(x, default=str) if in_list else [fs_safe(v, True) for v in x]
    if isinstance(x, float) and not math.isfinite(x):
        return None
    return x if x is None or isinstance(x, (bool, int, float, str)) else str(x)


def read_letters(m):
    """{square: letter} of a {square: {"letter": ...}} map (the service's fused / per-camera reads)."""
    return {sq: v.get("letter") for sq, v in m.items() if isinstance(v, dict)} if isinstance(m, dict) else {}


class Evaluator:
    """sf_eval.py as a child process (nice -n 15): ask(fen) sends one search, a reader thread keeps the newest answer."""

    def __init__(self):
        self.proc, self.busy, self.result, self.engine, self.err = None, None, None, None, None
        self.n, self.t_start, self.fails = 0, 0.0, 0

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        import subprocess
        if self.running():
            return True
        if self.fails and now() - self.t_start < min(300, 15 * 2 ** self.fails):     # it died: wait before the next try
            return False
        self.t_start, self.busy, self.engine = now(), None, None
        try:
            self.proc = subprocess.Popen(["nice", "-n", "15", str(SF_PY), str(SF_HELPER)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         text=True, bufsize=1, close_fds=True)
        except OSError as e:
            self.proc, self.err = None, f"cannot start {SF_HELPER.name}: {e!r}"
            self.fails += 1
            return False
        threading.Thread(target=self.read, args=(self.proc,), name="stockfish-reader", daemon=True).start()
        print(f"observe: stockfish helper started (pid {self.proc.pid})", flush=True)
        return True

    def read(self, proc):
        for line in proc.stdout:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get("ready"):
                self.engine, self.err, self.fails = f"{d.get('engine')} at Elo {d.get('elo')}", None, 0
            else:
                self.result, self.busy = d, None
        if proc is self.proc:                       # it ended by itself (the engine died?)
            self.busy = None
            if proc.poll() not in (None, 0) or self.engine is None:
                self.fails += 1
                self.err = f"the Stockfish helper stopped (exit {proc.poll()})"

    def ask(self, fen):
        if not self.running() or self.busy:
            return False
        try:
            self.n += 1
            self.busy = fen
            self.proc.stdin.write(json.dumps({"id": self.n, "fen": fen}) + "\n")
            self.proc.stdin.flush()
            return True
        except OSError:
            self.busy = None
            return False

    def stop(self):
        p, self.proc, self.busy = self.proc, None, None
        if p is None:
            return
        try:
            p.stdin.close()                         # EOF: the helper quits its engine
            p.wait(timeout=5)
        except Exception:  # noqa: BLE001
            p.kill()
        print("observe: stockfish helper stopped", flush=True)


# ---------------------------------------------------------------------------------------------------------------- live cameras
def flock_held(path):
    """True when some process holds a flock on PATH (from /proc/locks: nothing is opened or taken)."""
    try:
        st = os.stat(path)
        key = f"{os.major(st.st_dev):02x}:{os.minor(st.st_dev):02x}:{st.st_ino}"
        return any(len(f) >= 6 and f[1] == "FLOCK" and f[5] == key for f in (ln.split() for ln in Path("/proc/locks").read_text().splitlines()))
    except OSError:
        return False


def device_id(path):
    """What device a /dev/v4l/by-id path names now: (node, its device number, when the node appeared); None when unplugged."""
    try:
        real = os.path.realpath(path)
        st = os.stat(real)
        return (real, st.st_rdev, round(st.st_ctime, 3))
    except OSError:
        return None


def mtime(path):
    try:
        return os.stat(path).st_mtime
    except OSError:
        return 0.0


def read_live(cam):
    """(meta, jpeg bytes) of LIVE_DIR/<cam>.json + <cam>.jpg (written by cameras.py during a run, by IdleGrabber when idle)."""
    try:
        meta = json.loads((LIVE_DIR / f"{cam}.json").read_text())
        return meta, (LIVE_DIR / meta.get("thumb", f"{cam}.jpg")).read_bytes()
    except (OSError, ValueError):
        return None, None


def small_grey(jpeg):
    import cv2
    import numpy as np
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_8)
    return None if img is None else img.astype(np.int16)


def looks_changed(a, b):
    """Two small greyscale frames differ by more than sensor noise (something moved or the light changed)."""
    if a is None or b is None or a.shape != b.shape:
        return True
    import numpy as np
    d = np.abs(a - b)
    return float(d.mean()) > 2.0 or float((d > 18).mean()) > 0.004


class IdleGrabber(threading.Thread):
    """Live frames while no robot program has the cameras: every IDLE_CYCLE_S, if someone watches the Observe tab (or LIVE_REQUEST was
    touched in the last minute) and neither the arm lock nor a robot process is up, take the camera lock EXCLUSIVELY without waiting
    (cameras.py holds it SHARED for as long as a program has a camera open), open every camera at once, let a few frames settle,
    read one, close, let go of the lock (held ~1 s), then write the same files cameras.py writes (cameras.write_live: undistorted
    full frame, 640 px tile, JSON) with the rig's own colour controls and correction. A program that starts meanwhile touches
    CAM_WANT and the grab lets go at once. A camera that fails or hangs (a wedged USB camera can block for minutes in the kernel)
    is left alone for a while (backoff), and the lock is let go regardless."""

    def __init__(self, obs):
        super().__init__(name="idle-grabber", daemon=True)
        self.obs = obs
        self.cams, self.colour, self.und, self.rig = {}, {}, {}, None
        self.health = {}            # cam -> {"fails", "until", "err", "ok_t"}
        self.stuck = {}             # cam -> a grab thread that has not come back
        self.status = "off"         # off / waiting / run / busy / grabbing / unavailable: ...
        self.n_grabs, self.warned = 0, set()

    def note(self, key, msg):
        if key not in self.warned:
            self.warned.add(key)
            print(f"observe: idle grabber: {msg}", flush=True)

    def setup(self):
        """The rig's camera paths, colour settings and undistortion from the runner's own code (ik_chess/real) and config."""
        if self.rig is not None:
            return True
        try:
            sys.path.insert(0, str(REPO / "ik_chess"))
            import real.cameras as rig_cams
            from real.config import Config
            from real.white_balance import apply_controls, correct
            cfg = Config.load(CAM_CONFIG)
            for name in LIVE_CAMS:
                src = getattr(cfg, f"cam_{name}", None)
                if src:
                    self.cams[name] = src
            cp = Path(cfg.board_model).parent / "camera_color.json"
            cp = cp if cp.is_absolute() else REPO / cp
            self.colour = json.loads(cp.read_text()) if cp.exists() else {}
            idir = Path(cfg.intrinsics_dir)
            idir = idir if idir.is_absolute() else REPO / idir
            for name in self.cams:
                p = idir / f"camera_intrinsics_{name}.json"
                if p.exists():
                    self.und[name] = rig_cams.Undistort(p)
            self.rig = (rig_cams, apply_controls, correct, tuple(cfg.cam_size))
            print(f"observe: idle grabber ready: cameras {sorted(self.cams)}, colour {sorted(self.colour)}, undistort {sorted(self.und)}", flush=True)
            return True
        except Exception as e:  # noqa: BLE001
            self.status = f"unavailable: {e!r}"[:160]
            self.note("setup", f"cannot load the rig's camera code from {REPO}: {e!r}")
            return False

    def wanted(self, t):
        return self.obs.watched(t) or t - mtime(LIVE_REQUEST) < 60

    def run(self):
        nxt = 0.0
        while True:
            time.sleep(0.25)
            try:
                t = now()
                if not self.wanted(t):
                    self.status = "off"
                    continue
                if any(not p["dry"] for p in self.obs.live) or flock_held(LOCK):
                    self.status = "run"          # a robot program (or a Robot-tab snapshot) has or is about to take the cameras
                    # (a dry run that opens cameras holds the camera lock: the grab below sees "busy")
                    nxt = t + 2.0                 # and after it: a pause before the first grab
                    continue
                if t < nxt:
                    continue
                if not self.setup():
                    nxt = t + 300
                    continue
                self.cycle()
                nxt = max(t + IDLE_CYCLE_S, now() + 1.0)      # a grab every ~3 s, the lock free at least 1 s in between
            except Exception as e:  # noqa: BLE001
                self.note(f"loop {type(e).__name__}", f"{e!r}")
                time.sleep(5)

    def cycle(self):
        import fcntl
        t = now()
        for c in self.cams:                         # re-plugged (a new device behind the by-id path): try it again at once
            dev = device_id(self.cams[c])
            h = self.health.setdefault(c, {"fails": 0, "until": 0, "err": None, "ok_t": None})
            if dev != h.get("dev", "?"):
                h.update(dev=dev, fails=0, until=0, err=None if dev else "unplugged (its /dev/v4l/by-id path is missing)")
        todo = [c for c in self.cams if self.health[c].get("dev") and self.health[c].get("until", 0) <= t
                and not (c in self.stuck and self.stuck[c].is_alive())]
        if not todo:
            self.status = "waiting"
            return
        fd = os.open(CAM_LOCK, os.O_RDWR | os.O_CREAT, 0o666)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(fd)
            self.status = "busy"                  # a program has a camera open (it holds the lock SHARED)
            return
        self.status = "grabbing"
        results, abort, ths = {}, threading.Event(), {}
        try:
            want0 = mtime(CAM_WANT)
            for c in todo:
                ths[c] = threading.Thread(target=self.grab, args=(c, abort, results), name=f"grab-{c}", daemon=True)
                ths[c].start()
            t_end = time.monotonic() + GRAB_MAX_S
            while any(th.is_alive() for th in ths.values()) and time.monotonic() < t_end:
                if mtime(CAM_WANT) != want0 or flock_held(LOCK):
                    abort.set()                    # a robot program wants the cameras: let go now
                    t_end = min(t_end, time.monotonic() + 1.0)
                time.sleep(0.02)
            abort.set()
            t_end = time.monotonic() + 0.8         # a grab between frames finishes its release
            while any(th.is_alive() for th in ths.values()) and time.monotonic() < t_end:
                time.sleep(0.02)
        finally:
            os.close(fd)                           # lets go of the lock even when a camera hangs
        for c, th in ths.items():
            if th.is_alive():
                self.stuck[c] = th
                self.fail(c, "the camera did not answer (hung in the driver)")
        self.status = "idle"
        rig_cams, _, correct, _ = self.rig
        for c, (bgr, tc) in results.items():
            try:
                if c in self.colour:
                    bgr = correct(bgr, c, self.colour)
                rig_cams.write_live(c, bgr, tc, self.und.get(c), src="idle")
                self.health[c].update(fails=0, until=0, err=None, ok_t=tc)
                self.n_grabs += 1
            except Exception as e:  # noqa: BLE001
                self.note(f"write {c}", f"live files of {c} not written: {e!r}")

    def grab(self, c, abort, results):
        import cv2
        cap = None
        try:
            _, apply_controls, _, size = self.rig
            cap = cv2.VideoCapture(os.path.realpath(self.cams[c]), cv2.CAP_V4L2)
            if not cap.isOpened():
                raise RuntimeError("cannot open")
            cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, 1000)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # what CvCamera sets
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
            cap.set(cv2.CAP_PROP_FPS, 30)
            if c in self.colour:
                apply_controls(cap, c, self.colour)
            for _ in range(GRAB_SETTLE):           # the first frames after the controls are still dark
                if abort.is_set():
                    return
                if not cap.grab():
                    raise RuntimeError("no frame")
            if abort.is_set():
                return
            ok, bgr = cap.read()
            if not ok:
                raise RuntimeError("no frame")
            results[c] = (bgr, time.time())
        except Exception as e:  # noqa: BLE001
            self.fail(c, str(e) or repr(e))
        finally:
            if cap is not None:
                cap.release()

    def fail(self, c, err):
        h = self.health.setdefault(c, {"fails": 0, "until": 0, "err": None, "ok_t": None})
        h["fails"] += 1
        h["err"] = err[:120]
        h["until"] = now() + (6, 30, 60, 120)[min(h["fails"], 4) - 1]   # 6 s, 30 s, 1 min, then every 2 min (a re-plug: at once)
        self.note(f"fail {c} {h['fails'] if h['fails'] < 3 else 'many'}", f"{c}: {err} (next try in {round(h['until'] - now())} s)")

    def doc(self):
        t = now()
        st = {"grabbing": "idle", "waiting": "idle"}.get(self.status, self.status)     # steady: a change is worth a write
        return {"status": st, "grabs": self.n_grabs,
                "cams": {c: {"err": h.get("err"), "retry": rnd(h["until"], 0) if h.get("until", 0) > t else None} for c, h in self.health.items() if h.get("err") and (h["fails"] >= 2 or not h.get("dev"))}}       # one miss (a cold C920 is slow to start) is not news


# ---------------------------------------------------------------------------------------------------------------- the publisher
class Observer:
    def __init__(self, db=None):
        self.db = db
        self.run = None            # Run
        self.src = None            # ("file", path) / ("agent", job id)
        self.tail = self.looks = None
        self.live = []             # robot processes
        self.ps = {}
        self.lock = {}
        self.joint = None
        self.moving = False
        self.phase = None
        self.temps = None
        self.last_write, self.last_key = {}, {}
        self.frame_sent, self.frame_t, self.frame_any = {}, {}, 0.0
        self.viewers, self.watch, self.t_watch = {}, None, 0.0    # observe_watch/{uid}: who has the Observe tab open
        self.live_sent, self.live_t, self.live_key, self.live_tile_t = {}, 0.0, None, {}
        self.grabber = None
        self.board_n, self.board_t, self.board_key = None, 0.0, None
        self.controls, self.ctl_watch = {}, None      # observe/controls (the page's toggles)
        self.evaler, self.eval_asked, self.eval_key, self.eval_t = Evaluator(), None, None, 0.0
        self.fen_cache = (None, None)
        self.tv, self.tr_pick, self.tr_t, self.tr_ver, self.tr_live, self.tr_sent = None, 0.0, 0.0, None, None, False   # observe/trace
        self.agent_lines, self.agent_job, self.agent_t = [], None, 0.0
        self.t_ps = self.t_frames = 0.0
        self.since = now()
        STATE_DIR.mkdir(parents=True, exist_ok=True)
        self.budget_file = STATE_DIR / "writes.json"
        try:
            b = json.loads(self.budget_file.read_text())
        except (OSError, ValueError):
            b = {}
        self.day = time.strftime("%Y-%m-%d")
        self.writes = b.get("n", 0) if b.get("day") == self.day else 0

    # ---- choosing the run
    def pick_source(self):
        """The log of the live robot program (or the newest run log when none is live)."""
        if self.live:
            rp = self.live[-1]
            if agent_child(rp, self.ps):
                return ("agent", rp), rp
            logs = proc_logs(rp, self.ps)
            path = logs[0] if logs else newest_run_log(after=rp["start"] - 5)
            return (("file", path), rp) if path else (("none", rp["pid"]), rp)
        path = newest_run_log()
        if self.src and self.src[0] == "file" and os.path.exists(self.src[1]) and self.src[1] != path:
            # the run that just ended stays on show (its log may be outside LOG_DIRS) until a newer run log appears
            try:
                if path is None or os.path.getmtime(path) <= os.path.getmtime(self.src[1]) + 1:
                    return self.src, None
            except OSError:
                pass
        return (("file", path), None) if path else (None, None)

    def switch(self, src, rp):
        self.src = src
        self.tail = self.looks = None
        self.agent_lines = []
        name = None
        if src and src[0] == "file":
            name = Path(src[1]).stem
            if not src[1].endswith(".log") and rp and rp["args"].get("out"):    # e.g. a Claude task's output file: the run's --out names it
                name = Path(rp["args"]["out"]).name
        elif src and src[0] == "agent":
            name = "robot-tab job"
        elif rp:
            name = f"{rp['script']} (pid {rp['pid']})"
        mode, sub = (rp["mode"], rp["sub"]) if rp else (None, "")
        if src and src[0] == "file" and mode is None and str(src[1]).startswith(str(YUAN / "out")):
            mode = "loop"
        self.run = Run(name or "?", mode, sub, (rp or {}).get("args"), src[1] if src and src[0] == "file" else None)
        if rp:
            self.run.t_first = rp["start"]
            a = rp["args"]
            if a.get("out"):
                self.run.out_dir = Path(a["out"])
            if a.get("square") and a.get("to") and rp["script"] == "run_real":
                self.run.moves_list, self.run.next_ply = [a["square"] + a["to"]], 0
        if src and src[0] == "file":
            p = Path(src[1])
            if self.run.out_dir is None and p.parent == YUAN / "out":
                self.run.out_dir = p.with_suffix("")
            self.tail = Tail(src[1])
            lines = self.tail.read()
            for ln in lines:
                self.run.feed(ln, None)
            mt = os.path.getmtime(src[1]) if os.path.exists(src[1]) else None
            self.run.t_last = mt
            mv = self.run.move
            for x in (self.run.pause, self.run.stop):     # caught up on a live run: a pause or stop line is at the latest the log's last write
                if x is not None and x.get("since") is None and rp is not None:
                    x["since"] = rnd(mt, 2)
            if rp is not None and mv is not None and mv.cur >= 0 and mv.stages[mv.cur]["t0"] is None:
                mv.stages[mv.cur]["t0"] = rnd(mt, 2)     # caught up on a live run: the stage began at the latest by the last line
                mv.t0 = mv.t0 or rnd(mt, 2)
            if rp is None:
                self.run.t_first = self.run.t_first or self.first_time(p)
            self.fallback_board()
        for k in ("history", "log", "current"):
            self.last_key.pop(k, None)

    def first_time(self, p):
        """When an old run started: its recording dir's name (YYYYmmdd_HHMMSS), else the log's ctime."""
        r = self.run
        if r.rec_dir:
            m = re.search(r"(\d{8}_\d{6})", str(r.rec_dir))
            if m:
                try:
                    return time.mktime(time.strptime(m.group(1), "%Y%m%d_%H%M%S"))
                except ValueError:
                    pass
        try:
            return os.stat(p).st_ctime
        except OSError:
            return None

    def fallback_board(self):
        """No position from the log yet: the run's own JSON (play_loop.json, rig_pnp*.json, play_game.json)."""
        r = self.run
        if r.board is not None:
            return
        for d, names in ((r.out_dir, ("play_loop.json",)), (r.rec_dir, ("rig_pnp.json", "rig_pnp_fast.json", "play_game.json", "selfplay.json"))):
            if not d:
                continue
            for n in names:
                try:
                    j = json.loads((Path(d) / n).read_text())
                except (OSError, ValueError):
                    continue
                if j.get("fen"):
                    r.board, r.board_src = Board(j["fen"]), f"{n}"
                    return

    # ---- one tick
    def tick(self):
        t = now()
        if t - self.t_ps >= 2.0 or not self.ps:
            self.ps = procs()
            self.live = robot_procs(self.ps)
            self.lock = lock_holder(self.ps, self.live)
            self.t_ps = t
            src, rp = self.pick_source()
            key = (src[0], src[1] if src[0] != "agent" else src[1]["pid"]) if src else None
            cur = (self.src[0], self.src[1] if self.src[0] != "agent" else self.src[1]["pid"]) if self.src else None
            if key != cur or self.run is None:
                self.switch(src, rp)
            elif rp and self.run and self.run.mode is None:
                self.run.mode, self.run.sub = rp["mode"], rp["sub"]
        r = self.run
        if r is None:
            return
        # new lines
        if self.tail is not None:
            lines = self.tail.read()
            if self.tail.reset:
                self.switch(self.src, self.live[-1] if self.live else None)
                r = self.run
            else:
                for ln in lines:
                    r.feed(ln, t)
        elif self.src and self.src[0] == "agent" and self.db is not None and t - self.agent_t > 3.0:
            self.agent_t = t
            self.read_agent_log(t)
        live = bool(self.live)
        # the wrist loop's looks
        if live and r.out_dir and (r.mode == "loop"):
            lp = Path(r.out_dir) / "looks.jsonl"
            if self.looks is None and lp.exists():
                self.looks = Tail(str(lp), from_end=True)
            if self.looks is not None:
                for ln in self.looks.read():
                    try:
                        r.on_look(json.loads(ln))
                    except ValueError:
                        pass
        # the runner's recording: motion and temperatures
        self.moving, self.phase = False, None
        if r.rec_dir:
            last, temp, mt = last_joint_rows(Path(r.rec_dir) / "joints.jsonl")
            if last:
                fresh = live and t - mt < 1.2
                self.moving = fresh
                self.phase = last.get("phase") if fresh else None
                if fresh and r.move and not r.move.done and (r.mode in ("slow", "fast") or r.move.sub_planner) and self.phase in PHASE_STAGE:
                    st = PHASE_STAGE[self.phase]
                    if st == "check" and r.move.stages[SIDX["check"]]["st"] in ("done", "bad"):
                        st = "carry"
                    r.move.stage(st, t, f"phase {self.phase}")
                elif fresh and r.move and not r.move.done and self.phase == "transit" and (r.mode in ("slow", "fast") or r.move.sub_planner):
                    r.move.stage("leave" if r.move.cur < SIDX["hover"] else "home", t)
            if temp:
                self.temps = {"c": temp["temp"], "at": rnd(mt, 1), "src": "joints.jsonl"}
        if self.temps is None or (r.temps and (r.temps.get("at") or 0) > (self.temps.get("at") or 0)):
            self.temps = r.temps or self.temps
        return t

    def read_agent_log(self, t):
        try:
            d = self.db.document("status/log").get().to_dict() or {}
        except Exception as e:  # noqa: BLE001
            print(f"observe: status/log: {e!r}", flush=True)
            return
        if d.get("job") != self.agent_job:
            self.agent_job, self.agent_lines = d.get("job"), []
            self.run.name = d.get("job") or "robot-tab job"
        new = d.get("lines") or []
        prev = self.agent_lines
        k = 0
        for n in range(min(len(prev), len(new)), 0, -1):
            if new[:n] == prev[-n:]:
                k = n
                break
        for ln in new[k:]:
            self.run.feed(ln, t if prev else None)
        self.agent_lines = new

    # ---- the documents
    def docs(self, t):
        r, live = self.run, bool(self.live)
        rp = self.live[-1] if live else None
        mode = r.mode if r else None
        hero = r.hero(live, self.moving, self.phase, t) if r else {"state": "IDLE", "detail": "", "since": None}
        if live and r and r.ended and hero["state"] not in ("WAITING", "STOPPED"):
            hero = {"state": "STOPPED" if r.ended == "stopped" else "FINISHING", "detail": r.summary or (r.stop or {}).get("text", ""), "since": rnd(r.t_last, 1)}
        stats = None
        if r:
            arm = [x for x in r.rows if x["by"] != "person"]
            errs = [x["err_mm"] for x in r.rows if x.get("err_mm") is not None]
            stats = {"moves": len(arm), "ok": sum(1 for x in arm if x["ok"]), "missed": sum(1 for x in arm if x["result"] in ("missed", "retry")),
                     "failed": sum(1 for x in arm if x["result"] in ("failed", "board off")), "person": len(r.rows) - len(arm),
                     "err_mm": rnd(sum(errs) / len(errs)) if errs else None,
                     "by": {b: sum(1 for x in r.rows if x["by"] == b) for b in {x["by"] for x in r.rows}},
                     "planned": len(r.moves_list) - r.from_ply if r.moves_list else None}
        outcome = None
        if r:
            outcome = {"kind": "running" if live else (r.ended or ("stopped" if r.stop else "ended")),
                       "text": (r.summary or (r.stop or {}).get("text") or "")[:300]}
        cur = {
            "v": 1, "pc_now": rnd(t, 2), "live": live,
            "pub": {"host": socket.gethostname(), "since": rnd(self.since, 0), "writes_today": self.writes, "saver": self.saver()},
            "hero": hero,
            "mode": {"key": mode, "label": MODE_LABEL.get(mode, "Unknown planner" if live else ""), "sub": r.sub if r else "",
                     "dry": (rp["dry"] if rp else (r.real is not True if r and r.n_lines else False)),
                     "handoff": r.handoff if r and r.handoff and r.move and not r.move.done else None, "phase": self.phase},
            "run": None if r is None else {
                "name": r.name, "log": short_cmd(str(r.log_path or "")), "title": r.title[:160], "started": rnd(r.t_first, 0), "last_line": rnd(r.t_last, 1),
                "rec_dir": short_cmd(str(r.rec_dir or "")), "out_dir": short_cmd(str(r.out_dir or "")), "outcome": outcome,
                "pid": rp["pid"] if rp else None, "script": rp["script"] if rp else None, "cmd": short_cmd(rp["cmd"], 300) if rp else "",
                "source": "Robot tab (status/log)" if self.src and self.src[0] == "agent" else ("log file" if r.log_path else "process only")},
            "move": move_doc(r.move, live) if r and r.move else None,
            "next": ({"ply": r.next_ply, "uci": r.cur_ply_uci()[1]} if live and r and r.move and r.move.done and r.cur_ply_uci()[1] else None),
            "pause": r.pause if r and live else None,
            "board": None if r is None or r.board is None else {"fen": r.board.fen(), "last": r.last_uci, "src": r.board_src,
                                                                 "cur": r.move.uci if r.move and not r.move.done else None},
            "temps": self.temps,
            "lock": self.lock,
            "procs": [{"pid": p["pid"], "script": p["script"], "mode": p["mode"], "started": rnd(p["start"], 0), "cmd": short_cmd(p["cmd"], 240)} for p in self.live],
            "stats": stats,
        }
        hist = {"run": r.name if r else None, "moves": r.rows[-60:] if r else [], "events": list(r.events)[-40:] if r else []}
        log = {"run": r.name if r else None, "lines": list(r.tail)[-80:] if r else []}
        return cur, hist, log

    def saver(self):
        return "hard" if self.writes >= HARD else "soft" if self.writes >= SOFT else ""

    def count(self, n=1):
        day = time.strftime("%Y-%m-%d")
        if day != self.day:
            self.day, self.writes = day, 0
        self.writes += n
        if self.writes % 20 == 0:
            try:
                self.budget_file.write_text(json.dumps({"day": self.day, "n": self.writes}))
            except OSError:
                pass

    VOLATILE = ("pc_now", "pub")     # sent with every write of observe/current, but no reason for one

    def put(self, name, data, t, force=False):
        """Write observe/NAME if it changed and its interval has passed (or a heartbeat is due)."""
        mult = {"": 1, "soft": 4, "hard": 30}[self.saver()]
        if self.saver() == "hard" and name != "current":
            return False
        key = json.dumps({k: v for k, v in data.items() if k not in self.VOLATILE}, sort_keys=True, default=str)
        last = self.last_write.get(name, 0)
        changed = key != self.last_key.get(name)
        due = t - last >= MIN_S.get(name, 2.0) * mult
        beat = name == "current" and t - last >= HEARTBEAT_S * (1 if mult < 30 else 4)
        if not ((changed and due) or beat or force):
            return False
        if self.db is not None:
            from firebase_admin import firestore
            self.db.document(f"observe/{name}").set({**data, "at": firestore.SERVER_TIMESTAMP})
        self.last_key[name], self.last_write[name] = key, t
        self.count()
        if os.environ.get("OBSERVE_DEBUG"):
            print(f"write {name}", flush=True)
        return True

    # ---- live cameras
    def watched(self, t):
        return any(on and t - at < WATCH_S for on, at in list(self.viewers.values()))

    def on_watch(self, docs, changes, read_time):
        v = {}
        for d in docs:
            x = d.to_dict() or {}
            at = x.get("at")
            v[d.id] = (bool(x.get("on")), at.timestamp() if hasattr(at, "timestamp") else 0.0)
        self.viewers = v

    def on_controls(self, docs, changes, read_time):
        self.controls = (docs[0].to_dict() or {}) if docs and docs[0].exists else {}

    def ensure_watch(self, t):
        """The listeners on observe_watch (the page's heartbeats) and observe/controls (its toggles); restarted if a stream closed."""
        if self.db is None or t - self.t_watch < 60:
            return
        self.t_watch = t
        for attr, name, make in (("watch", "observe_watch", lambda: self.db.collection("observe_watch").on_snapshot(self.on_watch)),
                                 ("ctl_watch", "observe/controls", lambda: self.db.document("observe/controls").on_snapshot(self.on_controls))):
            w = getattr(self, attr)
            if w is not None and not getattr(w, "_closed", False):
                continue
            try:
                if w is not None:
                    print(f"observe: the {name} listener closed: restarting it", flush=True)
                setattr(self, attr, make())
            except Exception as e:  # noqa: BLE001
                print(f"observe: {name} listener: {e!r}", flush=True)

    def tracked_fen(self):
        """The board-state service's tracked FEN (state.json), re-read only when the file changed."""
        mt = mtime(BOARD_STATE)
        if mt != self.fen_cache[0]:
            try:
                d = json.loads(BOARD_STATE.read_text())
                self.fen_cache = (mt, (d.get("fen"), d.get("t")) if isinstance(d, dict) else (None, None))
            except (OSError, ValueError):
                return self.fen_cache[1] or (None, None)
        return self.fen_cache[1] or (None, None)

    def stockfish(self, t):
        """observe/eval: Stockfish on the tracked position while the page's toggle is on (one engine process from on to off). A search
        only for a FEN not searched yet (so once when the toggle turns on, then at each change), and only while someone watches."""
        ev = self.evaler
        on = self.controls.get("stockfish_eval") is True
        if not on:
            if ev.proc is not None:
                ev.stop()
            self.eval_asked = None
            doc = {"on": False}
        else:
            ev.start()
            fen, fen_t = self.tracked_fen()
            if fen and fen != self.eval_asked and self.watched(t) and ev.engine and ev.ask(fen):
                self.eval_asked, self.eval_fen_t = fen, fen_t
            r = ev.result if ev.result and ev.result.get("fen") == self.eval_asked else None
            state = "error" if ev.err and not ev.running() else "starting" if not ev.engine else "thinking" if ev.busy else "ready"
            doc = {"on": True, "state": state, "engine": ev.engine, "err": ev.err, "result": r, "asked": self.eval_asked,
                   "fen_t": getattr(self, "eval_fen_t", None)}
        if self.db is None or not self.watched(t) or self.saver() == "hard":
            return
        key = json.dumps(doc, sort_keys=True, default=str)
        if key == self.eval_key or t - self.eval_t < 1.0:
            return
        from firebase_admin import firestore
        self.db.document("observe/eval").set({**fs_safe(doc), "pc_now": rnd(t, 2), "at": firestore.SERVER_TIMESTAMP})
        self.eval_key, self.eval_t = key, t
        self.count()

    def live_frames(self, t):
        """observe/live: the newest live frame of every camera (one document, ~30 KB a camera), only while someone watches."""
        if self.db is None or not self.watched(t) or self.saver() == "hard":
            return
        mult = 4 if self.saver() == "soft" else 1
        since = t - self.live_t
        if since < LIVE_PUB_S * mult:
            return
        cams, greys, changed, newer = {}, {}, False, False
        for rig, tile in LIVE_CAMS.items():
            meta, jpeg = read_live(rig)
            if not meta or not jpeg or t - float(meta.get("t") or 0) > LIVE_MAX_AGE or len(jpeg) > 300_000:
                continue
            cams[tile] = {"jpeg": jpeg, "t": meta["t"], "w": meta.get("thumb_w"), "h": meta.get("thumb_h"), "src": meta.get("src"),
                          "und": bool(meta.get("undistorted")), "kb": len(jpeg) // 1024}
            sent = self.live_sent.get(tile)
            if sent is None or meta["t"] > sent[0]:
                newer = True
                greys[tile] = small_grey(jpeg)
                changed = changed or looks_changed(greys[tile], sent[1] if sent else None)
        grab = self.grabber.doc() if self.grabber else None
        key = json.dumps({"tiles": sorted(cams), "grab": grab and {k: v for k, v in grab.items() if k != "grabs"},
                          "run": any(not p["dry"] for p in self.live)}, sort_keys=True)
        if not ((changed or key != self.live_key) or (newer and since >= LIVE_KEEP_S * mult)):
            return
        from firebase_admin import firestore
        self.db.document("observe/live").set({"cams": cams, "mode": "run" if any(not p["dry"] for p in self.live) else "idle", "grabber": grab, "pc_now": rnd(t, 2),
                                              "at": firestore.SERVER_TIMESTAMP})
        for tile, c in cams.items():
            if tile in greys:
                self.live_sent[tile] = (c["t"], greys[tile])
            self.live_tile_t[tile] = t
        self.live_t, self.live_key = t, key
        self.count()

    def board_state(self, t):
        """observe/board: the board-state service's newest read (BOARD_STATE), see BOARD_PUB_S."""
        if self.db is None or not self.watched(t) or self.saver() == "hard":
            return
        mult = 4 if self.saver() == "soft" else 1
        since = t - self.board_t
        if since < BOARD_PUB_S * mult:
            return
        try:
            if os.path.getsize(BOARD_STATE) > 400_000:
                return
            d = json.loads(BOARD_STATE.read_text())
        except (OSError, ValueError):
            return
        if not isinstance(d, dict) or (d.get("n"), d.get("t")) == self.board_n:      # a failed read has no n: its t moves
            return
        key = json.dumps({**{k: d.get(k) for k in ("ok", "fen", "moves", "candidate", "streak", "why", "cams")},
                          "best": (d.get("best") or {}).get("uci") if isinstance(d.get("best"), dict) else d.get("best"),
                          "fused": read_letters(d.get("fused")),
                          "per": {c: read_letters(m) for c, m in (d.get("per_cam") or {}).items()} if isinstance(d.get("per_cam"), dict) else None},
                         sort_keys=True, default=str)
        if key == self.board_key and since < BOARD_KEEP_S * mult:
            return
        doc = fs_safe({k: d.get(k) for k in BOARD_KEYS})
        if isinstance(doc.get("moves"), list):
            doc["moves"] = doc["moves"][-12:]
        from firebase_admin import firestore
        self.db.document("observe/board").set({**doc, "pc_now": rnd(t, 2), "at": firestore.SERVER_TIMESTAMP})
        self.board_n, self.board_t, self.board_key = (d.get("n"), d.get("t")), t, key
        self.count()

    def trace(self, t):
        """observe/trace (the Pipeline view): the per-stage summary of the newest traced game (the live robot process's own trace when
        it has one), from trace_view.TraceView. Only while someone watches; written when new spans arrived (TRACE_PUB_S apart), when the
        run starts or ends, and once for a new viewer."""
        if self.db is None or not self.watched(t) or self.saver() == "hard":
            self.tr_sent = self.tr_sent and self.watched(t)
            return
        import trace_view as TV
        if self.tv is None or t - self.tr_pick >= 5.0:
            self.tr_pick = t
            path = TV.pick_trace({p["pid"] for p in self.live})
            if path is not None and (self.tv is None or str(path) != self.tv.path):
                self.tv, self.tr_ver, self.tr_sent = TV.TraceView(path), None, False
        if self.tv is None:
            return
        for _ in range(8):                   # catch up (16 MB a read)
            if not self.tv.feed():
                break
        live = self.tv.alive()
        mult = 4 if self.saver() == "soft" else 1
        if self.tr_sent and self.tv.version == self.tr_ver and live == self.tr_live:
            return
        if self.tr_sent and t - self.tr_t < TRACE_PUB_S * mult and live == self.tr_live:
            return
        doc = fs_safe(self.tv.doc(t))
        while len(json.dumps(doc, default=str)) > TRACE_MAX_BYTES and doc.get("sel"):
            doc["sel"] = doc["sel"][:-1]
        from firebase_admin import firestore
        self.db.document("observe/trace").set({**doc, "pc_now": rnd(t, 2), "at": firestore.SERVER_TIMESTAMP})
        self.tr_t, self.tr_ver, self.tr_live, self.tr_sent = t, self.tv.version, live, True
        self.count()

    def frames(self, t):
        r = self.run
        if r is None or self.saver() == "hard":
            return
        mult = 4 if self.saver() == "soft" else 1
        if t - self.t_frames < 1.5 * mult:
            return
        self.t_frames = t
        for cam, (mt, path, tag, label) in sorted(newest_frames(r).items(), key=lambda kv: -kv[1][0]):
            if self.frame_sent.get(cam) == (path, mt) or t - self.live_tile_t.get(cam, -1e9) < 60:     # live frames go out for it
                continue
            if t - self.frame_t.get(cam, 0) < FRAME_CAM_S * mult or t - self.frame_any < FRAME_ANY_S * mult:
                continue
            if t - mt < 0.4:          # still being written
                continue
            th = thumb(path)
            if th is None:
                continue
            data, w, h = th
            if self.db is not None:
                from firebase_admin import firestore
                self.db.document(f"observe/frame_{cam}").set({"jpeg": data, "name": Path(path).name, "tag": tag, "label": label, "mtime": rnd(mt, 2),
                                                             "w": w, "h": h, "run": r.name, "kb": len(data) // 1024, "at": firestore.SERVER_TIMESTAMP})
            self.frame_sent[cam], self.frame_t[cam], self.frame_any = (path, mt), t, t
            self.count()
            break                     # one thumbnail per tick

    def run_forever(self):
        stop = []
        signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
        print(f"observe up: logs in {log_dirs()}, repo {REPO}, writes today {self.writes}, live frames in {LIVE_DIR}", flush=True)
        if self.db is not None:
            self.grabber = IdleGrabber(self)
            self.grabber.start()
        t_stat, n_stat = now(), self.writes
        while not stop:
            t0 = now()
            if t0 - t_stat >= 300:
                print(f"observe: {self.writes - n_stat} writes in the last {round(t0 - t_stat)} s, {self.writes} today{', saving: ' + self.saver() if self.saver() else ''}", flush=True)
                t_stat, n_stat = t0, self.writes
            try:
                t = self.tick()
                if t is not None:
                    cur, hist, log = self.docs(t)
                    self.put("current", cur, t)
                    self.put("history", hist, t)
                    self.put("log", log, t)
                    self.ensure_watch(t)
                    self.live_frames(t)
                    self.board_state(t)
                    self.stockfish(t)
                    try:
                        self.trace(t)
                    except Exception as e:  # noqa: BLE001  (the Pipeline view never holds up the rest)
                        print(f"observe: trace: {e!r}", flush=True)
                    self.frames(t)
            except Exception as e:  # noqa: BLE001  (the publisher must keep going; it only watches)
                print(f"observe: {e!r}", flush=True)
                import traceback
                traceback.print_exc()
                time.sleep(5)
            time.sleep(max(0.05, TICK_S - (now() - t0)))
        self.evaler.stop()
        try:
            self.budget_file.write_text(json.dumps({"day": self.day, "n": self.writes}))
        except OSError:
            pass


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "run"
    if cmd == "parse":
        for path in sys.argv[2:]:
            o = Observer()
            o.ps, o.live = {}, []
            o.switch(("file", path), None)
            o.lock = {"held": None}
            o.t_ps = now() + 1e9
            cur, hist, log = o.docs(now())
            print(json.dumps({"current": cur, "history": hist, "log_lines": len(log["lines"]),
                              "frames": {k: v[3] for k, v in newest_frames(o.run).items()}}, indent=1, default=str))
        return
    if cmd == "once":
        o = Observer()
        t = o.tick()
        cur, hist, log = o.docs(t or now())
        print(json.dumps({"current": cur, "history": {"moves": hist["moves"][-5:], "events": hist["events"][-8:]}, "log_tail": log["lines"][-10:],
                          "frames": {k: v[3] for k, v in newest_frames(o.run).items()} if o.run else {}}, indent=1, default=str))
        return
    if cmd == "grab":     # one idle grab now, as the service would (no Firestore); refuses while a robot program runs
        o = Observer()
        o.ps = procs()
        o.live = robot_procs(o.ps)
        g = IdleGrabber(o)
        if o.live or flock_held(LOCK):
            sys.exit("a robot program runs (or the arm lock is held): no idle grab")
        if not g.setup():
            sys.exit(g.status)
        t0 = now()
        g.cycle()
        print(f"grab took {now() - t0:.2f} s, status {g.status}, health {g.health}")
        for c in LIVE_CAMS:
            meta, jpeg = read_live(c)
            print(c, meta and {k: meta[k] for k in ("t", "w", "h", "undistorted", "src")}, len(jpeg or b""), "bytes")
        return
    if cmd == "run":
        import firebase_admin
        from firebase_admin import credentials, firestore
        firebase_admin.initialize_app(credentials.Certificate(str(KEY)))
        Observer(firestore.client()).run_forever()
        return
    sys.exit(__doc__)


if __name__ == "__main__":
    main()
