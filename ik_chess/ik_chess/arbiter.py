"""Automated FIDE arbiter for the IK chess robot (docs/FIDE_COMPLIANCE.md has the quoted Articles and the PASS/FAIL table).

Two layers, one rule set:

  A. check_ply(meta, events)   pure logic over a ply's event list (grasp / release / press / adjust / announce ...).
                               No MuJoCo; this is what the synthetic pytest cases exercise.
  B. audit_trace(npz)          replays a Trace .npz in MuJoCo, per frame: arm-piece CONTACTS, piece displacements, clock button
                               depth, gripper TCP vs the clock. It derives grasp/release/press events from contacts when the
                               trace has no explicit events, runs layer A, and adds the physical checks layer A cannot see
                               (untouched-piece contact, displaced pieces, clock hover, move really carried out).

CLI:  python -m ik_chess.arbiter demos/x.trace.npz [--log demos/x_log.json]     (exit 1 if any violation)
      python -m ik_chess.arbiter --log-only results/ik_chess/eval/x.jsonl       (timeline-only checks, see audit_log)
Memory: streams frames, one MjData, ~300 MB for a 1000-frame trace.
"""
from __future__ import annotations

import json
import pickle
import sys
from dataclasses import dataclass, field

import numpy as np

# rule id -> (Article, one-line text)
RULES = {
    "CASTLE_ORDER": ("3.8.2, 4.4, 4.7.2", "castling: the king must be touched and moved first, then the rook over the king"),
    "CASTLE_ADJUST": ("4.7.2", "no adjust between the king's release and the rook's release"),
    "UNTOUCHED_CONTACT": ("4.2.2, 4.3", "the arm touched a piece that is not part of the move"),
    "DISPLACED": ("4.2.2, 7.4", "a piece that is not part of the move was displaced"),
    "TWO_HANDS": ("4.1, 7.5.4", "pieces were handled by more than one arm / by the opponent's arm"),
    "NO_PRESS": ("6.2.1", "the move was made but the clock was not pressed"),
    "MULTI_PRESS": ("6.2.4", "the clock was pressed more than once for one move"),
    "PRESS_BEFORE_RELEASE": ("6.2.1, 6.2.4", "the clock was pressed before the last piece was released"),
    "PRESS_WRONG_HAND": ("6.2.3", "the clock was pressed by a different arm than the one that made the move"),
    "PRESS_WRONG_BUTTON": ("6.2.1", "the arm pressed the opponent's button"),
    "CLOCK_TOUCH": ("6.2.3", "an arm touched a clock button without registering a press (a hand resting on / brushing the clock)"),
    "CLOCK_HOVER": ("6.2.3", "the gripper hovered over / rested on the clock without pressing"),
    "ADJUST_NO_ANNOUNCE": ("4.2.1", "a piece was adjusted without first announcing j'adoube"),
    "ADJUST_NOT_OWN_TURN": ("4.2.1, 6.2.5", "a piece was adjusted outside the adjusting arm's own turn"),
    "ADJUST_AFTER_PRESS": ("4.2.1, 6.2.5", "a piece was adjusted after the clock was pressed"),
    "CAPTURE_ORDER": ("3.1.1, 4.7.1", "the captured piece must be removed before the capturing piece is released on its square"),
    "PROMO_WRONG_PIECE": ("3.7.3.3, 7.5.2", "the pawn was not exchanged for the piece chosen"),
    "PIECE_TOPPLED": ("7.4, 4.7", "a piece is left tilted/toppled at the end of the move (promoted piece included)"),
    "DISPLACED_UNANNOUNCED": ("7.4.1-7.4.2", "a displaced piece was neither announced nor restored"),
    "ILLEGAL_MOVE_ACT": ("7.5.1", "the robot touched a piece or the clock after announcing the opponent's illegal move and before the correction"),
    "GESTURE_TOUCH": ("4.2.2, 7.5.1", "the head-shake gesture touched a piece or the clock"),
    "SETTLE": ("4.2.2 (info)", "a single piece at rest shifted by <= 5 mm / <= 6 deg in one frame with no contact in the last 0.5 s: rocking/settling of a tall piece in the contact solver, not a state restore"),
    "TELEPORT": ("4.2.2, 7.4 (issue #88)", "a piece or an arm changed pose between consecutive frames with no contact to cause it (a simulator state restore, not physics)"),
    "MOVE_INCOMPLETE": ("3.1.1, 3.7.3.3, 3.8.2", "the physical result does not match the move"),
}


@dataclass
class Violation:
    rule: str
    ply: int
    frame: int | None
    msg: str
    severity: str = "violation"          # "violation" | "warning"

    @property
    def article(self):
        return RULES[self.rule][0]

    def __str__(self):
        return f"[{self.severity.upper()}] ply {self.ply} frame {self.frame} {self.rule} (Art. {self.article}): {self.msg}"


@dataclass
class PlyMeta:
    ply: int
    white: bool
    arm: int                      # robot index that must make the move
    kind: str                     # normal | capture | castle | en_passant | promo_normal | promo_capture
    mover: str                    # piece body name (w_K_0 ...)
    victim: str | None = None
    rook: str | None = None
    promo: str | None = None      # 'Q' 'R' 'B' 'N'
    to_sq: str | None = None
    ok: bool = True               # the move was executed (False: the planner failed, no press expected)
    allowed_extra: tuple = ()     # e.g. the spare pieces in the tray a promotion may take
    clock: bool = False           # 2026-12-05: chess clocks removed; the clock rules (6.2.x NO_PRESS ... ) apply only to a ply played on a world that has one (PR 2 deletes them)

    @property
    def allowed(self):
        return {x for x in (self.mover, self.victim, self.rook) if x} | set(self.allowed_extra)


def _ev(e):
    return e if isinstance(e, dict) else dict(e)


def check_ply(meta: PlyMeta, events: list, press_buttons=None) -> list[Violation]:
    """Rules that need only the planner's event list. Events: dict(type, frame, arm, piece, sq, text) in any order."""
    V: list[Violation] = []
    p = meta.ply
    evs = sorted((_ev(e) for e in events if e.get("attempt", 0) in (0, None) or True), key=lambda e: (e["frame"], 0))
    # tag the grasps/releases that belong to an adjust (everything from an `adjust` event to the next release of that piece)
    adj_open: dict = {}
    for e in evs:
        e["_adj"] = False
        if e["type"] == "adjust":
            adj_open[e["piece"]] = True
        elif e["type"] in ("grasp", "release") and adj_open.get(e["piece"]):
            e["_adj"] = True
            if e["type"] == "release":
                adj_open[e["piece"]] = False
    G = [e for e in evs if e["type"] == "grasp" and not e["_adj"]]
    R = [e for e in evs if e["type"] == "release" and not e["_adj"]]
    P = [e for e in evs if e["type"] == "press"]
    A = [e for e in evs if e["type"] == "adjust"]
    N = [e for e in evs if e["type"] == "announce"]
    last_rel = max((e["frame"] for e in R), default=None)

    # 4.1 one hand, and only on the arm's own turn
    for e in G + R:
        if e["arm"] != meta.arm:
            V.append(Violation("TWO_HANDS", p, e["frame"], f"{e['type']} of {e['piece']} by arm {e['arm']}, but arm {meta.arm} has the move"))
            break
    # 4.2.2 / 4.3 only the pieces of the move are touched
    for e in G:
        if e["piece"] not in meta.allowed:
            V.append(Violation("UNTOUCHED_CONTACT", p, e["frame"], f"grasped {e['piece']}, which is not part of the move ({sorted(meta.allowed)})"))

    # castling order (3.8.2 / 4.4 / 4.7.2)
    if meta.kind == "castle":
        kg = [e for e in G if e["piece"] == meta.mover]
        rg = [e for e in G if e["piece"] == meta.rook]
        kr = [e for e in R if e["piece"] == meta.mover]
        rr = [e for e in R if e["piece"] == meta.rook]
        if G and G[0]["piece"] != meta.mover:
            V.append(Violation("CASTLE_ORDER", p, G[0]["frame"], f"first piece touched was {G[0]['piece']}, not the king {meta.mover}"))
        if meta.ok and not (kg and rg and kr and rr):
            V.append(Violation("MOVE_INCOMPLETE", p, None, "castling needs a king grasp+release and a rook grasp+release"))
        elif kg and rg and kr and rr:
            if rg[0]["frame"] < kr[-1]["frame"] and kg[0]["frame"] < rg[0]["frame"]:
                V.append(Violation("CASTLE_ORDER", p, rg[0]["frame"], "the rook was grasped before the king was released"))
            if rr[-1]["frame"] < kr[-1]["frame"]:
                V.append(Violation("CASTLE_ORDER", p, rr[-1]["frame"], "the rook was released before the king (the king must go first, the rook last)"))
            for a in A:
                if kr[-1]["frame"] < a["frame"] < rr[-1]["frame"]:
                    V.append(Violation("CASTLE_ADJUST", p, a["frame"], f"adjust of {a['piece']} between the king's release and the rook's release"))

    # captures (3.1.1 / 4.7.1): victim leaves the board before the capturing piece is released
    if meta.victim and meta.ok:
        vr = [e for e in R if e["piece"] == meta.victim]
        mr = [e for e in R if e["piece"] == meta.mover]
        if not vr:
            V.append(Violation("MOVE_INCOMPLETE", p, None, f"captured piece {meta.victim} was never removed"))
        elif meta.kind != "promo_capture" and mr and vr[0]["frame"] > mr[-1]["frame"]:
            V.append(Violation("CAPTURE_ORDER", p, vr[0]["frame"], "the captured piece was removed after the capturing piece was released"))
        elif vr and vr[0].get("sq") and not str(vr[0]["sq"]).startswith("tray"):
            V.append(Violation("MOVE_INCOMPLETE", p, vr[0]["frame"], f"captured piece released on {vr[0]['sq']}, not off the board"))

    # promotion (3.7.3.3 / 4.6): the piece standing on the promotion square is the chosen one
    if meta.promo and meta.ok:
        new = [e for e in R if e.get("sq") == meta.to_sq and e["piece"] != meta.mover]
        if not new:
            V.append(Violation("MOVE_INCOMPLETE", p, None, "no new piece was released on the promotion square"))
        else:
            letter = new[-1]["piece"].split("_")[1]
            if letter != meta.promo.upper():
                V.append(Violation("PROMO_WRONG_PIECE", p, new[-1]["frame"], f"promotion to {meta.promo} but a {letter} ({new[-1]['piece']}) was placed"))

    # 7.4: a piece the robot displaced must be announced (and restored) on its own time
    for e in evs:
        if e["type"] == "displaced":
            if not any(n["frame"] >= e["frame"] for n in N) and not any(r_["type"] == "restore" and r_["frame"] >= e["frame"] for r_ in evs):
                V.append(Violation("DISPLACED_UNANNOUNCED", p, e["frame"], f"{e['piece']} displaced with no announcement or restore afterwards"))

    # adjust (4.2.1 / 6.2.5): announced first, own turn, before the clock press
    for a in A:
        if a["arm"] != meta.arm:
            V.append(Violation("ADJUST_NOT_OWN_TURN", p, a["frame"], f"arm {a['arm']} adjusted {a['piece']} during arm {meta.arm}'s turn"))
        ann = [n for n in N if n["frame"] <= a["frame"] and n["arm"] == a["arm"] and (n["piece"] == a["piece"] or n.get("sq") == a.get("sq"))]
        if not ann:
            V.append(Violation("ADJUST_NO_ANNOUNCE", p, a["frame"], f"adjust of {a['piece']} on {a.get('sq')} without a preceding j'adoube announcement"))
        if P and a["frame"] > P[0]["frame"]:
            V.append(Violation("ADJUST_AFTER_PRESS", p, a["frame"], f"adjust of {a['piece']} after the clock press at frame {P[0]['frame']}"))

    # clock (6.2.1 / 6.2.3 / 6.2.4)
    if meta.ok and meta.clock:
        if not P:
            V.append(Violation("NO_PRESS", p, None, "no clock press after the move"))
        if len(P) > 1:
            V.append(Violation("MULTI_PRESS", p, P[1]["frame"], f"{len(P)} presses for one move"))
        for e in P[:1]:
            if last_rel is not None and e["frame"] <= last_rel:
                V.append(Violation("PRESS_BEFORE_RELEASE", p, e["frame"], f"press at frame {e['frame']} but the last release is at {last_rel}"))
            if e["arm"] != meta.arm:
                V.append(Violation("PRESS_WRONG_HAND", p, e["frame"], f"arm {e['arm']} pressed, arm {meta.arm} moved"))
            want = "button:w" if meta.white else "button:b"
            if e.get("sq") and e["sq"] != want:
                V.append(Violation("PRESS_WRONG_BUTTON", p, e["frame"], f"pressed {e['sq']}, expected {want}"))
    return V


# ====================================================================================================================
# B. trace replay
# ====================================================================================================================
@dataclass
class Frames:
    """Per-frame features of a trace (small: contacts as sets, positions as float32)."""
    contacts: list = field(default_factory=list)      # per frame: set of (arm, piece_name)
    btn: list = field(default_factory=list)           # per frame: set of (arm, 'w'|'b'|'clock')
    depth: np.ndarray = None                          # (n, 2) button depth w, b (m)
    tcp: np.ndarray = None                            # (n, nrob, 3)
    pos: np.ndarray = None                            # (n, npieces, 3)
    rot: np.ndarray = None                            # (n, npieces, 9) rotation matrices
    pp: list = None                                   # per frame: set of frozenset({pieceA, pieceB}) in contact
    armq: np.ndarray = None                           # (n, nrob, 6) arm joint angles
    up: np.ndarray = None                             # (n, npieces) z-component of the piece's up axis (1 = upright)
    names: list = None


def extract_frames(q, meta, model=None, mm=None, progress=False) -> Frames:
    """Replay qpos frames (n, nq) in MuJoCo (positions only, no stepping) and record contacts etc."""
    import mujoco
    from . import scene
    L = meta["layout"]
    if model is None:
        model, mm = scene.build(L, arm=meta["arm"], style=meta["style"])
    d = mujoco.MjData(model)
    names = [model.body(i).name for i in range(model.nbody) if len(model.body(i).name) > 4 and model.body(i).name[1] == "_" and model.body(i).name[0] in "wb"]
    bid = {n: model.body(n).id for n in names}
    body_arm = {}
    for i in range(model.nbody):
        nm = model.body(i).name
        if nm.startswith("r0_"):
            body_arm[i] = 0
        elif nm.startswith("r1_"):
            body_arm[i] = 1
    piece_of = {v: k for k, v in bid.items()}
    has_clock = bool(getattr(L, "has_clock", False))
    btn_body = {model.body("btn_w").id: "w", model.body("btn_b").id: "b", model.body("clock").id: "clock"} if has_clock else {}
    btn_q = [model.joint(f"btn_{c}_j").qposadr[0] for c in "wb"] if has_clock else []
    sites = [mm["robots"][k]["site"] for k in range(len(mm["robots"]))]
    n = len(q)
    F = Frames(depth=np.zeros((n, 2), np.float32), tcp=np.zeros((n, len(sites), 3), np.float32), pos=np.zeros((n, len(names), 3), np.float32), up=np.ones((n, len(names)), np.float32), names=names,
               rot=np.tile(np.eye(3, dtype=np.float32).reshape(1, 1, 9), (n, len(names), 1)), pp=[], armq=np.zeros((n, len(sites), 6), np.float32))
    for f in range(n):
        d.qpos[:len(q[f])] = q[f]
        mujoco.mj_forward(model, d)
        cs, bs, pp = set(), set(), set()
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = int(model.geom_bodyid[c.geom1]), int(model.geom_bodyid[c.geom2])
            for a, b in ((b1, b2), (b2, b1)):
                if a in body_arm:
                    if b in piece_of:
                        cs.add((body_arm[a], piece_of[b]))
                    elif b in btn_body:
                        bs.add((body_arm[a], btn_body[b]))
            if b1 in piece_of and b2 in piece_of and b1 != b2:
                pp.add(frozenset((piece_of[b1], piece_of[b2])))
        F.contacts.append(cs)
        F.pp.append(pp)
        F.btn.append(bs)
        if btn_q:
            F.depth[f] = [-d.qpos[a] for a in btn_q]
        for k, s in enumerate(sites):
            F.tcp[f, k] = d.site_xpos[s]
        F.pos[f] = d.xpos[[bid[x] for x in names]]
        F.up[f] = d.xmat[[bid[x] for x in names], 8]
        F.rot[f] = d.xmat[[bid[x] for x in names]]
        for k in range(len(sites)):
            F.armq[f, k] = d.qpos[mm['robots'][k]['qadr']]
    return F


def segment_plies(caps, plyarr=None):
    """-> list of (ply_number, f0, f1_exclusive, san, white). From the explicit `ply` array when present, else from the
    captions ('Move 3. d4' / 'Move 3... e6')."""
    import re
    out = []
    if plyarr is not None and len(plyarr) == len(caps):
        keys = [int(x) for x in plyarr]
    else:
        keys = []
        for c in caps:
            m = re.search(r"Move (\d+)(\.{1,3}) (\S+)", str(c))
            keys.append(2 * (int(m.group(1)) - 1) + (2 if m.group(2) == "..." else 1) if m else 0)
    f0 = 0
    for f in range(1, len(keys) + 1):
        if f == len(keys) or keys[f] != keys[f0]:
            m = re.search(r"Move \d+\.{1,3} (\S+)", str(caps[f0]))
            out.append((keys[f0], f0, f, m.group(1) if m else "", "..." not in str(caps[f0]).split("\n")[-1].split(" ", 2)[1] if "Move" in str(caps[f0]) else True))
            f0 = f
    return out


def _intervals(frames, gap):
    """sorted frame list -> [(first, last)] merging gaps <= gap."""
    out = []
    for f in frames:
        if out and f - out[-1][1] <= gap:
            out[-1][1] = f
        else:
            out.append([f, f])
    return [tuple(x) for x in out]


def derive_events(F: Frames, f0, f1, arm_of_move, depth_thr, gap=4):
    """Grasp/release/press events for frames [f0, f1) from contacts (arm-piece contact interval = grasp..release)."""
    evs = []
    by = {}
    for f in range(f0, f1):
        for (k, pc) in F.contacts[f]:
            by.setdefault((k, pc), []).append(f)
    for (k, pc), fr in by.items():
        for a, b in _intervals(fr, gap):
            evs.append(dict(type="grasp", frame=a, arm=k, piece=pc, sq=None, text="derived"))
            evs.append(dict(type="release", frame=b, arm=k, piece=pc, sq=None, text="derived"))
    for ci, c in enumerate("wb"):
        fr = [f for f in range(f0, f1) if F.depth[f, ci] >= depth_thr]
        for a, b in _intervals(fr, gap):
            ks = {k for f in range(a, b + 1) for (k, w) in F.btn[f] if w == c}
            arm = min(ks) if len(ks) == 1 else (arm_of_move if not ks else min(ks))
            evs.append(dict(type="press", frame=a, arm=arm, piece=None, sq=f"button:{c}", text="derived"))
    return evs


def check_illegal_windows(events, F=None, arms=None):
    """Opponent's illegal move (7.5): from an `illegal_move` event until the next `correction_accepted`/`legal_move` event the robot must neither
    grasp, release, press nor adjust (events) and its arms must have no contact with any piece or the clock (trace frames F).
    `gesture_start`..`gesture_end` (the head shake) must have no contact at all. Events are the GLOBAL list (all plies)."""
    V = []
    evs = sorted((_ev(e) for e in events), key=lambda e: e["frame"])
    ends = [e["frame"] for e in evs if e["type"] in ("correction_accepted", "legal_move")]
    last = len(F.contacts) if F is not None else (evs[-1]["frame"] + 1 if evs else 0)
    for e in evs:
        if e["type"] != "illegal_move":
            continue
        f0 = e["frame"]
        f1 = min([x for x in ends if x > f0], default=last)
        for x in evs:
            if x["type"] in ("grasp", "release", "press", "adjust") and f0 < x["frame"] < f1 and (arms is None or x["arm"] in arms):
                V.append(Violation("ILLEGAL_MOVE_ACT", x.get("ply", -1), x["frame"], f"{x['type']} {x.get('piece') or x.get('sq')} while waiting for the correction of the illegal move at frame {f0}"))
        if F is not None:
            hit = [(f, c) for f in range(f0, min(f1, len(F.contacts))) for c in list(F.contacts[f]) + [(k, "clock") for k, _ in F.btn[f]]]
            if hit:
                f, c = hit[0]
                V.append(Violation("ILLEGAL_MOVE_ACT", -1, f, f"arm {c[0]} touched {c[1]} while waiting for the correction ({len(hit)} contact frames)"))
    for g0 in (x for x in evs if x["type"] == "gesture_start"):
        g1 = min([x["frame"] for x in evs if x["type"] == "gesture_end" and x["frame"] >= g0["frame"]], default=last)
        if F is not None:
            hit = [f for f in range(g0["frame"], min(g1 + 1, len(F.contacts))) if F.contacts[f] or F.btn[f]]
            if hit:
                V.append(Violation("GESTURE_TOUCH", -1, hit[0], f"the head-shake gesture touched something in {len(hit)} frames"))
    return V


def audit_trace(path, log_path=None, hover_mm=60.0, hover_dwell_s=0.5, disp_mm=0.5, verbose=False):
    """Audit a Trace .npz. -> (violations, info dict)."""
    import chess
    z = np.load(path, allow_pickle=False)
    meta = pickle.loads(z["meta"].tobytes())
    L = meta["layout"]
    q, caps = z["q"], z["cap"]
    dt = float(z["frame_period_s"])
    F = extract_frames(q, meta)
    plyarr = z["ply"] if "ply" in z.files else None
    explicit = json.loads(str(z["events"])) if "events" in z.files else None
    segs = [s for s in segment_plies(caps, plyarr) if s[0] > 0]
    nrob = len(L.robots)
    names = F.names
    idx = {n: i for i, n in enumerate(names)}
    typ = {n: n.split("_")[1] for n in names}
    white = {n: n[0] == "w" for n in names}
    V: list[Violation] = []
    info = dict(plies=0, castles=0, captures=0, adjusts=0, presses=0, hover_s=0.0)

    def on_board(p):
        return L.top_at(p[:2]) - 0.004 <= p[2] <= L.top_at(p[:2]) + 0.02 and L.square_of_xy(p[:2]) is not None

    def squares_at(f):
        return {L.square_of_xy(F.pos[f, i, :2]): n for n, i in idx.items() if on_board(F.pos[f, i])}

    board = chess.Board()
    first = segs[0][0] if segs else 1
    plies = []                                                  # replay the SANs of the trace from the initial position
    for ply, f0, f1, san, _ in segs:
        if ply == 0:
            continue
        # SAN comes from the caption; skip plies whose SAN cannot be parsed against the replayed board
        try:
            ps = [e for e in (explicit or []) if e["type"] == "ply_start" and f0 <= e["frame"] < f1 and e.get("text")]
            mv = chess.Move.from_uci(ps[0]["text"].split()[0]) if ps else board.parse_san(san)
            if mv not in board.legal_moves:
                raise ValueError("illegal")
        except Exception:
            V.append(Violation("MOVE_INCOMPLETE", ply, f0, f"cannot replay SAN {san!r} on the board reconstructed from the trace", "warning"))
            continue
        kind = ("castle" if board.is_castling(mv) else "en_passant" if board.is_en_passant(mv) else
                ("promo_" if mv.promotion else "") + ("capture" if board.is_capture(mv) else "normal"))
        w = board.turn
        fs, ts = chess.square_name(mv.from_square), chess.square_name(mv.to_square)
        sq0 = squares_at(f0)
        mover = sq0.get(fs)
        victim = rook = None
        if kind in ("capture", "promo_capture"):
            victim = sq0.get(ts)
        elif kind == "en_passant":
            victim = sq0.get(chess.square_name(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))))
        elif kind == "castle":
            r = chess.square_rank(mv.from_square)
            rf = chess.square_name(chess.square(7 if chess.square_file(mv.to_square) == 6 else 0, r))
            rook = sq0.get(rf)
        board.push(mv)
        if mover is None:
            V.append(Violation("MOVE_INCOMPLETE", ply, f0, f"no piece on {fs} at the start of the ply in the trace", "warning"))
            continue
        arm = L.robot_of_color(w)
        # was the move physically carried out? (an unfinished last ply is just reported)
        fe = f1 - 1
        done = False
        sq1 = squares_at(fe)
        if kind == "castle":
            done = sq1.get(ts) == mover
        elif mv.promotion:
            done = sq1.get(ts) is not None and sq1.get(ts) != mover
        else:
            done = sq1.get(ts) == mover
        if not done:
            info.setdefault("unfinished", []).append(ply)
            if verbose:
                print(f"ply {ply} {san}: not carried out in the trace (failed or unfinished): skipped")
            continue
        spare = tuple(n for n in names if white[n] == w and n not in sq0.values()) if mv.promotion else ()
        pm = PlyMeta(ply, w, arm, kind, mover, victim, rook, chess.piece_symbol(mv.promotion).upper() if mv.promotion else None, ts, True, spare, clock=bool(L.has_clock))
        info["plies"] += 1
        info["castles"] += kind == "castle"
        info["captures"] += victim is not None
        # events: explicit (planner) when present, else derived from contacts
        if explicit is not None:
            evs = [e for e in explicit if f0 <= e["frame"] < f1]          # all attempts: a retry (no state restore) continues the same move
            info["events"] = "explicit"
        else:
            evs = derive_events(F, f0, f1, arm, 0.7 * L.button_travel)
            for e in evs:                                           # where did a piece end up? (square, or tray when off the board)
                if e["type"] == "release" and e["piece"]:
                    p = F.pos[min(f1 - 1, e["frame"] + 6), idx[e["piece"]]]
                    e["sq"] = L.square_of_xy(p[:2]) if on_board(p) else "tray"
            info["events"] = "derived from contacts (no explicit events in this trace: announce/adjust cannot be verified)"
        info["adjusts"] += sum(e["type"] == "adjust" for e in evs)
        info["presses"] += sum(e["type"] == "press" for e in evs)
        pm_events = evs
        if explicit is None:
            # derived mode: a contact interval of an involved piece AFTER the move's last release (and not part of the move) = an adjust
            # without announcement; check_ply will flag it when it finds an adjust event without announce
            pass
        V += check_ply(pm, pm_events)
        # physical: untouched-piece contact and displaced pieces (4.2.2 / 7.4)
        touched = {}
        for f in range(f0, f1):
            for (k, pc) in F.contacts[f]:
                if pc not in pm.allowed:
                    touched.setdefault((k, pc), f)
        for (k, pc), f in touched.items():
            V.append(Violation("UNTOUCHED_CONTACT", ply, f, f"arm {k} touched {pc} (physical contact), which is not part of the move"))
        arms_touching = {k for f in range(f0, f1) for (k, pc) in F.contacts[f]}
        if len(arms_touching) > 1 or (arms_touching and arm not in arms_touching):
            V.append(Violation("TWO_HANDS", ply, f0, f"arms touching pieces in this ply: {sorted(arms_touching)}, mover's arm {arm}"))
        for n, i in idx.items():
            if n in pm.allowed or n in spare:
                continue
            d0 = np.linalg.norm(F.pos[f0, i] - F.pos[fe, i]) * 1000
            if d0 > disp_mm:
                V.append(Violation("DISPLACED", ply, fe, f"{n} moved {d0:.1f} mm during the ply although it is not part of the move"))
        def cos_up(f, i):
            """cos of the piece's tilt: against the vertical, or on a measured board surface against the surface normal under it (a piece resting on a 7 deg slope is upright)."""
            if L.surface is None or L.square_of_xy(F.pos[f, i][:2]) is None:
                return F.up[f, i]
            return float(np.asarray(F.rot[f, i]).reshape(3, 3)[:, 2] @ L.normal_at(F.pos[f, i][:2]))

        for n, i in idx.items():
            if on_board(F.pos[fe, i]) and cos_up(fe, i) < np.cos(np.radians(10)) and cos_up(f0, i) >= np.cos(np.radians(10)):
                V.append(Violation("PIECE_TOPPLED", ply, fe, f"{n} ends the ply tilted {np.degrees(np.arccos(np.clip(cos_up(fe, i), -1, 1))):.0f} deg"))
        if mv.promotion and sq1.get(ts) and cos_up(fe, idx[sq1[ts]]) < np.cos(np.radians(10)):
            V.append(Violation("PIECE_TOPPLED", ply, fe, f"promoted piece {sq1[ts]} is not upright (an upside-down rook is not a queen)"))
        # promotion type actually on the square (3.7.3.3)
        if mv.promotion and sq1.get(ts) and typ[sq1[ts]] != pm.promo:
            V.append(Violation("PROMO_WRONG_PIECE", ply, fe, f"promotion to {pm.promo}, a {typ[sq1[ts]]} ({sq1[ts]}) stands there"))
        plies.append((ply, f0, f1, pm))

    # aborted attempts (retries): the planner keeps their frames; a failed attempt may have touched neighbours (4.2.2 / 7.4)
    if "aborted" in z.files and "aborted_q" in z.files and z["aborted_q"].ndim == 2 and len(z["aborted_q"]):
        ab, off = json.loads(str(z["aborted"])), 0
        by_ply = {pl[0]: pl[3] for pl in plies}
        for a in ab:
            qa = z["aborted_q"][off:off + a["frames"]]
            off += a["frames"]
            pm = by_ply.get(a["ply"])
            if pm is None or not len(qa):
                continue
            Fa = extract_frames(qa, meta)
            f0m = int(a["f0"])
            seq = ([_slice_frames(F, f0m - 1, f0m)] if 0 < f0m <= len(F.pos) else []) + [Fa] + ([_slice_frames(F, f0m, f0m + 1)] if 0 <= f0m < len(F.pos) else [])
            V += check_teleport(_cat_frames(seq), ply_of=lambda f, p=a["ply"]: p, offset=f0m - (1 if 0 < f0m <= len(F.pos) else 0),
                                tag=f"aborted attempt {a['attempt']} -> restore: ")
            for k, pc in sorted({c for cs in Fa.contacts for c in cs if c[1] not in pm.allowed}):
                V.append(Violation("UNTOUCHED_CONTACT", a["ply"], None, f"aborted attempt {a['attempt']}: arm {k} touched {pc}", "violation"))
            for n, i in idx.items():
                if n not in pm.allowed and np.linalg.norm(Fa.pos[0, i] - Fa.pos[-1, i]) * 1000 > disp_mm:
                    V.append(Violation("DISPLACED", a["ply"], None, f"aborted attempt {a['attempt']}: {n} moved {np.linalg.norm(Fa.pos[0, i] - Fa.pos[-1, i]) * 1000:.1f} mm"))
    if "clock_events" in z.files and L.has_clock:
        ce = json.loads(str(z["clock_events"]))
        V += check_clock(ce, [(pl[0], pl[3].white) for pl in plies if pl[3].ok])
        info["clock_episodes"] = len(ce)
    V += check_teleport(F, ply_of=lambda f: _ply_of(plies, segs, f))
    info["teleports"] = sum(v.rule == "TELEPORT" for v in V)
    if explicit is not None:
        V += check_illegal_windows(explicit, F)
    if L.has_clock:
        V += check_hover(F, L, dt, lambda f: _ply_of(plies, segs, f), hover_mm, hover_dwell_s, info)
    info["frames"] = int(len(q))
    info["aborted_attempts"] = len(json.loads(str(z["aborted"]))) if "aborted" in z.files else None
    return V, info


def _rot_deg(R0, R1):
    """angle (deg) between rotation matrices given flat (..., 9)."""
    c = np.clip((np.sum(R0 * R1, axis=-1) - 1.0) / 2.0, -1.0, 1.0)
    return np.degrees(np.arccos(c))


def check_teleport(F, jump_mm=1.0, jump_deg=2.0, cause_frames=6, arm_rad=0.5, ply_of=lambda f: -1, offset=0, tag=""):
    """TELEPORT (issue #88): a piece whose pose jumps more than jump_mm / jump_deg between consecutive frames although no arm geometry touched it
    in the last `cause_frames` frames (0.5 s: grasp, carry, release and settling) and no touching piece is itself moving for a cause; an arm whose
    joints jump more than arm_rad (0.5 rad; real motion is <= 0.18 rad per frame). Several pieces jumping together with no contact is the
    signature of a state restore. One violation per frame."""
    V = []
    n = len(F.pos)
    for f in range(1, n):
        dp = np.linalg.norm(F.pos[f] - F.pos[f - 1], axis=1) * 1000
        dr = _rot_deg(F.rot[f - 1], F.rot[f])
        jump = [i for i in range(len(F.names)) if dp[i] > jump_mm or dr[i] > jump_deg]
        if jump:
            touched = set()
            for g in range(max(0, f - cause_frames), f + 1):
                touched |= {pc for _, pc in F.contacts[g]}
            caused = {i for i in jump if F.names[i] in touched}
            for i in jump:          # a piece that was ALREADY moving (rocking / sliding after a release, rolling after a knock) is physics: a restore
                for g in range(max(1, f - 3), f):      # snaps a STILL piece, so a piece with motion in the 3 frames before is not a teleport
                    if np.linalg.norm(F.pos[g, i] - F.pos[g - 1, i]) * 1000 > 0.4 or _rot_deg(F.rot[g - 1], F.rot[g])[i] > 1.0:
                        caused.add(i)
                        break
            for _ in range(2):                                   # a piece knocked by a moved piece is caused too (chain through piece-piece contact over the same window)
                nm = {F.names[i] for i in caused} | touched
                for g in range(max(0, f - cause_frames), f + 1):
                    for pr in F.pp[g]:
                        a, b = tuple(pr)
                        for x, y in ((a, b), (b, a)):
                            if x in nm and y in F.names:
                                caused.add(F.names.index(y))
            bad = [F.names[i] for i in jump if i not in caused]
            if len(bad) == 1:
                ib = F.names.index(bad[0])
                if dp[ib] <= 5.0 and dr[ib] <= 6.0:             # ONE piece, small: physics (a tall K/Q/N rocking or tipping seconds after it was set down), not a restore
                    V.append(Violation("SETTLE", ply_of(f + offset), f + offset, f"{tag}{bad[0]} shifted {dp[ib]:.1f} mm, {dr[ib]:.1f} deg between frames {f - 1} and {f} at rest (settling)", "warning"))
                    bad = []
            if bad:
                V.append(Violation("TELEPORT", ply_of(f + offset), f + offset,
                                   f"{tag}{len(bad)} piece(s) jumped without contact between frames {f - 1} and {f}: {', '.join(bad[:6])} "
                                   f"(max {dp.max():.1f} mm, {dr.max():.1f} deg){' = state-restore signature' if len(bad) > 1 else ''}"))
        da = np.abs(F.armq[f] - F.armq[f - 1]).max(axis=1)
        for k in range(len(da)):
            if da[k] > arm_rad:
                V.append(Violation("TELEPORT", ply_of(f + offset), f + offset, f"{tag}arm {k} joints jumped {da[k]:.2f} rad between frames {f - 1} and {f}"))
    return V


def _cat_frames(parts):
    G = Frames(names=parts[0].names, contacts=[], btn=[], pp=[])
    for P in parts:
        G.contacts += P.contacts
        G.btn += P.btn
        G.pp += P.pp
    for a in ("depth", "tcp", "pos", "up", "rot", "armq"):
        setattr(G, a, np.concatenate([getattr(P, a) for P in parts]))
    return G


def _slice_frames(F, a, b):
    G = Frames(names=F.names, contacts=F.contacts[a:b], btn=F.btn[a:b], pp=F.pp[a:b])
    for k in ("depth", "tcp", "pos", "up", "rot", "armq"):
        setattr(G, k, getattr(F, k)[a:b])
    return G


def check_hover(F, L, dt, ply_of, hover_mm=60.0, hover_dwell_s=0.5, info=None, margin=0.015):
    """Clock hover (6.2.3): an arm's TCP over the clock footprint (+margin) and within hover_mm of the button top. A visit with no
    press longer than hover_dwell_s is a violation; staying > 1.5 s after a press is a warning ("keep his/her finger on the clock")."""
    V = []
    hx, hy = L.clock_half_extents()
    cc = np.asarray(L.clock_center, float)
    top = L.button_top
    for k in range(F.tcp.shape[1]):
        rel = F.tcp[:, k, :2] - cc
        inside = (np.abs(rel[:, 0]) <= hx + margin) & (np.abs(rel[:, 1]) <= hy + margin) & (F.tcp[:, k, 2] - top <= hover_mm / 1000.0)
        for a, b in _intervals([int(f) for f in np.nonzero(inside)[0]], 2):
            pressed = [f for f in range(a, b + 1) if (F.depth[f] >= 0.7 * L.button_travel).any()]
            if not pressed:
                dwell = (b - a + 1) * dt
                if dwell >= hover_dwell_s:
                    V.append(Violation("CLOCK_HOVER", ply_of(a), a, f"arm {k} TCP within {hover_mm:.0f} mm above the clock for {dwell:.1f} s with no press"))
                if info is not None:
                    info["hover_s"] += dwell
            else:
                after = (b - pressed[-1]) * dt
                if after >= 1.5:
                    V.append(Violation("CLOCK_HOVER", ply_of(a), pressed[-1], f"arm {k} stayed {after:.1f} s over the clock after pressing", "warning"))
    return V


def check_clock(clock_events, plies):
    """The working clock's own record (`clock.ChessClock.events`, saved as `clock_events` in the trace): one dict per button-contact episode,
    {t, side, registered, effect ('switch' | 'ignored (not this side's turn)'), running_side, t_press}. plies: [(ply, mover_is_white)] of the plies
    that were carried out, in order. The k-th switch must be made by the side that moved in ply k (6.2.1); an episode that registered nowhere
    (touch without a press) is a warning (6.2.3); an ignored press is the wrong button or a second press for the same move (6.2.1, 6.2.4).
    Episodes are attributed to the ply whose switch they precede."""
    V = []
    sw = [e for e in clock_events if e.get("registered") and e.get("effect") == "switch"]
    for k, (ply, white) in enumerate(plies):
        if k >= len(sw):
            V.append(Violation("NO_PRESS", ply, None, "the clock never switched after this move (no registered press in the clock's record)"))
        elif sw[k]["side"] != ("w" if white else "b"):
            V.append(Violation("PRESS_WRONG_BUTTON", ply, None, f"the clock switched by pressing button {sw[k]['side']}, the mover was {'white' if white else 'black'}"))
    if len(sw) > len(plies):
        V.append(Violation("MULTI_PRESS", plies[-1][0] if plies else -1, None, f"{len(sw)} clock switches for {len(plies)} moves"))
    tp = [e.get("t_press", e["t"]) for e in sw]
    for e in clock_events:
        k = sum(x <= e["t"] + 1e-9 for x in tp if e not in sw)              # number of switches before this episode -> the ply it belongs to
        ply = plies[min(k, len(plies) - 1)][0] if plies else -1
        if e in sw:
            continue
        if not e.get("registered"):
            V.append(Violation("CLOCK_TOUCH", ply, None, f"t={e['t']:.1f}s: contact with button {e['side']} (max depth {e.get('max_depth_mm', 0):.1f} mm) that did not register a press", "warning"))
        elif k > 0 and sw[k - 1]["side"] == e["side"]:               # the button that just switched is pressed again: a second press for that move
            V.append(Violation("MULTI_PRESS", plies[min(k - 1, len(plies) - 1)][0], None, f"t={e['t']:.1f}s: second press of button {e['side']} for the same move (ignored by the clock)"))
        else:
            V.append(Violation("PRESS_WRONG_BUTTON", ply, None, f"t={e['t']:.1f}s: pressed the opponent's button {e['side']} ({e.get('effect')})"))
    return V


def audit_clock_summary(clock, n_ok_plies):
    """Same checks from the `clock` summary of a play_game _log.json (counts only, no times): usable on logs without a trace."""
    V = []
    if clock.get("ignored"):
        V.append(Violation("MULTI_PRESS", -1, None, f"{clock['ignored']} press(es) ignored by the clock (wrong button or second press)"))
    if clock.get("missed"):
        V.append(Violation("CLOCK_TOUCH", -1, None, f"{clock['missed']} button contact(s) that never registered a press", "warning"))
    if clock.get("switches") is not None and clock["switches"] != n_ok_plies:
        V.append(Violation("NO_PRESS" if clock["switches"] < n_ok_plies else "MULTI_PRESS", -1, None, f"{clock['switches']} clock switches for {n_ok_plies} completed moves"))
    return V


def _ply_of(plies, segs, f):
    for ply, f0, f1, *_ in segs:
        if f0 <= f < f1:
            return ply
    return -1


# ====================================================================================================================
# log-only audit (eval .jsonl or play_game _log.json): only the planner's per-ply `timeline` / `events` are available
# ====================================================================================================================
def audit_log(plies: list, white_first=True, clock=False):
    """plies: list of dicts with kind, ok, timeline [(label, t)], optional events. Checks what a timeline can show:
    press after the last release, exactly one press for ok moves, number of grasps plausible, adjust announced.
    Castling ORDER cannot be seen from a timeline (no piece identity): reported as a warning unless `events` are present."""
    V = []
    for i, r in enumerate(plies):
        ply = r.get("ply", i + 1)
        nre = r.get("retries_used", r.get("retries", 0)) or 0
        rest = r.get("state_restores", nre if nre else 0)      # legacy logs carry no `state_restores`: every retry was a simulator state restore
        if rest:
            V.append(Violation("TELEPORT", ply, None, f"{rest} simulator state restore(s) for this move ({nre} retries; legacy log without `state_restores`)" if "state_restores" not in r
                               else f"{rest} simulator state restore(s) for this move"))
        if r.get("touches"):                                   # touch metric from the run (MuJoCo contacts, arm/gripper vs a piece that was not being handled)
            V.append(Violation("UNTOUCHED_CONTACT", ply, None, f"arm touched {r['touches']} (ticks per piece)"))
        for n_, mm_ in (r.get("drag") or {}).items():
            V.append(Violation("DISPLACED", ply, None, f"{n_} moved {mm_} mm after its release, before it was grasped again (dragged by the arm; gate 0.5 mm)"))
        if (r.get("nontarget_max_disp_mm") or 0.0) > 0.5:
            V.append(Violation("DISPLACED", ply, None, f"a non-target piece moved {r['nontarget_max_disp_mm']:.1f} mm (gate 0.5 mm)"))
        tl = r.get("timeline") or []
        kind = r.get("kind", "normal")
        evs = r.get("events")
        if r.get("paused") or r.get("phase") == "paused_7.4":
            # the planner stopped after a failed attempt because it displaced / toppled a piece it cannot restore itself (7.4.1-7.4.2): it must
            # have announced it, and a paused (unfinished) move has no press and no castle-order obligation
            if evs is not None and not any(e["type"] == "announce" for e in evs):
                V.append(Violation("DISPLACED_UNANNOUNCED", ply, None, "paused_7.4 without an announce event (the displaced piece was not announced)"))
            continue
        if evs:
            white = ("w" == (evs[0].get("piece") or "w_")[0]) if evs else True
            mover = next((e["piece"] for e in evs if e["type"] == "grasp"), None)
            if mover and kind == "castle" and mover.split("_")[1] != "K":
                if min((e.get("attempt") or 0) for e in evs) > 0:
                    # a retry continues from the true state: the king may already have been moved by an earlier attempt whose events this log
                    # does not keep (the trace npz has them: audit it with the trace)
                    V.append(Violation("CASTLE_ORDER", ply, evs[0]["frame"], f"first logged grasp was {mover} in attempt {evs[0].get('attempt')}; earlier attempts' events are not in this log (king-first unverifiable, check the trace)", "warning"))
                else:
                    V.append(Violation("CASTLE_ORDER", ply, evs[0]["frame"], f"first grasp was {mover}, not the king"))
            rel = [e["frame"] for e in evs if e["type"] == "release"]
            pr = [e["frame"] for e in evs if e["type"] == "press"]
            if clock and r.get("ok") and not pr:
                V.append(Violation("NO_PRESS", ply, None, "no press event"))
            if clock and pr and rel and pr[0] <= max(rel):
                V.append(Violation("PRESS_BEFORE_RELEASE", ply, pr[0], "press at or before the last release"))
            ann = [e for e in evs if e["type"] == "announce"]
            for e in evs:
                if e["type"] == "adjust" and not any(a["frame"] <= e["frame"] and a["piece"] == e["piece"] for a in ann):
                    V.append(Violation("ADJUST_NO_ANNOUNCE", ply, e["frame"], f"adjust of {e['piece']} not announced"))
            continue
        labels = [a for a, _ in tl]
        if clock and r.get("ok", True):
            if "pressed" not in labels:
                V.append(Violation("NO_PRESS", ply, None, "timeline has no 'pressed'"))
            else:
                tp = max(t for a, t in tl if a == "pressed")
                tr_ = [t for a, t in tl if a == "released"]
                if tr_ and tp <= max(tr_):
                    V.append(Violation("PRESS_BEFORE_RELEASE", ply, None, "'pressed' not after the last 'released'"))
            if labels.count("pressed") > 1:
                V.append(Violation("MULTI_PRESS", ply, None, "more than one press"))
        if kind == "castle":
            V.append(Violation("CASTLE_ORDER", ply, None, "UNVERIFIABLE: this log has no piece identity (no events); regenerate with the event-logging planner", "warning"))
        for a in r.get("adjusts", []) or []:
            if a.get("adjusted"):
                V.append(Violation("ADJUST_NO_ANNOUNCE", ply, None, f"adjust on {a.get('sq')} in a log without announce events", "warning"))
    return V


def _load_log(path):
    if str(path).endswith(".jsonl"):
        return [json.loads(l) for l in open(path) if l.strip()]
    d = json.load(open(path))
    return (d["plies"] if "plies" in d else [d]) if isinstance(d, dict) else d


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("trace", nargs="?")
    ap.add_argument("--log")
    ap.add_argument("--log-only")
    ap.add_argument("--hover-mm", type=float, default=60.0)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    V, info = [], {}
    if a.log_only:
        raw = json.load(open(a.log_only)) if str(a.log_only).endswith(".json") else None
        V = audit_log(_load_log(a.log_only), clock=bool(isinstance(raw, dict) and raw.get("clock")))
        if isinstance(raw, dict) and raw.get("clock"):
            V += audit_clock_summary(raw["clock"], sum(1 for r in _load_log(a.log_only) if r.get("ok") and not r.get("paused")))
        info = dict(plies=len(_load_log(a.log_only)))
        name = a.log_only
    else:
        V, info = audit_trace(a.trace, a.log, hover_mm=a.hover_mm)
        if a.log:
            raw = json.load(open(a.log))
            V += audit_log(_load_log(a.log), clock=bool(isinstance(raw, dict) and raw.get("clock")))
            if isinstance(raw, dict) and raw.get("clock") and "clock_episodes" not in info:
                V += audit_clock_summary(raw["clock"], sum(1 for r in _load_log(a.log) if r.get("ok") and not r.get("paused")))
        name = a.trace
    if a.json:
        print(json.dumps(dict(file=name, info=info, violations=[v.__dict__ | dict(article=v.article) for v in V]), default=str))
    else:
        print(f"== {name}\n   {info}")
        for v in V:
            print("  ", v)
        nv = sum(v.severity == "violation" for v in V)
        print(f"   {nv} violations, {len(V) - nv} warnings")
    return 1 if any(v.severity == "violation" for v in V) else 0


if __name__ == "__main__":
    sys.exit(main())
