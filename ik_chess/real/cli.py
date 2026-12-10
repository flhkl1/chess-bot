"""Command line. Run from the repo root:

    PY=.venv/bin/python
    $PY ik_chess/real/run.py <command> [options]

Commands (default is ALWAYS a dry run: plan only, no hardware is opened):
  selfcheck       units round trip, limits, config sanity (no hardware)
  plan            plan one move on the twin and print it                 --fen F --move e7e5
  hover-test      hover over squares (all 64 by default), never descending   [--execute]
  move            one robot move                                         --fen F --move e7e5 [--hover | --execute]
  relocate        find the piece with the cameras, move it to a square   --to a2 [--from d5] [--piece queen|Q|q] [--execute]
  game            play a whole game against a human                      [--hover | --execute] [--engine stockfish]
  read-board      cameras only, the arm is never connected: the overhead camera read against the expected position
  replay          replay a recorded game, the robot playing both sides   --game N [--from-ply K] [--max-plies M] [--execute]
  play            you play White on the board, the robot Black (Stockfish); Enter hands the turn over,
                  the overhead camera reads your move            [--execute] [--elo 1500] [--fen F]
  touch           touch-verify and refine board_model.json               [--execute]
  fk              hand-guide the arm, record tip positions to a CSV (extrinsics)
  teach           teach graveyard tray positions         [--execute]
  handeye-capture hand-guide the arm and record wrist views              (torque OFF: you hold the arm)
  handeye-solve   solve and verify the wrist hand-eye
Safety flags: --slow (time x4), --execute (real arm; asks you to type a confirmation), --hover (move above the squares,
never descend or grasp), --robot-color black|white. Space / Esc / q or Ctrl-C = e-stop while the arm moves.
"""
from __future__ import annotations

import argparse
import contextlib

import numpy as np
import json
import time
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")

from . import paths  # noqa: E402,F401
from .boardlayout import default_board_model, load_model  # noqa: E402
from .config import Config  # noqa: E402
from .session import DRY, FULL, HOVER, Session  # noqa: E402

CONFIRM = "MOVE THE ARM"


def common(p):
    p.add_argument("--config", default=None, help="calib/ik_real.json")
    p.add_argument("--board-model", default=None)
    p.add_argument("--robot-color", choices=["black", "white"], default=None)
    p.add_argument("--slow", action="store_true", help="time x4: joint speed at most 25 %% of the planner's")
    p.add_argument("--execute", action="store_true", help="REAL ARM. Asks for a typed confirmation.")
    p.add_argument("--hover", action="store_true", help="REAL ARM above the squares only: no descent, no grasp")
    p.add_argument("--port", default=None)
    p.add_argument("--record", default=None, metavar="DIR", help="save camera streams + joint log for the demo video")
    p.add_argument("--no-cameras", action="store_true")
    p.add_argument("--cameras-only", action="store_true", help="dry run WITH the cameras open (no arm, no serial port): the board is really read")
    p.add_argument("--no-recogniser", action="store_true", help="read the human move by image differencing + keyboard only")
    p.add_argument("--allow-nominal-board", action="store_true", help="dry-run only: use the nominal board")
    p.add_argument("--wrist-check", choices=["warn", "strict"], default=None,
                   help="before the first move of a LIVE session: the 5-pose wrist camera calib check (scripts/long_arm/wrist_calib.py, #602); warn = print FAIL and go on")


def load(args):
    cfg = Config.load(args.config)
    if args.robot_color:
        cfg.robot_color = args.robot_color
    if args.port:
        cfg.port = args.port
    if args.record:
        cfg.record_dir = args.record
    bmp = Path(args.board_model or cfg.board_model)
    if bmp.exists():
        bm = load_model(bmp)
    else:
        if args.execute or args.hover or not args.allow_nominal_board:
            sys.exit(f"{bmp} not found. Measure the board first (docs/board_geometry.md). For a dry run of the planner "
                     f"only, add --allow-nominal-board.")
        print("WARNING: using the NOMINAL board (not measured); dry-run only")
        bm = default_board_model()
    return cfg, bm


def banner(mode, scale):
    print("\n" + "=" * 70)
    print(f" REAL ARM MODE: {mode}   speed x{scale:g}")
    print(" * Hand on the power switch. Space / Esc / q or Ctrl-C = e-stop (the arm HOLDS its pose).")
    print(" * Cutting power makes the arm FALL: support it with the other hand.")
    print(" * Board clear of hands and cables. Camera views clear.")
    print("=" * 70)


def confirm_real(mode, scale):
    banner(mode, scale)
    if input(f"Type {CONFIRM!r} to continue: ").strip() != CONFIRM:
        sys.exit("not confirmed; nothing was moved")


def adopt_measured_rest(cfg, q, out=print):
    """A resting arm within cfg.adopt_rest_deg of the stored parking pose (home_q_deg) parks where it IS for this run:
    the planner leaves from, and returns to, the measured rest instead of first snapping onto the stored pose. The
    snap pushed joints that rest on a stop INTO it: 2026-11-21 17:55 the elbow rested 4.2 deg short of the stored
    pose, was driven toward it, stayed put, and the cross-track check aborted at 10 mm (the pre-merge replayer had no
    such check and would have kept pushing the elbow against whatever held it). Farther away (an aborted run's pose)
    the session goes home first instead (Session.plan_to_rest)."""
    if cfg.home_q_deg is None or q is None:
        return
    h = np.radians(np.asarray(cfg.home_q_deg, float))
    off = np.abs(np.asarray(q, float)[:5] - h[:5])
    if 0.02 < off.max() <= np.radians(cfg.adopt_rest_deg):
        cfg.home_q_deg = [float(x) for x in np.degrees(np.r_[np.asarray(q, float)[:5], h[5]])]
        worst = ["pan", "lift", "elbow", "flex", "roll"][int(off.argmax())]
        out(f"parking pose for this run: where the arm rests now ({np.degrees(off.max()):.1f} deg from the stored one, "
            f"{worst}); no snap onto the stored pose")


def build(args, need_arm=False) -> Session:
    cfg, bm = load(args)
    mode = HOVER if args.hover else (FULL if args.execute else DRY)
    if args.hover and args.execute:
        sys.exit("--hover and --execute are exclusive (hover never descends)")
    if need_arm and mode == DRY:
        mode = FULL if args.execute else DRY
    driver = rig = rec = hw = cam_model = None
    if mode != DRY:
        if cfg.confirm_real:
            confirm_real(mode, min(cfg.time_scale, 0.25) if args.slow else cfg.time_scale)
        else:                    # this rig: --execute is the go-ahead (Jack, 2026-11-21); still show the e-stop keys
            banner(mode, min(cfg.time_scale, 0.25) if args.slow else cfg.time_scale)
        from .driver import LeRobotDriver, Units
        units = Units.from_config(cfg)
        hw = units.joint_limits_rad()
        driver = LeRobotDriver(cfg, units)
        driver.connect()
        adopt_measured_rest(cfg, driver.read_q(), print)
        if not args.no_cameras:
            from .cameras import open_rig
            rig = open_rig(cfg)
        from .recorder import Recorder          # always record in real modes: an abort leaves joints.jsonl behind
        rec = Recorder(cfg.record_dir or "runs", rig, cfg.record_fps, driver=driver)
        print(f"recording to {rec.dir}")
    if mode == DRY and getattr(args, "cameras_only", False):
        from .cameras import open_rig
        rig = open_rig(cfg)
    ext = Path(cfg.extrinsics_overhead)
    if ext.exists():
        from board_geometry import Camera
        d = json.loads(ext.read_text())
        d = next(c for c in d if c.get("name") == "overhead") if isinstance(d, list) else d
        cam_model = Camera.from_dict(d)
    mount = None
    if Path(cfg.hand_eye).exists():
        from .handeye import load_mount
        mount = load_mount(cfg.hand_eye)
    recog = None
    if cam_model is not None and cfg.use_recogniser and not getattr(args, "no_recogniser", False) and mode != DRY:
        try:
            from .recogniser import PieceRecogniser
            recog = PieceRecogniser.from_config(cfg)
        except Exception as e:      # missing checkpoint / torch: fall back to image differencing + keyboard
            print(f"piece recogniser unavailable ({e}); using image differencing + keyboard confirmation")
    s = Session(cfg, bm, mode, args.slow, driver, rig, rec, hw_limits=hw, overhead_cam_model=cam_model, wrist_mount=mount,
                recogniser=recog)
    if ext.exists() and isinstance(json.loads(ext.read_text()), list):     # every other posed fixed camera checks the moves too (Session.verify)
        from board_geometry import Camera
        for c in json.loads(ext.read_text()):
            if c.get("name") not in (None, "overhead"):
                s.add_view(c["name"], Camera.from_dict(c), bm)
    return s


def cmd_selfcheck(args):
    import numpy as np
    cfg, bm = load(args)
    from .boardlayout import check_orientation
    check_orientation(bm, cfg.robot_color)
    print(f"board: square {bm.square_mm:.2f} mm, robot plays {cfg.robot_color}, method {bm.method}")
    try:
        from .driver import Units
        u = Units(None, None)
        q = np.array([0.1, -0.5, 0.8, 0.6, 0.2, 0.5])
        err = np.abs(u.from_lerobot(u.to_lerobot(q)) - q).max()
        print(f"units round trip max error {err:.2e} rad")
    except Exception as e:
        print(f"units check skipped: {e}")
    s = Session(cfg, bm, DRY, out=print)
    print("ready pose (deg):", [round(float(v), 1) for v in np.degrees(s.ready)])
    from .preflight_checks import calibration_files, hardware_check
    problems, lines = calibration_files(cfg)
    print("calibration files:"); print("\n".join(lines))
    if not getattr(args, "hardware", False) and problems:      # a dry selfcheck (CI, a laptop without the YOLO weights) only reports; the real-robot stage 1 (--hardware) refuses
        print("WARNING (fatal with --hardware): " + "; ".join(problems))
        problems = []
    if getattr(args, "hardware", False):
        # READ-ONLY: opens the serial port and reads registers. No goal, no torque write, no configure(); torque is left as found.
        from .driver import LeRobotDriver, Units
        bus = LeRobotDriver(cfg, Units.from_config(cfg)).robot.bus
        bus.connect()
        try:
            p2, l2 = hardware_check(bus, cfg)
        finally:
            bus.disconnect(disable_torque=False)
        print("servos (read-only):"); print("\n".join(l2))
        problems += p2
    if problems:
        sys.exit("selfcheck FAILED:\n  " + "\n  ".join(problems))
    print("selfcheck OK" + ("" if getattr(args, "hardware", False) else " (no hardware read: add --hardware)"))


def cmd_read_board(args):
    """Cameras only, the arm is never connected: read the overhead camera and show it against the expected position."""
    import chess
    args.cameras_only = True
    s = build(args)
    try:
        from .board_reader import make_reader
        cam = s.rig.get("overhead")
        if cam is None:
            sys.exit("no overhead camera (cfg.cam_overhead)")
        reader = make_reader(s.cfg, cam, Path(args.save) if args.save else None)
        board = chess.Board(args.fen)
        seen = reader.read()
        seen = reader.more(seen)
        reader.calibrate(board, seen)
        from .preflight_checks import describe_read
        problems, lines = describe_read(board, seen, reader)
        print("\n".join(lines))
        if problems:
            sys.exit("board read DISAGREES with the expected position:\n  " + "\n  ".join(problems))
        print("board read matches the expected position")
    finally:
        s.close()


def cmd_plan(args):
    import chess
    s = build(args)
    board = chess.Board(args.fen)
    mv = board.parse_san(args.move) if not _is_uci(args.move) else chess.Move.from_uci(args.move)
    rep = s.robot_move(board, mv)
    if args.save and rep.plan is not None:
        import numpy as np
        np.save(args.save, rep.plan.traj)


def _is_uci(t):
    return len(t) in (4, 5) and t[0] in "abcdefgh" and t[1] in "12345678" and t[2] in "abcdefgh" and t[3] in "12345678"


def cmd_move(args):
    import chess
    s = build(args)
    try:
        board = chess.Board(args.fen)
        mv = chess.Move.from_uci(args.move) if _is_uci(args.move) else board.parse_san(args.move)
        rep = s.robot_move(board, mv)
        print("result:", rep.note or ("planned only" if not rep.executed else "executed"), "verified:", rep.verified)
        after = board.copy()
        after.push(mv)
        s.finish(after)
    finally:
        s.close()


def cmd_table_place(args):
    """2026-12-03: set the board up from the table: pick --piece standing on the table at --xy (mm, arm frame) and put it on --to."""
    import chess
    import numpy as np
    s = build(args)
    try:
        board = chess.Board(args.fen)
        xy = np.array([float(v) for v in args.xy.split(",")]) / 1000.0
        table = []
        if args.table:
            for lt, x, y in json.loads(Path(args.table).read_text()):
                table.append((lt, (float(x) / 1000.0, float(y) / 1000.0)))
        plan = s.place_from_table(board, args.piece, xy, args.to, table)
        print("result:", "planned" if plan.ok else f"FAILED: {plan.why}", f"({plan.summary()})")
        if plan.ok:
            board.set_piece_at(chess.parse_square(args.to), chess.Piece.from_symbol(args.piece))
            print("board now:", board.fen())
        s.finish(board)
    finally:
        s.close()


def cmd_setup_board(args):
    """2026-12-03: set the starting position up from the pieces on the table (setup_board.py); the inventory file is rewritten after each piece."""
    from . import setup_board as SB
    s = build(args)
    try:
        only = args.only.split(",") if args.only else None
        inv = SB.run(s, args.inventory, args.max, survey=args.survey, only=only)
        print("inventory:", args.inventory, "| placed:", sum(1 for e in inv.values() if e.get("done")), "of", len(inv))
        s.finish(SB.board_of(inv))
    finally:
        s.close()


def cmd_lift(args):
    """2026-12-03: lift the TCP straight up --mm from where the arm stands, the jaw locked as it is, and stay there (a test of what the jaw
    holds after a grasp check; the wrist frame is saved in the run folder). Never goes home: run `move`/`setup-board` or finish later."""
    import cv2
    import numpy as np
    s = build(args)
    try:
        q = s.q_now()
        up = s.twin.plan_tcp_jog(q, np.asarray(s.twin.tcp_of(q[:5]), float) + np.array([0.0, 0.0, args.mm / 1000.0]))
        s.execute(up, lock=q[5])
        import time
        time.sleep(0.8)
        for v in ("wrist", "diagonal", "overhead"):
            if v in s.rig and s.rec is not None:
                cv2.imwrite(str(s.rec.dir / f"after_lift_{v}.jpg"), cv2.cvtColor(s.rig[v].latest(), cv2.COLOR_RGB2BGR))
        print("lifted", args.mm, "mm; jaw", round(float(np.degrees(s.q_now()[5])), 1), "deg; frames in", s.rec.dir if s.rec else "-")
    finally:
        s.close()


def cmd_probe(args):
    """2026-12-03: touch-off with the closed jaw (1 mm steps, Session.probe_surface) at board squares and table spots: where the real surfaces
    stand in the arm frame (the twin carried the table along the board plane's 1.4 deg tilt; one place stalled 6 mm above its plan).
    --spots "e6,d4,-100:250,0:250" = squares, or x:y (mm, arm frame) on the table. Results: probes.json + `probe` events in the run folder."""
    import chess
    import numpy as np
    s = build(args)
    out = []
    try:
        board = chess.Board(args.fen)
        tw = s.twin
        if not s.at_home():
            s.open_jaw_here()
        s.snap_home(board)
        s.go_ready(board)
        s.set_jaw_here(args.jaw_deg)
        first = True
        for spot in [v.strip() for v in args.spots.split(",") if v.strip()]:
            if ":" in spot:
                xy = np.array([float(v) for v in spot.split(":")]) / 1000.0
                z_t, z_f = s.table_z(xy), float(tw.L.table_top)     # the table along the board plane's tilt (the twin) / level in the arm frame
                z_hi, z_lo = max(z_t, z_f), min(z_t, z_f)
            else:
                xy = np.asarray(tw.L.square_xy(spot), float)
                z_hi = z_lo = float(tw.from_scene(np.r_[xy, tw.L.top_at(xy)])[2])
            # the TCP meets a surface at about surface + 6.3 mm if the twin's fingers are right, about surface - 4.6 mm if the kinematic fit's tool
            # length is (2026-12-04: the first probe met e6 with the TCP 2 mm under the board model): the probe covers both
            z_hi, z_lo = z_hi + 0.0063, z_lo - 0.0046
            try:
                r = s.probe_surface(board, xy, z_hi, z_lo, first=first)
            except Exception as ex:                                  # noqa: BLE001  (a refused plan: the next spot)
                if "abort" in type(ex).__name__.lower():
                    raise
                r = {"xy_mm": [round(float(v) * 1000, 1) for v in xy], "z_tcp": None, "why": f"{type(ex).__name__}: {ex}"}
                s.out(f"  probe {spot}: {r['why']}")
            first = False
            r["spot"] = spot
            out.append(r)
            if s.rec is not None:
                (s.rec.dir / "probes.json").write_text(json.dumps(out, indent=1))
        s.finish(board)
    finally:
        s.close()


def cmd_board_look(args):
    """2026-12-04: look at the piece on --square from two heights with the wrist camera (Session.board_look) and say where it stands; the arm
    goes home after. Frames and the difference image are kept in the run folder."""
    import chess
    s = build(args)
    try:
        board = chess.Board(args.fen)
        pc = board.piece_at(chess.parse_square(args.square))
        if pc is None:
            sys.exit(f"no piece on {args.square} in {args.fen}")
        s.go_ready(board)
        xy, info = s.board_look(board, args.square, chess.piece_name(pc.piece_type))
        print("board look:", args.square, xy, {k: v for k, v in info.items() if k != "square"})
        s.finish(board)
    finally:
        s.close()


def cmd_to_table(args):
    """2026-12-03: pick the piece on --from and set it on the table at --xy (mm, arm frame): a capture or a staging place."""
    import chess
    import numpy as np
    s = build(args)
    try:
        board = chess.Board(args.fen)
        xy = np.array([float(v) for v in args.xy.split(",")]) / 1000.0
        table = []
        if args.table:
            for lt, x, y in json.loads(Path(args.table).read_text()):
                table.append((lt, (float(x) / 1000.0, float(y) / 1000.0)))
        plan = s.place_on_table(board, args.frm, xy, table)
        print("result:", "planned" if plan.ok else f"FAILED: {plan.why}", f"({plan.summary()})")
        if plan.ok:
            board.remove_piece_at(chess.parse_square(args.frm))
            print("board now:", board.fen())
        s.finish(board)
    finally:
        s.close()


def _parse_piece(text):
    """'queen' / 'white queen' / 'black pawn' / a FEN letter ('Q' white queen, 'q' black queen) -> (type, colour|None)."""
    if not text:
        return None, None
    names = {"p": "pawn", "n": "knight", "b": "bishop", "r": "rook", "q": "queen", "k": "king"}
    t = text.strip()
    if len(t) == 1 and t.lower() in names:
        return names[t.lower()], "white" if t.isupper() else "black"
    words = t.lower().replace("_", " ").split()
    colour = next((w for w in words if w in ("white", "black")), None)
    typ = next((w for w in words if w in names.values()), None)
    if typ is None:
        sys.exit(f"--piece {text!r}: use pawn, knight, bishop, rook, queen or king (optionally 'white'/'black'), or a FEN letter")
    return typ, colour


def cmd_relocate(args):
    """Find a piece on the board with the two fixed cameras (YOLO boxes + the measured piece sizes, yolo_pieces.py)
    and move it to --to, grasping it where it actually stands (not at the square centre)."""
    import time
    import chess
    import cv2
    import numpy as np
    from .find_pieces import VIEWS, grab
    from .yolo_pieces import PieceFinder
    cfg, _ = load(args)
    out = Path("runs") / f"relocate_{time.strftime('%Y%m%d_%H%M%S')}"
    if args.frames:
        src = Path(args.frames)
    else:
        grab(cfg, out)          # before the session opens the cameras for recording
        src = out
    pf = PieceFinder(cfg)
    pieces, dets = pf.find({v: cv2.imread(str(src / f"{v}.jpg")) for v in VIEWS})
    out.mkdir(parents=True, exist_ok=True)
    (out / "pieces.json").write_text(json.dumps(pieces, indent=1))
    pf.overlay({v: cv2.imread(str(src / f"{v}.jpg")) for v in VIEWS}, pieces, dets, out)
    for p in pieces:
        print(f"found {p['colour']} {p['piece']} on {p['square']}, {abs(p['offset_mm'][0]):.1f} / {abs(p['offset_mm'][1]):.1f} mm "
              f"off the square centre (YOLO side camera: {p['yolo']['diagonal'][0]} {p['yolo']['diagonal'][1]})")
    want_type, want_colour = _parse_piece(args.piece)
    for flag, sq in (("--to", args.to), ("--from", args.frm)):  # a typo fails here, before anything moves
        if sq is not None and sq not in chess.SQUARE_NAMES:
            sys.exit(f"{flag} {sq!r} is not a square (a1 .. h8)")
    cand = [p for p in pieces if args.frm in (None, p["square"]) and want_type in (None, p["piece"])
            and want_colour in (None, p["colour"])]
    if len(cand) == 1:
        p = cand[0]
    elif not cand and args.frm and want_type:
        # the user named the square AND the piece: trust them over the detector (it can misname a piece, e.g. B for
        # the queen at 15:17); grasp where the cameras saw something on that square, else at the square centre
        on_sq = [q for q in pieces if q["square"] == args.frm]
        if on_sq:
            p = dict(on_sq[0], piece=want_type, colour=want_colour or on_sq[0]["colour"])
            print(f"the cameras call the piece on {args.frm} a {on_sq[0]['colour']} {on_sq[0]['piece']}; "
                  f"moving it as a {p['colour']} {want_type} (--piece)")
        else:
            c = pf.L.square_xy(args.frm) * 1000.0
            p = dict(square=args.frm, piece=want_type, colour=want_colour or "white", centre_mm=[float(c[0]), float(c[1])])
            print(f"WARNING: the cameras found nothing on {args.frm}: grasping a {p['colour']} {want_type} at the square "
                  "centre (no measured offset)")
    else:
        what = " ".join(x for x in (want_colour, want_type) if x) or "piece"
        sys.exit(f"{len(cand)} {what}s match{' on ' + args.frm if args.frm else ''} (found: "
                 f"{', '.join(q['colour'] + ' ' + q['piece'] + ' ' + q['square'] for q in pieces) or 'nothing'}); "
                 f"overlays in {out}. Name it with --from SQUARE (and --piece TYPE if the cameras misname it).")
    frm, to = chess.parse_square(p["square"]), chess.parse_square(args.to)
    if frm == to:
        sys.exit(f"the {p['piece']} is already on {args.to}")
    colour = chess.WHITE if p["colour"] == "white" else chess.BLACK
    piece = chess.Piece(chess.PIECE_NAMES.index(p["piece"]), colour)
    board = chess.Board(None)
    board.set_piece_at(frm, piece)
    board.turn = colour
    offsets = {p["square"]: np.array(p["centre_mm"], float) / 1000.0}
    s = build(args)
    try:
        looked = False
        if s.mode == FULL and not args.no_wrist:          # recentre on the piece with the wrist camera first
            looked = True
            xy_w = s.wrist_recenter(board, p["square"], offsets[p["square"]], p["piece"])
            if xy_w is not None:
                offsets = {p["square"]: np.asarray(xy_w, float)}
        rep = s.robot_move(board, chess.Move(frm, to), offsets, from_here=looked)
        print("result:", rep.note or ("planned only" if not rep.executed else "executed"), "verified:", rep.verified)
        after = chess.Board(None)
        after.set_piece_at(to, piece)
        s.finish(after)
    finally:
        s.close()


def cmd_hover(args):
    import chess
    args.hover = args.execute
    args.execute = False
    s = build(args)
    sqs = ([f + str(r) for r in range(1, 9) for f in "abcdefgh"] if args.squares == "all" else args.squares.split(","))
    if args.serpentine:
        sqs = [sq for r in range(1, 9) for sq in sorted([f + str(r) for f in "abcdefgh"], reverse=bool(r % 2 == 0))]
    try:
        b = chess.Board()
        s.go_ready(b)
        s.hover_squares(b, sqs, args.height, args.empty_board)
        s.finish(b)
    finally:
        s.close()



def cmd_calibrate(args):
    """The standard calibration procedure (ik_chess/real/calibrate.py, docs/CALIBRATION.md)."""
    from .calibrate import Journal, run as calib_run
    args.hover = False
    try:
        s = build(args)
    except Exception as e:                       # noqa: BLE001  (say why in the session, where an agent watches)
        msg = str(e)
        hint = ""
        if "Missing motor IDs" in msg:
            hint = " The arm's servos do not answer: switch on the arm's 12 V power (and check the servo cable at the adapter board)."
        elif "serial" in msg and ("No such file" in msg or "could not open" in msg.lower()):
            hint = " The arm's USB adapter is not plugged in."
        j = Journal(args.session)
        j.say(f"CANNOT START: {type(e).__name__}: {msg.splitlines()[0][:300] if msg else ''}.{hint}", kind="error")
        j.set(state="finished", exit_code=1, stage="connect")
        print(f"\nCANNOT START.{hint}")
        sys.exit(1)
    try:
        code = calib_run(s, args)
    finally:
        s.close()
    sys.exit(code)

def cmd_wrist_board(args):
    """Hover over squares (EMPTY board) and measure with the wrist camera where the board lattice really is (wrist_board.py)."""
    import chess
    from .wrist_board import apply_rigid, fit_rigid, run
    args.hover = args.execute                      # like hover-test: --execute = the real arm, hover mode (never descends)
    args.execute = False
    s = build(args)
    try:
        hs = [float(v) for v in args.heights.split(",")] if getattr(args, "heights", None) else None
        offs, rep = run(s, args.squares.split(","), args.height, out_dir=(s.rec.dir if s.rec is not None else None), heights=hs)
        print(json.dumps(rep, indent=1))
        if len(offs) >= 3:
            fit = fit_rigid(offs)
            print(f"rigid correction from {fit['n']} lattice corners: dx {fit['dx_mm']:+.1f} mm, dy {fit['dy_mm']:+.1f} mm, yaw {fit['yaw_deg']:+.2f} deg, "
                  f"residual {fit['rms_mm']:.1f} mm rms")
            if args.write:
                p = Path(args.board_model or s.cfg.board_model)
                d = json.loads(p.read_text())
                p.with_suffix(".json.bak").write_text(json.dumps(d, indent=1) + "\n")
                new = apply_rigid(d, fit)
                new.setdefault("notes", {})
                if isinstance(new["notes"], dict):
                    new["notes"]["wrist_board"] = {k: (round(v, 2) if isinstance(v, float) else v) for k, v in fit.items() if k != "R"}
                p.write_text(json.dumps(new, indent=1) + "\n")
                print("saved", p, "(the old one is", p.with_suffix(".json.bak"), ")")
        s.finish(chess.Board(None))
    finally:
        s.close()


def cmd_game(args):
    import chess
    import chess.engine
    s = build(args)
    eng = None
    try:
        if args.engine != "keyboard":
            import shutil
            exe = shutil.which(args.engine) or args.engine
            eng = chess.engine.SimpleEngine.popen_uci(exe)
        board, reps = s.play_game(chess.Board(args.fen) if args.fen else None, eng)
        print(board)
        print("result:", board.result(claim_draw=True))
        s.finish(board)
    finally:
        if eng:
            eng.quit()
        s.close()


# where the gripper feels for a piece it missed (mm from the square centre, nearest first): a hand-placed piece stands a few mm off its square,
# and the board grasp tolerates ~2 mm (2026-12-04: the g1 knight was missed three times at the square centre, at 17.5 and at 8 mm)
PROBE_MM = [(5, 0), (-5, 0), (0, 5), (0, -5), (5, 5), (-5, -5), (5, -5), (-5, 5), (9, 0), (-9, 0), (0, 9), (0, -9)]


def _move_probing(s, board, mv):
    """robot_move; when the jaw closes on nothing at the pick of a plain move (no capture, castling or promotion: the board is as before the
    move then), open the jaw, lift clear and try again with the pick shifted by each PROBE_MM offset in turn. -> the MoveReport."""
    import chess
    import numpy as np
    from .safety import SafetyAbort
    from .session import PlanFailed
    plain = not (board.is_capture(mv) or board.is_castling(mv) or mv.promotion)
    sq = chess.square_name(mv.from_square)
    c = np.asarray(s.twin.L.square_xy(sq), float)
    for k, d in enumerate([None] + (PROBE_MM if plain and s.mode == "full" else [])):
        offs = None if d is None else {sq: tuple(c + np.asarray(d, float) / 1000.0)}
        try:
            rep = s.robot_move(board, mv, offsets=offs)
            if d is not None:
                s.out(f"  found the piece on {sq} {d} mm from the square centre")
                s.event("probe_found", square=sq, offset_mm=list(d), tries=k)
            return rep
        except PlanFailed as ex:
            if d is None or k == len(PROBE_MM):
                raise
            s.out(f"  no plan for the pick at {d} mm ({ex}): the next spot")      # an offset towards a neighbour: nothing moved
            continue
        except SafetyAbort as ex:
            if "closed on nothing" not in str(ex) or s.estop.tripped() or not plain or k == len(PROBE_MM):
                raise
            nxt = PROBE_MM[k]
            s.out(f"  missed the piece on {sq}{'' if d is None else f' at {d} mm'}: opening, lifting, feeling at {nxt} mm next")
            s.event("probe_miss", square=sq, offset_mm=None if d is None else list(d))
            s.open_jaw_here()
            s.snap_home(board)


def cmd_replay(args):
    """2026-12-04: replay a recorded game on the board, the robot playing BOTH sides (ik_chess/games/world_championships.jsonl: 1041 World
    Championship games, `uci` move lists): one robot_move per ply (captures go to the table, castling, en passant), checked by the cameras.
    Stops at the first ply that fails or that the cameras do not confirm: fix the board by hand and go on with --from-ply. Every ply is a
    `replay_ply` event and replay_progress.json in the run folder (the game, the ply, the FEN before it)."""
    import chess
    games = [json.loads(line) for line in Path(args.games).read_text().splitlines() if line.strip()]
    g = next((x for x in games if x.get("id") == args.game), None) if not str(args.game).isdigit() else games[int(args.game)]
    if g is None:
        sys.exit(f"no game {args.game!r} in {args.games}")
    board = chess.Board()
    taken = []                                                       # the robot's tray, in the order it filled it: (white, 'P'|'N'|...) per capture

    def took(b, m, into=None):
        if b.is_capture(m):
            pc = b.piece_at(m.to_square) if not b.is_en_passant(m) else b.piece_at(chess.square(chess.square_file(m.to_square), chess.square_rank(m.from_square)))
            (taken if into is None else into).append((pc.color == chess.WHITE, pc.symbol().upper()))
    for u in g["uci"][:args.from_ply]:
        took(board, chess.Move.from_uci(u))
        board.push_uci(u)
    s = build(args)
    done, status = 0, "ok"
    plans = {}
    try:
        s.out(f"replay {g['id']}: {g['white']} - {g['black']} {g['result']} ({len(g['uci'])} plies), from ply {args.from_ply}")
        if args.fast:
            # the game is known: every fast plan is made before the first move, each from where the previous one ends (the ready pose after
            # a ply the fast path cannot plan: the slow planner ends that one parked, and fast_move leaves the parking pose for the ready pose)
            from . import fastmove as FM
            import numpy as np
            FM.PLAN_BUDGET_S = args.fast_budget
            t0 = time.time()
            # where the arm stands when a fast move begins from the parking pose: the end of the leave-home path (it keeps the parked wrist roll;
            # the stored ready pose does not: the first prepared plan started 46 deg off it)
            lh = s.twin.plan_leave_home(np.asarray(s.home, float), board)
            q_ready = np.asarray(lh.traj[-1] if lh.ok and len(lh.traj) else s.twin.ready_q(), float)
            b2, tk2, q = board.copy(), list(taken), q_ready.copy()
            for ply in range(args.from_ply, len(g["uci"])):
                mv = chess.Move.from_uci(g["uci"][ply])
                s.twin.w.capture_order = list(tk2)
                try:
                    plans[ply] = FM.plan(s.twin, b2, mv, q, s.cfg, cap_plan_time=False)
                    q = plans[ply].traj[-1]
                except FM.FastPlanError as fe:
                    plans[ply] = fe
                    q = q_ready.copy()
                took(b2, mv, tk2)
                b2.push(mv)
            okp = [p_ for p_ in plans.values() if not isinstance(p_, Exception)]
            s.out(f"fast plans: {len(okp)} of {len(plans)} plies in {time.time() - t0:.0f} s; motion per ply median {np.median([p_.duration_s for p_ in okp]):.1f} s, "
                  f"max {max(p_.duration_s for p_ in okp):.1f} s; not plannable: {[k for k, p_ in plans.items() if isinstance(p_, Exception)]}")
            s.event("fast_plans", ok=len(okp), n=len(plans), seconds=round(time.time() - t0, 1), missing=[k for k, p_ in plans.items() if isinstance(p_, Exception)])
        for ply in range(args.from_ply, len(g["uci"])):
            if args.max_plies is not None and done >= args.max_plies:
                status = "max plies"
                break
            mv = chess.Move.from_uci(g["uci"][ply])
            san, fen = board.san(mv), board.fen()
            s.out(f"=== ply {ply} ({(ply // 2) + 1}{'.' if ply % 2 == 0 else '...'} {san}) {mv.uci()}")
            s.twin.w.capture_order = list(taken)                     # the twin's tray as it really stands (World.setup), both colours: no human keeps any
            try:
                if args.fast:
                    from .fastmove import FastPlanError
                    try:
                        pre = plans.get(ply)
                        if isinstance(pre, Exception):
                            raise pre
                        rep = s.fast_move(board, mv, plan=pre)
                    except FastPlanError as fe:         # not plannable inside the 10 s cap: the slow planner moves it (logged as over the cap)
                        s.out(f"  OVER THE CAP: no fast plan ({str(fe)[:200]}): the slow planner moves it")
                        s.event("over_cap", game=g["id"], ply=ply, uci=mv.uci(), why=str(fe)[:2000])
                        rep = _move_probing(s, board, mv)
                else:
                    rep = _move_probing(s, board, mv)
            except Exception as ex:                                  # noqa: BLE001  (a refused plan or an abort ends the replay here)
                s.event("replay_ply", game=g["id"], ply=ply, uci=mv.uci(), san=san, fen=fen, ok=False, why=f"{type(ex).__name__}: {ex}")
                status = f"ply {ply} {san}: {type(ex).__name__}: {ex}"
                raise
            finally:
                if s.rec is not None:
                    (s.rec.dir / "replay_progress.json").write_text(json.dumps({"game": g["id"], "ply": ply, "fen_before": fen, "status": status}, indent=1))
            ok = rep.verified is not False
            s.event("replay_ply", game=g["id"], ply=ply, uci=mv.uci(), san=san, fen=fen, ok=ok, verified=rep.verified, note=rep.note)
            if not ok:
                status = f"ply {ply} {san}: the cameras do not confirm the move ({rep.note})"
                s.out(f"STOP: {status}. Fix the board by hand, then go on with --from-ply {ply + 1}")
                break
            took(board, mv)
            board.push(mv)
            done += 1
        s.out(f"replay {g['id']}: {done} plies played; {status}; board {board.fen()}")
        if s.rec is not None:
            (s.rec.dir / "replay_progress.json").write_text(json.dumps({"game": g["id"], "ply": args.from_ply + done, "fen": board.fen(), "status": status}, indent=1))
        s.finish(board)
    finally:
        s.close()


def wrist_check_at_start(s, args):
    """#602: the wrist camera-to-arm check before a live session's first move (only with --wrist-check; warn or strict)."""
    if getattr(args, "wrist_check", None) is None:
        return
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts" / "long_arm"))
    import chess
    import wrist_calib
    wrist_calib.session_start_check(s, getattr(args, "fen", None) or chess.STARTING_FEN, args.wrist_check)


def cmd_play(args):
    from .play import play
    s = build(args)
    try:
        wrist_check_at_start(s, args)
        play(s, args)
    finally:
        s.close()


def cmd_match(args):
    """2026-12-05: a game against a human with the fast mover (real/match/: the loop against four roles; see real/match/run.py)."""
    from .match.run import run_match
    s = build(args)
    try:
        wrist_check_at_start(s, args)
        run_match(s, args)
    finally:
        s.close()


def cmd_tour(args):
    """2026-12-05: the pawn tour (real/match/tour.py): one pawn carried to every square, the overhead camera measures each landing."""
    import chess
    from .match.eyes import CameraEyes
    from .match.hands import FastHands
    from .match.landing import Landing, landing_path
    from .match.tour import run_tour
    s = build(args)
    try:
        log_dir = s.rec.dir if s.rec else Path("runs") / f"tour_{time.strftime('%Y%m%d_%H%M%S')}"
        log_dir.mkdir(parents=True, exist_ok=True)
        hands = FastHands(s, landing=Landing.load(landing_path(s.cfg), s.twin.L) if args.check else None, wrist_look=False)
        eyes = CameraEyes.overhead(s, log_dir / "reads")
        if args.teach:
            from .match.tour import teach
            teach(s, hands, args.teach, others=eyes.read() if hands.at_rest() else None)
            return
        if args.start is None:
            hands.rest(chess.Board(None))
        from .match.tour import serpentine
        run_tour(s, hands, eyes, check=args.check, log_dir=log_dir, taught=args.start,
                 squares=serpentine(args.start)[:args.hops] if (args.start and args.hops) else None,
                 first_aim=None if args.check else Landing.load(landing_path(s.cfg), s.twin.L))
    finally:
        s.close()


def cmd_touch(args):
    from .touch import touch_verify
    args.execute = args.execute
    s = build(args)
    try:
        new, rep = touch_verify(s, tuple(args.corners.split(",")), args.hover_mm)
        print(json.dumps(rep, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
        if new is not None and input("Save the refined model (the old one is kept as .bak)? [y/N] ").lower().startswith("y"):
            p = Path(args.board_model or s.cfg.board_model)
            if p.exists():
                p.rename(p.with_suffix(".json.bak"))
            new.save(p)
            print("saved", p)
        import chess
        s.finish(chess.Board(None))                # the touch board is empty (see touch.touch_verify)
    finally:
        s.close()


def cmd_teach(args):
    from .teach import setup_from_teach
    from .touch import goto
    s = build(args)
    pts = {}
    names = {"tray_r0": "RIGHT (+X) tray, first slot centre", "tray_r1": "RIGHT tray, second slot centre (next one along x)",
             "tray_l0": "LEFT (-X) tray, first slot centre"}
    try:
        s.go_ready()
        q = s.q_now()
        for key, desc in names.items():
            if input(f"Teach {desc}? Enter = yes, 's' = skip: ").strip().lower() == "s":
                continue
            tgt = s.twin.tcp_of(q[:5]) + 0
            input(f"Move the arm over the {desc} (hand-guide with torque off is NOT used; use the jog commands). Enter to start jogging: ")
            while True:
                cmd = input("  x+1 / y-2 / z-1 (mm), or Enter = the closed jaw is centred over it > ").strip().lower()
                if cmd == "":
                    pts[key] = s.twin.tcp_of(s.q_now()[:5])
                    break
                m = __import__("re").match(r"^([xyz])\s*([+-]?\d+(?:\.\d+)?)$", cmd)
                if m:
                    step = float(m.group(2))
                    tgt = s.twin.tcp_of(s.q_now()[:5])
                    tgt["xyz".index(m.group(1))] += step / 1000.0
                    if abs(step) > 5.0 or tgt[2] < TIP_BELOW_TCP + 0.002:
                        print("  max 5 mm per command, and never below the table: NOT moved")
                        continue
                    goto(s, tgt, "teach")
        out = setup_from_teach(pts)
        print(json.dumps(out, indent=1))
        if input("Merge into the config 'setup'? [y/N] ").lower().startswith("y"):
            w = out.pop("_warnings")
            s.cfg.setup.update(out)
            s.cfg.save(args.config or (Path(s.cfg.board_model).parent / "ik_real.json"))
            print("saved; warnings:", w)
    finally:
        s.close()


def cmd_fk(args):
    """Free-drive: move the arm by hand, Enter appends the tip position (mm, robot frame, the long-arm twin's FK) to a CSV.
    Needs no board model: used for the extrinsics touches (REAL_ROBOT 4.3)."""
    from .driver import LeRobotDriver, Units
    from .twin import Twin
    cfg = Config.load(args.config)
    print("The arm goes LIMP so you can move it by hand. Support it.")
    if input("Type 'FREE DRIVE' to continue: ").strip() != "FREE DRIVE":
        sys.exit("not confirmed")
    units = Units.from_config(cfg)
    drv = LeRobotDriver(cfg, units)
    drv.connect()
    drv.torque_off()
    twin = Twin(cfg, default_board_model())      # kinematics only: any board will do
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    try:
        while True:
            label = input("Enter a label for this point (e.g. the ChArUco corner id), empty = finish: ").strip()
            if not label:
                break
            p = twin.tcp_of(drv.read_q()[:5]) * 1000.0
            with open(out, "a") as f:
                f.write(f"{label},{p[0]:.2f},{p[1]:.2f},{p[2]:.2f}\n")
            print(f"  {label}: x {p[0]:.1f} y {p[1]:.1f} z {p[2]:.1f} mm -> {out}")
    finally:
        drv.close()
        print("torque is still OFF: support the arm, then power down or re-run a command")


def cmd_handeye_capture(args):
    """Old interactive capture (needs an OpenCV GUI build); on this PC use ik_chess/real/handeye_capture.py."""
    import cv2
    import numpy as np
    from .cameras import open_rig
    cfg = Config.load(args.config)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    print("The arm goes LIMP (torque off) so you can move it by hand. Support it. Keep the ChArUco sheet fixed on the table.")
    if input("Type 'FREE DRIVE' to continue: ").strip() != "FREE DRIVE":
        sys.exit("not confirmed")
    from .driver import LeRobotDriver, Units
    from .twin import Twin
    units = Units.from_config(cfg)
    drv = LeRobotDriver(cfg, units)
    drv.connect()
    drv.torque_off()
    bm = load(args)[1]
    twin = Twin(cfg, bm)
    cfg.cam_overhead = cfg.cam_diagonal = None
    rig = open_rig(cfg)
    cam = rig["wrist"]
    from calib_charuco import detect, make_board
    board = make_board(30.0)
    samples = []
    print("SPACE = save this view, q = finish. Aim for 15-25 views: vary height, tilt and wrist roll; keep >= 12 corners visible.")
    try:
        while True:
            img = cam.latest()
            c, ids = detect(cv2.cvtColor(img, cv2.COLOR_RGB2BGR), board)
            vis = cv2.cvtColor(img, cv2.COLOR_RGB2BGR).copy()
            n = 0 if ids is None else len(ids)
            if n:
                cv2.aruco.drawDetectedCornersCharuco(vis, c, ids)
            cv2.putText(vis, f"corners {n}  saved {len(samples)}  (space=save q=done)", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            cv2.imshow("hand-eye capture", vis)
            k = cv2.waitKey(30) & 0xFF
            if k == ord("q"):
                break
            if k == ord(" ") and n >= 12:
                q = drv.read_q()
                name = f"view_{len(samples):02d}.png"
                cv2.imwrite(str(out / name), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
                samples.append({"image": name, "q5": q[:5].tolist()})
                print("saved", name, "TCP", np.round(twin.tcp_of(q[:5]), 3).tolist())
    finally:
        cv2.destroyAllWindows()
        und = rig["wrist"].undistort
        K = (und.newK if und else None)
        (out / "samples.json").write_text(json.dumps({"samples": samples, "K": None if K is None else K.tolist(),
                                                       "note": "frames are undistorted with newK; dist = 0"}, indent=1))
        rig["wrist"].close()
        drv.close()


def cmd_handeye_auto(args):
    """The ARM drives itself through wrist views of the ChArUco sheet (hand-held free-drive views carried ~2 deg of
    noise per view: hand forces bend the links; the self-driven poses are still and repeatable). The poses are taken
    from a hand-held capture (they are known to see the sheet), the most varied --n of them, each reached by a
    straight joint-space move that is collision-checked on the twin, kept --clear_mm above the sheet, and validated by
    the safety layer like every other move. At each pose: settle, read the joints, save one wrist frame."""
    import time
    import chess
    import cv2
    import numpy as np
    import mujoco
    src = json.loads((Path(args.poses) / "samples.json").read_text())
    s = build(args)
    out = Path(args.out)
    if s.mode != DRY:
        if out.exists() and any(out.iterdir()):
            out.rename(out.with_name(out.name + time.strftime("_old_%H%M%S")))
        out.mkdir(parents=True, exist_ok=True)
    tw, m = s.twin, s.twin.w.m
    d = mujoco.MjData(m)
    names = [m.body(i).name for i in range(m.nbody)]
    low_bodies = {i for i, n in enumerate(names) if any(k in n for k in ("wrist", "gripper", "moving_jaw", "lower_arm"))}
    geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in low_bodies and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    z_min = args.sheet_z_mm / 1000.0 + args.clear_mm / 1000.0

    def lowest(q5):
        """Lowest point (m) of the forearm, wrist, gripper and jaw meshes at joint angles q5 (twin FK)."""
        d.qpos[:] = tw.w.d.qpos
        tw.srv.set_pose(np.r_[q5, -0.15])
        d.qpos[:] = tw.w.d.qpos
        mujoco.mj_kinematics(m, d)
        zs = []
        for g in geoms:
            mid = m.geom_dataid[g]
            V = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            zs.append(float(((d.geom_xmat[g].reshape(3, 3) @ V.T).T + d.geom_xpos[g])[:, 2].min()))
        return min(zs)

    Q = np.array([x["q5"] for x in src["samples"]], float)
    done = set()
    for prev in (args.skip or "").split(","):                 # poses an earlier self-driven run already captured
        if prev and (Path(prev) / "samples.json").exists():
            done |= {x.get("from_pose") for x in json.loads((Path(prev) / "samples.json").read_text())["samples"]}
    ok = [i for i, q in enumerate(Q) if i not in done and np.all(q >= tw.jlo) and np.all(q <= tw.jhi) and lowest(q) >= z_min]
    print(f"{len(Q)} hand-held poses; {len(ok)} inside the planner limits and >= {z_min * 1000:.0f} mm above the table")
    if len(ok) < 12:
        sys.exit("too few usable poses; capture more hand-held views higher above the sheet")
    Qd = np.degrees(Q[ok])
    pick = [int(np.argmin(np.abs(Qd - np.degrees(s.ready[:5])).max(1)))]       # most varied subset (farthest points)
    while len(pick) < min(args.n, len(ok)):
        dist = np.min([np.abs(Qd - Qd[k]).max(1) for k in pick], 0)
        pick.append(int(np.argmax(dist)))
    board = chess.Board()
    s.go_ready(board)
    q = s.q_now()
    jaw = q[5]
    todo = [ok[k] for k in pick]
    samples = []
    K = s.rig["wrist"].undistort.newK if s.rig and "wrist" in s.rig and s.rig["wrist"].undistort else None
    ready = np.r_[s.ready[:5], jaw]

    def clear(a, b):
        return min(lowest((a + (b - a) * k / 40)[:5]) for k in range(0, 41, 4)) >= z_min

    while todo:
        todo.sort(key=lambda i: np.abs(Q[i] - q[:5]).max())                    # nearest next
        plan = None
        for i in list(todo):
            goal = np.r_[Q[i], jaw]
            if not clear(q, goal):
                continue
            plan = tw.plan_joint_move(goal, q, board, f"view pose {len(samples)}", speed=0.4, empty=True)
            if plan.ok:
                break
            plan = None
        if plan is None and np.abs(q[:5] - ready[:5]).max() > 0.05:          # no straight path: go via the ready pose
            via = tw.plan_joint_move(ready, q, board, "via the ready pose", speed=0.4, empty=True)
            if via.ok and clear(q, ready):
                if s.mode == DRY:
                    from .safety import retime, validate_trajectory
                    r, sc = retime(via, s.base_lim, s.scale)
                    bad = validate_trajectory(r.traj, r.dt, s.base_lim, tw.tcp_of, sc, start_q=q)
                    if bad:
                        sys.exit(f"dry run: {via.name} fails the safety check: {bad}")
                s.execute(via)
                q = ready.copy() if s.mode == DRY else s.q_now()
                continue
        if plan is None:
            print(f"no clear path to the remaining {len(todo)} poses; stopping here")
            break
        todo.remove(i)
        if s.mode == DRY:                         # the dry run checks what the real run's replayer will check
            from .safety import retime, validate_trajectory
            r, sc = retime(plan, s.base_lim, s.scale)
            bad = validate_trajectory(r.traj, r.dt, s.base_lim, tw.tcp_of, sc, start_q=q)
            if bad:
                sys.exit(f"dry run: {plan.name} fails the safety check: {bad}")
        s.execute(plan)
        if s.mode == DRY:
            q = goal
            samples.append({"q5": goal[:5].tolist()})
            continue
        time.sleep(1.2)                                                       # settle (servo + plastic)
        reads = [s.q_now() for _ in range(5)]
        q = np.median(np.array(reads), 0)
        time.sleep(0.2)
        img = s.rig["wrist"].latest()
        name = f"view_{len(samples):02d}.png"
        cv2.imwrite(str(out / name), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        samples.append({"image": name, "q5": q[:5].tolist(), "from_pose": int(i),
                        "read_spread_deg": float(np.degrees(np.ptp(np.array(reads)[:, :5], 0)).max())})
        (out / "samples.json").write_text(json.dumps({"samples": samples, "K": None if K is None else K.tolist(),
                                                       "square_mm": src.get("square_mm", 28.43),
                                                       "note": "self-driven; frames undistorted with newK; dist = 0"}, indent=1))
        print(f"  {name}: pose {i}, joints read spread {samples[-1]['read_spread_deg']:.2f} deg")
    print(f"{len(samples)} views{'' if s.mode == DRY else ' in ' + str(out)}")
    back = np.r_[s.ready[:5], jaw]
    plan = tw.plan_joint_move(back, q, board, "back to the ready pose", speed=0.4, empty=True)
    if s.mode == DRY:
        from .safety import retime, validate_trajectory
        r, sc = retime(plan, s.base_lim, s.scale)
        bad = validate_trajectory(r.traj, r.dt, s.base_lim, tw.tcp_of, sc, start_q=q) if plan.ok else plan.why
        print("back to the ready pose:", bad or "OK, safety PASS")
    else:
        s.execute(plan)
        s.finish(board)
    s.close()


def cmd_handeye_solve(args):
    import cv2
    import numpy as np
    from . import handeye as H
    from .twin import Twin
    cfg, bm = load(args)
    d = Path(args.samples)
    meta = json.loads((d / "samples.json").read_text())
    K = np.array(meta["K"])
    frames = [(cv2.cvtColor(cv2.imread(str(d / s["image"])), cv2.COLOR_BGR2RGB), s["q5"]) for s in meta["samples"]]
    from calib_charuco import make_board
    obs = H.observations_from_frames(frames, make_board(meta.get("square_mm", 30.0)))   # our sheet: 28.43 mm
    twin = Twin(cfg, bm)
    res = H.solve_hand_eye(obs, twin.kin, K, np.zeros(5))
    print(f"{res['n']} views used; reprojection RMS {res['rms_px']:.2f} px = {res['rms_mm']:.2f} mm (accept < 3 px, 2.5 mm)")
    print("per-view px:", np.round(res["per_view_px"], 1).tolist())
    for i, o in enumerate(obs):
        cv2.imwrite(str(d / f"overlay_{i:02d}.png"), cv2.cvtColor(H.overlay(frames[i][0], o, res, K, np.zeros(5), twin.kin), cv2.COLOR_RGB2BGR))
    print(f"verification overlays: {d}/overlay_*.png (green dots must sit inside the red circles)")
    if H.accept(res):
        H.save(res, cfg.hand_eye, K, np.zeros(5), frames[0][0].shape[1::-1], cfg.arm)
        print("ACCEPTED, saved", cfg.hand_eye)
    else:
        print("NOT accepted: re-capture with more varied poses, or fix the joint offsets (issue #8) first. Nothing saved.")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="run.py", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("selfcheck"); common(p); p.add_argument("--hardware", action="store_true", help="also READ the servos (Status, Torque_Limit, temperature, voltage): read-only, torque left as found")
    p.set_defaults(f=cmd_selfcheck)
    p = sub.add_parser("plan"); common(p); p.add_argument("--fen", required=True); p.add_argument("--move", required=True)
    p.add_argument("--save", default=None); p.set_defaults(f=cmd_plan)
    p = sub.add_parser("move"); common(p); p.add_argument("--fen", required=True); p.add_argument("--move", required=True)
    p.set_defaults(f=cmd_move)
    p = sub.add_parser("relocate"); common(p); p.add_argument("--to", required=True)
    p.add_argument("--from", dest="frm", default=None,
                   help="the square to pick from (default: wherever the cameras find the one piece)")
    p.add_argument("--piece", default=None,
                   help="which piece: queen, 'black pawn', or a FEN letter (Q = white queen, q = black); with --from it "
                        "overrides the detected type, and lets an undetected piece be grasped at the square centre")
    p.add_argument("--frames", default=None, help="saved overhead.jpg / diagonal.jpg instead of grabbing")
    p.add_argument("--no-wrist", dest="no_wrist", action="store_true",
                   help="skip the wrist-camera look that recentres the grasp on the piece (real runs only)")
    p.set_defaults(f=cmd_relocate)
    p = sub.add_parser("table-place"); common(p)
    p.add_argument("--piece", required=True, help="FEN letter of the piece on the table: P white pawn, p black pawn, ...")
    p.add_argument("--xy", required=True, help="x,y (mm, arm frame) of the piece's centre on the table")
    p.add_argument("--to", required=True, help="the empty square to put it on")
    p.add_argument("--fen", default="8/8/8/8/8/8/8/8 w - - 0 1", help="the board now (default: empty)")
    p.add_argument("--table", default=None, help="JSON [[letter, x_mm, y_mm], ...]: the other pieces on the table (obstacles)")
    p.set_defaults(f=cmd_table_place)
    p = sub.add_parser("setup-board"); common(p)
    p.add_argument("--inventory", required=True, help="JSON {id: {letter, xy_mm, square, done, fails}}: the pieces on the table (rewritten as they are placed)")
    p.add_argument("--max", type=int, default=None, help="place at most this many pieces in this run")
    p.add_argument("--only", default=None, help="comma-separated inventory ids to place (in this order)")
    p.add_argument("--survey", action="store_true", help="hover over each piece and keep a wrist photo; no grasp")
    p.set_defaults(f=cmd_setup_board)
    p = sub.add_parser("lift"); common(p); p.add_argument("--mm", type=float, default=30.0); p.set_defaults(f=cmd_lift)
    p = sub.add_parser("board-look"); common(p); p.add_argument("--fen", required=True); p.add_argument("--square", required=True); p.set_defaults(f=cmd_board_look)
    p = sub.add_parser("probe"); common(p); p.add_argument("--spots", default="e6,d4,-100:250,0:250,-100:600,100:600")
    p.add_argument("--fen", default="8/8/8/8/8/8/5B2/8"); p.add_argument("--jaw-deg", type=float, default=-6.0); p.set_defaults(f=cmd_probe)
    p = sub.add_parser("to-table"); common(p)
    p.add_argument("--fen", required=True, help="the board now"); p.add_argument("--from", dest="frm", required=True)
    p.add_argument("--xy", required=True, help="x,y (mm, arm frame) on the table"); p.add_argument("--table", default=None, help="JSON [[letter, x_mm, y_mm], ...] table obstacles")
    p.set_defaults(f=cmd_to_table)
    p = sub.add_parser("hover-test"); common(p); p.add_argument("--squares", default="all")
    p.add_argument("--height", type=float, default=None, help="TCP height above the board, m (default 0.092 clears a king)")
    p.add_argument("--empty-board", action="store_true", help="plan against an empty board (allows low heights)")
    p.add_argument("--serpentine", action="store_true"); p.set_defaults(f=cmd_hover)
    p = sub.add_parser("wrist-board"); common(p); p.add_argument("--squares", default="e4,a1,h1,h8,a8")
    p.add_argument("--height", type=float, default=None, help="TCP height above the board, m (default the hover height)")
    p.add_argument("--heights", default=None, help="several hover heights (m, comma-separated): each square at each (a sweep for fit_kinematics.py)")
    p.add_argument("--write", action="store_true", help="apply the fitted rigid correction to the board model (keeps a .bak)"); p.set_defaults(f=cmd_wrist_board)
    p = sub.add_parser("calibrate"); common(p)          # the standard procedure: docs/CALIBRATION.md, scripts/long_arm/calibrate.sh
    p.add_argument("--stages", default="preflight,cameras", help="comma-separated: preflight,cameras,teach,fit,wristchain,checkup")
    p.add_argument("--fen", default=None, help="the position on the board now (default: the start)")
    p.add_argument("--session", default=None, help="the session folder (default: a new one under ~/Desktop/chess/run_logs/calib)")
    p.add_argument("--anchors", default=None, help="squares to teach (default: 4 spread EMPTY squares, e.g. a3,h3,h6,a6)")
    p.add_argument("--low-mm", type=float, default=15.0, help="teach: jaw tip height above the model's top for the fine centring (mm)")
    p.add_argument("--prompt-timeout", type=float, default=600.0, help="s; an unanswered question parks the arm")
    p.add_argument("--max-temp", type=float, default=65.0, help="deg C; a servo this hot while waiting parks the arm")
    p.add_argument("--keep-going", action="store_true", help="do not stop at a FAIL (the report still says FAIL)")
    p.add_argument("--checkup-squares", default=None); p.add_argument("--checkup-height", type=float, default=0.12)
    p.add_argument("--chain-heights", default="0.10,0.15"); p.add_argument("--settle-s", type=float, default=0.8)
    p.add_argument("--touch-below-mm", type=float, default=10.0, help="the touch-down stops this far below the board model's top")
    p.add_argument("--touch-load-pct", type=float, default=8.0)
    p.set_defaults(f=cmd_calibrate)
    p = sub.add_parser("game"); common(p); p.add_argument("--fen", default=None)
    p.add_argument("--engine", default="keyboard", help="'keyboard' or a UCI engine (stockfish)"); p.set_defaults(f=cmd_game)
    p = sub.add_parser("read-board"); common(p); p.add_argument("--fen", default="rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1", help="the position the board should be in (default: the start)")
    p.add_argument("--save", default=None, help="save the frames it judged here"); p.set_defaults(f=cmd_read_board)
    p = sub.add_parser("replay"); common(p)
    p.add_argument("--fast", action="store_true", help="the fast path (fastmove.py): IK waypoints, smooth splines, no trip home or camera check between moves, 10 s cap per move")
    p.add_argument("--fast-budget", type=float, default=12.0, help="seconds of search per pick-and-place when the fast plans are made before the game")
    p.add_argument("--games", default=str(Path(__file__).resolve().parents[1] / "games" / "world_championships.jsonl"))
    p.add_argument("--game", default="0", help="index in the file, or the game id (PCAChamp1993#1)")
    p.add_argument("--from-ply", type=int, default=0, help="the board already shows the position after this many plies")
    p.add_argument("--max-plies", type=int, default=None)
    p.set_defaults(f=cmd_replay)
    p = sub.add_parser("play"); common(p)
    p.add_argument("--elo", type=int, default=1500, help="Stockfish strength, UCI_Elo 1320..3190 (0 = full strength)")
    p.add_argument("--think", type=float, default=1.0, help="Stockfish time per move, s")
    p.add_argument("--engine", default=None, help="a UCI engine (default: stockfish on PATH or in chess-bot/third_party)")
    p.add_argument("--fen", default=None, help="start (or go on) from this position")
    p.add_argument("--no-read", action="store_true", help="do not read the board with the camera: type every move")
    p.set_defaults(f=cmd_play)
    p = sub.add_parser("match"); common(p)
    p.add_argument("--elo", type=int, default=1500, help="Stockfish strength, UCI_Elo 1320..3190 (0 = full strength)")
    p.add_argument("--think", type=float, default=0.5, help="Stockfish time per move, s (it counts in the 10 s a robot move may take)")
    p.add_argument("--engine", default=None, help="a UCI engine (default: stockfish on PATH or in chess-bot/third_party)")
    p.add_argument("--fen", default=None, help="start (or go on) from this position")
    p.add_argument("--script-game", default=None, help="a recorded game (index or id in ik_chess/games/world_championships.jsonl): both sides' moves come from it")
    p.add_argument("--max-plies", type=int, default=400)
    p.set_defaults(f=cmd_match)
    p = sub.add_parser("tour"); common(p)
    p.add_argument("--check", action="store_true", help="with the saved aim on: measure what is left")
    p.add_argument("--teach", default=None, metavar="SQ", help="lower the open jaws to SQ's pawn grasp and stop there (set the pawn between them)")
    p.add_argument("--start", default=None, metavar="SQ", help="the pawn was taught on SQ (--teach): back out of it, pick it there first")
    p.add_argument("--hops", type=int, default=None, help="with --start: only this many hops (a short speed test); the aim is saved only for a full tour")
    p.set_defaults(f=cmd_tour)
    p = sub.add_parser("touch"); common(p); p.add_argument("--corners", default="a1,h8,h1")
    p.add_argument("--hover-mm", type=float, default=1.5); p.set_defaults(f=cmd_touch)
    p = sub.add_parser("fk"); common(p); p.add_argument("--out", default="calib/touches.csv"); p.set_defaults(f=cmd_fk)
    p = sub.add_parser("teach"); common(p); p.set_defaults(f=cmd_teach)
    p = sub.add_parser("handeye-capture"); common(p); p.add_argument("--out", default="calib/wrist_handeye_samples")
    p.set_defaults(f=cmd_handeye_capture)
    p = sub.add_parser("handeye-auto"); common(p); p.add_argument("--poses", default="calib/wrist_handeye_samples")
    p.add_argument("--out", default="calib/wrist_handeye_auto"); p.add_argument("--n", type=int, default=40)
    p.add_argument("--sheet_z_mm", type=float, default=40.0, help="top of the sheet on its cutting board, robot frame")
    p.add_argument("--clear_mm", type=float, default=40.0)
    p.add_argument("--skip", default=None, help="comma-separated earlier self-driven capture dirs: skip their poses")
    p.set_defaults(f=cmd_handeye_auto)
    p = sub.add_parser("handeye-solve"); common(p); p.add_argument("--samples", default="calib/wrist_handeye_samples")
    p.set_defaults(f=cmd_handeye_solve)
    args = ap.parse_args(argv)
    from .safety import SafetyAbort
    from .session import PlanFailed
    uses_cams = not getattr(args, "no_cameras", False) and (
        (args.f is cmd_relocate and not args.frames) or getattr(args, "execute", False) or getattr(args, "hover", False))
    from .camlock import cameras_for_run
    try:
        with (cameras_for_run() if uses_cams else contextlib.nullcontext()):
            args.f(args)
    except PlanFailed as e:
        sys.exit(f"PLAN FAILED, nothing was moved: {e}")
    except SafetyAbort as e:
        sys.exit(f"ABORTED: {e}  (the arm was told to hold its present pose; torque is still ON)")


if __name__ == "__main__":
    main()
