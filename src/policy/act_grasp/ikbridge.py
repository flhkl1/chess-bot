"""Bridge from the ACT grasp tools to the IK runner on this branch (ik_chess/real, branch nov21).

The grasp policy starts where IK leaves the arm: the piece is found by the fixed cameras (YOLO boxes + the measured
piece sizes, yolo_pieces.py) and the closed jaw hovers over where the piece actually stands, as the runner's
`relocate` aims. A wrist-camera re-centring (refine.locate_piece) follows only if the config asks for it
(`wrist_refine` in calib/ik_real.json, false on 2026-11-21) or --wrist is given. This module opens one runner session on the
real arm and exposes exactly those steps, plus the follower's joints and the camera frames, so that the teleop recorder
(record_from_hover.py) and the policy rollout (grasp_rollout.py) see the SAME start pose and the SAME images.

Images: the runner's own cameras (cameras.open_rig): locked exposure / white balance and the per-channel colour
correction from calib/camera_color.json, RAW (not undistorted), resized to 640x480 RGB. Joints: the follower's LeRobot
readings (degrees, gripper 0..100), the units lerobot-train expects.
"""

import argparse
import contextlib
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
MOTORS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
CAMS = {"wrist": "wrist", "overhead": "overhead", "side": "diagonal"}   # dataset name -> the runner's camera name
IMG_W, IMG_H = 640, 480
HOVER_FALLBACK_M = (0.085,)   # hover heights tried when the runner refuses the usual 92 mm one


# ---------------------------------------------------------------- hardware-free helpers (tested)
def clamp_step(target, last, max_step):
    """Limit every joint's change from `last` to max_step (same units); keys of `target` are kept."""
    return {k: last[k] + float(np.clip(v - last[k], -max_step, max_step)) if k in last else v for k, v in target.items()}


def joint_gaps(leader, follower, joints=None):
    """|leader - follower| per joint, for the teleop hand-over."""
    joints = joints or [f"{m}.pos" for m in MOTORS]
    return {k: abs(float(leader[k]) - float(follower[k])) for k in joints}


def matched(gaps, tol_deg=6.0, tol_grip=15.0):
    return all(abs(g) <= (tol_grip if k.startswith("gripper") else tol_deg) for k, g in gaps.items())


def signed_gaps(leader, follower, joints=None):
    """leader - follower per joint (which way the leader is off), for the free-mode start."""
    joints = joints or [f"{m}.pos" for m in MOTORS]
    return {k: float(leader[k]) - float(follower[k]) for k in joints}


def features():
    """Dataset features: the follower's 6 joints as state and action, three 640x480 cameras, as lerobot-record builds
    them for an SO-101 with cameras named wrist, overhead and side."""
    from lerobot.utils.feature_utils import combine_feature_dicts, hw_to_dataset_features

    act = {f"{m}.pos": float for m in MOTORS}
    obs = {**act, **{c: (IMG_H, IMG_W, 3) for c in CAMS}}
    return combine_feature_dicts(hw_to_dataset_features(act, "action", True),
                                 hw_to_dataset_features(obs, "observation", True))


class KeyWaiter:
    """Non-blocking Enter: a background thread waits on input(); .pressed() tells whether a line was typed."""

    def __init__(self, prompt=""):
        self.line, self._ev = None, threading.Event()
        threading.Thread(target=self._wait, args=(prompt,), daemon=True).start()

    def _wait(self, prompt):
        try:
            self.line = input(prompt)
        except EOFError:
            self.line = ""
        self._ev.set()

    def pressed(self):
        return self._ev.is_set()


# ---------------------------------------------------------------- the runner session (real arm)
def _ik_path():
    p = str(ROOT / "ik_chess")
    if p not in sys.path:
        sys.path.insert(0, p)


def open_session(slow=False, config=None):
    """A FULL-mode runner session on the real arm, cameras open. The driver's connect keeps torque on if the arm holds a
    pose (LeRobotDriver.connect). Close it with session.close(): torque stays on. A running live view (live_view.py)
    hands the cameras over for the whole session and takes them back on close, or when this process dies (camlock)."""
    _ik_path()
    from real import cli
    from real.camlock import cameras_for_run

    p = argparse.ArgumentParser()
    cli.common(p)
    argv = ["--execute"] + (["--slow"] if slow else []) + (["--config", config] if config else [])
    lock = contextlib.ExitStack()
    lock.enter_context(cameras_for_run())
    try:
        s = cli.build(p.parse_args(argv))
    except BaseException:
        lock.close()
        raise
    close = s.close

    def close_and_release():
        try:
            close()
        finally:
            lock.close()

    s.close = close_and_release
    return s


def grab_bgr(session, views=("overhead", "diagonal"), n=8, gap_s=0.035):
    """Average n frames per fixed camera (as find_pieces.grab does), BGR uint8, for the YOLO piece finder."""
    import cv2

    out = {}
    for v in views:
        acc = []
        for _ in range(n):
            acc.append(session.rig[v].latest(raw=True).astype(np.float32))
            time.sleep(gap_s)
        out[v] = cv2.cvtColor(np.mean(acc, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR)
    return out


def find_piece(session, square, piece=None, log=print):
    """The piece on `square` from the fixed cameras: dict(square, piece, colour, centre_mm (robot frame)).
    `piece` (type name) overrides the detector's type; nothing found = the square centre (warned)."""
    _ik_path()
    from real.yolo_pieces import PieceFinder

    pf = PieceFinder(session.cfg)
    pieces, dets = pf.find(grab_bgr(session))
    on = [p for p in pieces if p["square"] == square]
    if on:
        p = dict(on[0])
        if piece and p["piece"] != piece:
            log(f"  the cameras call it a {p['colour']} {p['piece']}; using {piece} (the schedule)")
            p["piece"] = piece
        log(f"  found {p['colour']} {p['piece']} on {square}, {abs(p['offset_mm'][0]):.1f} / "
            f"{abs(p['offset_mm'][1]):.1f} mm off the square centre")
        return p
    p = overhead_only(pf, dets.get("overhead", []), square, piece)
    if p is not None:
        log(f"  the side camera missed it: {p['colour']} {p['piece']} on {square} from the overhead camera alone, "
            f"{abs(p['offset_mm'][0]):.1f} / {abs(p['offset_mm'][1]):.1f} mm off the square centre "
            f"(box fit {p['box_fit_rms_mm']} mm)")
        return p
    c = pf.L.square_xy(square) * 1000.0
    log(f"  WARNING: the cameras found nothing on {square}: hovering over the square centre")
    return {"square": square, "piece": piece or "pawn", "colour": "white", "centre_mm": [float(c[0]), float(c[1])]}


def overhead_only(pf, boxes, square, piece=None, max_rms_mm=6.0, min_conf=0.5):
    """The piece on `square` from the overhead camera's YOLO boxes alone, when no side-camera box pairs with it: in dim
    light the side camera misses dark pieces at the board's far corner (2026-11-24, black pawns on f2 g2 h2; overhead
    alone put the g2 pawn 1.5 / 1.9 mm off centre, box fit 2.7 mm). The type is the schedule's (`piece`), else the best
    fitting measured one. With one camera only, a box needs YOLO's confidence too: an arm cable (0.17) fitted a king's
    shape to 2.9 mm, the real pawns scored 0.79-0.91. None if no such box lands on that square."""
    best = None
    for b in boxes:
        if b[5] < min_conf:
            continue
        seed = pf._ground_xy("overhead", b)
        for t in ([piece] if piece in pf.prof else list(pf.prof)):
            xy, rms = pf.fit({"overhead": b}, t, seed)
            if rms <= max_rms_mm and pf.L.square_of_xy(xy / 1000.0) == square and (best is None or b[5] > best[0][5]):
                best = (b, t, xy, rms)
    if best is None:
        return None
    b, t, xy, rms = best
    off = xy - pf.L.square_xy(square) * 1000.0
    return {"square": square, "piece": t, "colour": "black" if b[4].islower() else "white",
            "centre_mm": [round(float(xy[0]), 1), round(float(xy[1]), 1)],
            "offset_mm": [round(float(off[0]), 1), round(float(off[1]), 1)], "box_fit_rms_mm": round(rms, 2),
            "views": ["overhead"]}


def nothing_moved(e):
    """A failed plan or a rejected trajectory: the runner refused before moving the arm, so trying again is safe."""
    _ik_path()
    from real.safety import SafetyAbort
    from real.session import PlanFailed

    return isinstance(e, PlanFailed) or (isinstance(e, SafetyAbort) and str(e).startswith("trajectory rejected"))


def hover_over(session, p, height=None, wrist=None, log=print, fallback=HOVER_FALLBACK_M, ready=True):
    """Closed jaw over the piece (its YOLO position) at the hover height; the arm then HOLDS there. wrist=None follows
    the config's wrist_refine (the runner's own switch); True / False forces the wrist re-centring on / off. A hover
    the runner refuses (nothing moved) is tried again at each `fallback` height: the far squares sit at the edge of the
    reach, where 1 mm or 0.1 deg decides (2026-11-21, b3). Returns (xy metres, info)."""
    if wrist is None:
        wrist = bool(getattr(session.cfg, "wrist_refine", False))
    import chess

    board = chess.Board(None)
    colour = chess.WHITE if p.get("colour", "white") == "white" else chess.BLACK
    board.set_piece_at(chess.parse_square(p["square"]), chess.Piece(chess.PIECE_NAMES.index(p["piece"]), colour))
    heights = [height, *fallback]
    for k, h in enumerate(heights):
        try:
            xy, info = session.hover_piece(board, p["square"], np.array(p["centre_mm"], float) / 1000.0, p["piece"],
                                           height=h, wrist=wrist, ready=ready)
            break
        except Exception as e:                     # noqa: BLE001
            if k == len(heights) - 1 or not nothing_moved(e):
                raise
            log(f"  hover at {f'{h * 1000:.0f} mm' if h else 'the usual height'} refused, nothing moved "
                f"({str(e)[:120]}); trying {heights[k + 1] * 1000:.0f} mm")
    for k, look in enumerate(info["looks"]):
        log(f"  wrist look {k + 1}: " + (f"moved {look.get('moved_mm', 0):.1f} mm" if look["accepted"]
                                         else f"rejected ({look.get('why')})"))
    return xy, info


def port_ok(bus):
    """True if every servo on the bus answers a position read."""
    try:
        bus.sync_read("Present_Position", num_retry=1)
        return True
    except Exception:                          # noqa: BLE001
        return False


def reopen(bus, wait_s=10.0):
    """Reopen a bus whose USB adapter dropped and came back (the follower's, 2026-11-24 21:32 and 22:08: back within a
    second each time; the servos keep power, torque and goal meanwhile, so the arm holds). The port is the by-id path,
    which follows the new ttyACM. scservo leaves is_using set when a packet dies half-sent ("Port is in use!" on every
    later call), so it is cleared here. True once every servo answers again."""
    ph = bus.port_handler
    t_end = time.time() + wait_s
    while True:
        try:
            ph.closePort()
        except Exception:                      # noqa: BLE001  (the old file descriptor is already dead)
            pass
        ph.is_using = False
        try:
            if ph.openPort() and port_ok(bus):
                return True
        except Exception:                      # noqa: BLE001  (not back yet)
            pass
        if time.time() > t_end:
            return False
        time.sleep(0.5)


class Follower:
    """The follower through the runner's LeRobot driver: LeRobot joint readings in, rate-limited commands out."""

    def __init__(self, session, max_step_deg=1.5):
        self.robot = session.driver.robot
        self.units = session.driver.units
        self.max_step = max_step_deg
        self.last = self.read()

    def read(self):
        p = self.robot.bus.sync_read("Present_Position", num_retry=2)   # one lost status packet must not end a run
        return {f"{m}.pos": float(v) for m, v in p.items()}

    def send(self, action, max_step=None):
        a = clamp_step({k: float(action[k]) for k in self.last}, self.last, self.max_step if max_step is None else max_step)
        self.robot.send_action(a)
        self.last = a
        return a

    def hold(self):
        self.last = self.read()
        self.robot.send_action(self.last)

    def close_jaw(self, fps=30.0):
        """Close the jaw (the runner's closed value, twin.G_CLOSED), rate-limited. Call it before the IK hover: the hover
        keeps the gripper where it is, and every demo and policy try starts with the jaw closed (PROTOCOL.md section 1)."""
        _ik_path()
        from real.twin import G_CLOSED

        q = np.zeros(6)
        q[5] = G_CLOSED
        self._grip_to(float(self.units.to_lerobot(q)["gripper.pos"]), fps)

    def open_jaw(self, by=20.0, fps=30.0):
        """Open the jaw `by` units (0..100) wider than it now reads, rate-limited: lets go of a held piece."""
        self._grip_to(min(100.0, self.read()["gripper.pos"] + by), fps)

    def _grip_to(self, value, fps):
        # the arm joints hold where they ARE: IK moves the arm through the driver, not send(), so self.last can be the
        # pose before an IK move (2026-11-24: a redo's close_jaw after the straight lift drove the arm back down)
        self.last = self.read()
        while abs(self.last["gripper.pos"] - value) > 1e-6:
            self.send({**self.last, "gripper.pos": value})
            time.sleep(1.0 / fps)


def clear_board(session, height=None):
    """After a grasp: lift_clear(), then to the runner's ready pose, out of the fixed cameras' view for the next find.
    Raises real.session.PlanFailed (nothing moved) if a plan fails."""
    import chess

    lift_clear(session, height)
    session.go_ready(chess.Board(None))


def to_ready(session):
    """From wherever the arm is to the runner's ready pose: straight up first (lift_clear) unless it is parked, so the
    jaw cannot sweep through the pieces. Raises real.session.PlanFailed (nothing moved) if a plan fails."""
    import chess

    if not session.at_home():
        lift_clear(session)
    session.go_ready(chess.Board(None))


def lift_clear(session, height=None):
    """Lift the jaw straight up to the hover height (a Cartesian line, so the fingers cannot sweep into the neighbouring
    pieces, which the twin does not know about); nothing if it is already that high."""
    q = session.q_now()
    twin = session.twin
    p, _, _ = twin.kin.tilt_yaw(q[:5])
    z = twin.L.board_top + (height or session.cfg.hover_height_m)
    if p[2] < z - 0.003:
        tilt, _ = twin.kin.tilt_yaw_deg(q[:5])
        session.execute(twin.plan_tcp_jog(q, np.array([p[0], p[1], z]), tilt=tilt))


def frames(session):
    """{'wrist': HxWx3 RGB uint8, 'overhead': ..., 'side': ...} at 640x480, from the runner's cameras (colour-corrected,
    raw; 'side' is the runner's 'diagonal')."""
    import cv2

    return {c: cv2.resize(session.rig[v].latest(raw=True), (IMG_W, IMG_H), interpolation=cv2.INTER_AREA)
            for c, v in CAMS.items()}
