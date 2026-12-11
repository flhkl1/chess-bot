"""THE standard rig calibration procedure (docs/CALIBRATION.md): numbered stages, each with measured numbers and PASS / WARN /
FAIL gates, interactive at the robot AND drivable / watchable by an agent.

  scripts/long_arm/calibrate.sh full  --fen FEN      # after any setup change: preflight, cameras, teach, wrist chain, checkup, loop check
  scripts/long_arm/calibrate.sh check --fen FEN      # every session start: preflight, cameras, checkup, loop check (nothing is written)

Stages (run.py calibrate --stages a,b,c; the shell wrapper runs them in the right processes):
  preflight   no motion  devices, calibration files, servos (status, torque limit, temperature, voltage), USB drops, disk
  cameras     no motion  every camera delivers frames; the fixed cameras find the board lattice; light-square brightness / colour
  teach       MOTION     the closed jaw over 4 spread EMPTY squares, powered; the person (or the agent from the saved wrist photos)
                         nudges it onto each square's centre (f/r = toward the h-file / rank 8, mm); optional slow touch-downs (height)
  fit         no motion  the board model moved onto the taught centres; gates; written only after a yes (backup kept)
  wristchain  MOTION     hover only: the wrist camera sees the taught board from two heights: square size 42 mm, offsets agree
  checkup     MOTION     hover only: the wrist camera measures the board under 6-8 squares spread over the whole board

Monitoring (an agent or a second person): everything goes to <session>/events.jsonl (one JSON per line) and console.log;
<session>/status.json always holds the current stage, the open question and its id. Answer a question from another shell with
  scripts/long_arm/calib_answer.sh 'f+2 r-1'          (writes "<id> <text>" to <session>/answer; a stale id is refused)
or type it in the ROBOT window. E-stop: Space / Esc / q in the ROBOT window while the arm moves, or
  touch ~/Desktop/chess/chess-bot-long-arm/ESTOP      (remove it to re-arm). Every prompt is a powered hold: a prompt left
unanswered for --prompt-timeout seconds (default 600) lifts the jaw and parks the arm."""
from __future__ import annotations

import json
import os
import select
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .calib_fit import GATES, anchor_fit, choose_anchors, gate, parse_jog, touch_fit, wrist_metrics
from .touch import TIP_BELOW_TCP

CALIB_ROOT = Path(os.environ.get("CALIB_ROOT", str(Path.home() / "Desktop/chess/run_logs/calib")))
START_FEN = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"


# ----------------------------------------------------------------------------------------------- journal and questions
class Journal:
    """The session folder: events.jsonl (append-only), status.json (current state, rewritten atomically), console.log, images."""

    def __init__(self, session: str | None):
        self.dir = Path(session) if session else CALIB_ROOT / time.strftime("%Y%m%d_%H%M%S")
        self.dir.mkdir(parents=True, exist_ok=True)
        latest = CALIB_ROOT / "LATEST"
        try:
            CALIB_ROOT.mkdir(parents=True, exist_ok=True)
            tmp = CALIB_ROOT / ".LATEST.tmp"
            tmp.write_text(str(self.dir) + "\n")
            tmp.replace(latest)
        except OSError:
            pass
        self.events = self.dir / "events.jsonl"
        self.status_path = self.dir / "status.json"
        self.console = (self.dir / "console.log").open("a", buffering=1)
        self.status = json.loads(self.status_path.read_text()) if self.status_path.exists() else {"session": str(self.dir)}
        self.status.setdefault("gates", {})
        self.status.setdefault("prompt_id", 0)

    def event(self, kind: str, msg: str = "", **data):
        rec = {"t": round(time.time(), 3), "time": time.strftime("%H:%M:%S"), "kind": kind, "stage": self.status.get("stage"), "msg": msg}
        rec.update({k: _jsonable(v) for k, v in data.items()})
        with self.events.open("a") as f:
            f.write(json.dumps(rec) + "\n")

    def say(self, msg: str, kind: str = "info", **data):
        print(msg, flush=True)
        self.console.write(f"{time.strftime('%H:%M:%S')} {msg}\n")
        self.event(kind, msg, **data)

    def set(self, **kw):
        self.status.update({k: _jsonable(v) for k, v in kw.items()})
        self.status["updated"] = time.strftime("%H:%M:%S")
        tmp = self.status_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.status, indent=1) + "\n")
        tmp.replace(self.status_path)

    def gates(self, stage: str, gates: list[dict]):
        self.status["gates"][stage] = gates
        self.set()
        for g in gates:
            v = g["value"] if g["value"] is not None else "-"
            self.say(f"  [{g['status']:4s}] {g['name']}: {v} {g['unit']} (limit {g['limit']}){'  - ' + g['note'] if g.get('note') else ''}",
                     kind="gate", gate=g)

    def image(self, name: str, rgb) -> str | None:
        if rgb is None:
            return None
        import cv2
        p = self.dir / name
        cv2.imwrite(str(p), cv2.cvtColor(np.asarray(rgb), cv2.COLOR_RGB2BGR))
        self.event("image", name, path=str(p))
        return str(p)


def _jsonable(v):
    if isinstance(v, np.ndarray):
        return v.tolist()
    if isinstance(v, (np.floating, np.integer)):
        return v.item()
    if isinstance(v, dict):
        return {str(k): _jsonable(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_jsonable(x) for x in v]
    return v


def _stdin_live() -> bool:
    try:
        return sys.stdin is not None and not sys.stdin.closed
    except (ValueError, AttributeError):
        return False


class Ask:
    """A question answered from the keyboard (the ROBOT window) or from <session>/answer ("<id> <text>", calib_answer.sh).
    While it waits it logs the servo temperatures every `beat_s` and returns None on timeout (the caller parks)."""

    def __init__(self, j: Journal, timeout_s: float = 600.0, heartbeat=None, beat_s: float = 30.0):
        self.j, self.timeout_s, self.heartbeat, self.beat_s = j, timeout_s, heartbeat, beat_s
        self.answer_path = j.dir / "answer"

    def __call__(self, prompt: str, timeout_s: float | None = None) -> str | None:
        j = self.j
        pid = int(j.status.get("prompt_id", 0)) + 1
        self.answer_path.unlink(missing_ok=True)
        if _stdin_live() and sys.stdin.isatty():
            try:
                import termios
                termios.tcflush(sys.stdin, termios.TCIFLUSH)       # keys typed during the motion are not an answer
            except Exception:                                      # noqa: BLE001
                pass
        j.set(waiting=True, prompt_id=pid, prompt=prompt, asked=time.strftime("%H:%M:%S"), answer_file=str(self.answer_path))
        j.say(f"\n[Q{pid}] {prompt}", kind="ask", prompt_id=pid)
        print("> ", end="", flush=True)
        t0 = last_beat = time.time()
        limit = self.timeout_s if timeout_s is None else timeout_s
        while True:
            ans, src = None, None
            if _stdin_live():
                try:
                    r, _, _ = select.select([sys.stdin], [], [], 0.5)
                except (ValueError, OSError):
                    r = []
                    time.sleep(0.5)
                if r:
                    line = sys.stdin.readline()
                    if line == "":                                  # stdin closed (no terminal): answers come from the file only
                        sys.stdin.close()
                    else:
                        ans, src = line.rstrip("\n"), "keyboard"
            else:
                time.sleep(0.5)
            if ans is None and self.answer_path.exists():
                txt = self.answer_path.read_text().strip()
                self.answer_path.unlink(missing_ok=True)
                head, _, rest = txt.partition(" ")
                if head.isdigit() and int(head) == pid:
                    ans, src = rest.strip(), "file"
                else:
                    j.say(f"  (ignored a stale answer {txt!r}: it is for question {head}, the open one is Q{pid})", kind="stale_answer")
            if ans is not None:
                if src == "file":
                    print(ans, flush=True)
                j.set(waiting=False, last_answer=ans, answered=time.strftime("%H:%M:%S"))
                j.event("answer", ans, prompt_id=pid, source=src)
                return ans
            now = time.time()
            if self.heartbeat is not None and now - last_beat >= self.beat_s:
                last_beat = now
                try:
                    hot = self.heartbeat()
                except Exception as e:                              # noqa: BLE001
                    hot = None
                    j.event("heartbeat_error", str(e))
                if hot:
                    j.say(f"  {hot}: not waiting any longer", kind="warn")
                    j.set(waiting=False)
                    return None
            if now - t0 > limit:
                j.say(f"  no answer to Q{pid} in {limit:.0f} s", kind="timeout", prompt_id=pid)
                j.set(waiting=False)
                return None


# ----------------------------------------------------------------------------------------------- context
@dataclass
class Ctx:
    sess: object
    j: Journal
    ask: Ask
    args: object
    fen: str
    results: dict = field(default_factory=dict)

    @property
    def real(self) -> bool:
        return getattr(self.sess, "driver", None) is not None

    def board(self):
        import chess
        return chess.Board(self.fen)


def temps(sess) -> list[int] | None:
    d = getattr(sess, "driver", None)
    if d is None:
        return None
    from .driver import JOINT_NAMES
    v = d.robot.bus.sync_read("Present_Temperature", normalize=False, num_retry=2)
    return [int(v[m]) for m in JOINT_NAMES]


def make_heartbeat(ctx: Ctx):
    max_c = float(getattr(ctx.args, "max_temp", 65.0))

    def beat():
        t = temps(ctx.sess)
        if t is None:
            return None
        ctx.j.event("temps", "", temps_c=t)
        if max(t) >= max_c:
            return f"a servo is at {max(t)} C (limit {max_c:.0f} C)"
        return None
    return beat


def frame(sess, name):
    cam = (getattr(sess, "rig", None) or {}).get(name)
    if cam is None:
        return None
    try:
        for _ in range(3):
            cam.latest()
            time.sleep(0.04)
        return cam.latest()
    except Exception:                                                # noqa: BLE001
        return None


class NoPlan(RuntimeError):
    """The twin has no plan for a move (nothing moved). Never used for an e-stop."""


def goto(ctx: Ctx, xyz, label: str):
    """A straight TCP move (the twin's jog planner) to xyz (m, robot frame); the jaw roll is kept."""
    sess = ctx.sess
    plan = sess.twin.plan_tcp_jog(sess.q_now(), np.asarray(xyz, float))
    if not plan.ok:
        raise NoPlan(f"cannot plan '{label}': {plan.why}")
    sess.execute(plan)
    ctx.j.event("motion", label, target_m=np.round(np.asarray(xyz, float), 4))


def park(ctx: Ctx, why: str):
    """Up to the transit height over where the jaw is, then home (the arm's rest pose)."""
    sess = ctx.sess
    ctx.j.say(f"PARK ({why}): lifting the jaw, then the rest pose", kind="motion")
    try:
        q = sess.q_now()
        p = sess.twin.tcp_of(q[:5])
        top = float(sess.bm.top_surface_z_mm) / 1000.0
        z = top + float(sess.cfg.hover_height_m)
        if p[2] < z - 0.005:
            goto(ctx, [p[0], p[1], z], "lift before park")
    except Exception as e:                                           # noqa: BLE001
        ctx.j.say(f"  (lift skipped: {e})", kind="warn")
    sess.go_home(ctx.board())


# ----------------------------------------------------------------------------------------------- stages
def stage_preflight(ctx: Ctx) -> list[dict]:
    """No motion. Devices, calibration files, servos, USB drops, disk."""
    import shutil
    import subprocess
    cfg, g = ctx.sess.cfg, []
    for key in ("cam_overhead", "cam_diagonal", "cam_wrist"):
        p = getattr(cfg, key, None)
        if p:
            ok = Path(p).exists()
            g.append(gate(f"{key.replace('cam_', '')} camera plugged in", "yes" if ok else "NO", "yes", ok=ok,
                          warn=(key == "cam_diagonal"), unit="", note=p))
    from .preflight_checks import calibration_files
    probs, lines = calibration_files(cfg)
    for ln in lines:
        ctx.j.say(ln)
    g.append(gate("calibration files present", len(probs), 0, ok=not probs, unit="missing", note="; ".join(probs)))
    if ctx.real:
        from .preflight_checks import hardware_check
        probs, lines = hardware_check(ctx.sess.driver.robot.bus, cfg)
        for ln in lines:
            ctx.j.say(ln)
        g.append(gate("servos (status, torque limit, temperature, voltage)", len(probs), 0, ok=not probs, unit="problems", note="; ".join(probs)))
    else:
        g.append(gate("servos", "dry run", "-", ok=True, unit="", note="not checked: no arm connected"))
    try:
        log = subprocess.run(["journalctl", "-k", "--since", "-20min", "--no-pager"], capture_output=True, text=True, timeout=10).stdout
        drops = sum(1 for ln in log.splitlines() if "USB disconnect" in ln)
        errs = sum(1 for ln in log.splitlines() if "error -71" in ln or "unable to enumerate" in ln)
        g.append(gate("USB disconnects in the last 20 min", drops, 0, warn=True, unit="",
                      note=f"{errs} enumeration errors; a camera that drops off mid-move costs the move (see docs/CALIBRATION.md, USB layout)"))
    except Exception as e:                                           # noqa: BLE001
        g.append(gate("USB log", "unreadable", "-", ok=True, warn=True, unit="", note=str(e)))
    free_gb = shutil.disk_usage(Path.home()).free / 1e9
    g.append(gate("free disk", round(free_gb, 1), 2.0, ok=free_gb >= 2.0, unit="GB"))
    return g


def _lattice():
    """Yuan's camera-pose-free lattice finder, through the board-state service's code (board_state.grids). None if missing."""
    try:
        p = str(Path.home() / "Desktop/chess/run_logs/board_state")
        if p not in sys.path:
            sys.path.insert(0, p)
        import board_state as BS
        return BS
    except Exception:                                                # noqa: BLE001
        return None


def find_board(bgr, BS):
    """The lattice finder on one frame -> (homography square units -> pixels, None) or (None, why)."""
    try:
        Hs, C = BS.grids(bgr)
    except Exception as e:                                           # noqa: BLE001  (the lattice finder raises on a blank frame)
        return None, f"lattice finder failed: {e!r}"[:200]
    return (None, str(C)) if Hs is None else (Hs[0], None)


def light_squares(bgr, BS, H=None):
    """Median BGR of the board's LIGHT squares in a fixed camera's frame, without any camera pose: the lattice gives the 64
    squares, and the brighter of the two colour classes is the light one (whichever corner the lattice named a1; a 90 degree
    naming swaps the classes). Squares with a piece on them (pixels spread widely) are left out. H = a homography found
    earlier on the same fixed camera (find_board): no finder run, so a dark or odd frame still measures.
    -> (bgr array (3,), number of squares used) or (None, why)."""
    import cv2
    if H is None:
        H, why = find_board(bgr, BS)
        if H is None:
            return None, why
    cls = {0: [], 1: []}
    for f in range(8):
        for r in range(8):
            q = np.float32([[[f + .3, r + .3], [f + .7, r + .3], [f + .7, r + .7], [f + .3, r + .7]]])
            pts = cv2.perspectiveTransform(q, H)[0]
            m = np.zeros(bgr.shape[:2], np.uint8)
            cv2.fillConvexPoly(m, np.round(pts).astype(np.int32), 1)
            px = bgr[m.astype(bool)].astype(float)
            if len(px) < 20:
                continue
            cls[(f + r) % 2].append((np.median(px, 0), float(px.std(0).mean())))
    best = None
    for v in cls.values():
        if len(v) < 4:
            continue
        sp = np.array([x for _, x in v])
        keep = sp <= np.median(sp) * 1.8 + 2
        col = np.median(np.array([c for c, _ in v])[keep], 0)
        if best is None or col.mean() > best[0].mean():
            best = (col, int(keep.sum()))
    return best if best is not None else (None, "too few squares in view")


def stage_cameras(ctx: Ctx) -> list[dict]:
    """No motion. Every camera delivers fresh frames; the fixed cameras find the board lattice (camera-pose-free, like the
    board-state service); light squares are bright enough and not colour-cast."""
    g = []
    rig = getattr(ctx.sess, "rig", None) or {}
    if not rig:
        return [gate("cameras open", "none", "-", ok=False, unit="", note="run without --no-cameras")]
    BS = _lattice()
    if BS is None:
        g.append(gate("lattice finder importable", "no", "yes", ok=False, warn=True, unit="", note="~/Desktop/chess/run_logs/board_state"))
    for name, cam in rig.items():
        n, t0, last = 0, time.time(), None
        while time.time() - t0 < 2.0:
            try:
                f = cam.latest()
            except Exception:                                        # noqa: BLE001
                f = None
            if f is not None and (last is None or not np.array_equal(f[::64, ::64], last[::64, ::64])):
                n += 1
                last = f
            time.sleep(0.05)
        fps = n / 2.0
        g.append(gate(f"{name}: fresh frames", round(fps, 1), ">= 5/s", ok=fps >= 5, warn=(name == "diagonal"), unit="/s"))
        if last is None:
            continue
        ctx.j.image(f"camera_{name}.jpg", last)
        if name == "wrist" or BS is None:
            continue
        import cv2
        bgr = cv2.cvtColor(np.asarray(last), cv2.COLOR_RGB2BGR)
        try:
            Hs, C = BS.grids(bgr)
        except Exception as e:                                       # noqa: BLE001  (raises on a blank / black frame)
            Hs, C = None, f"lattice finder failed: {e!r}"[:200]
        ok = Hs is not None
        g.append(gate(f"{name}: board lattice found", "yes" if ok else "no", "yes", ok=ok, warn=(name == "diagonal"), unit="",
                      note="" if ok else f"{C}: the board-state service cannot read this camera (aim, light, or focus)"))
        if ok:
            col, n_sq = light_squares(bgr, BS)
            if col is not None:
                b, gg, r = col
                ylum = float(0.114 * b + 0.587 * gg + 0.299 * r)
                cast = float(abs(b / gg - 1) + abs(r / gg - 1))
                g.append(gate(f"{name}: light-square brightness", round(ylum), "120-235", ok=120 <= ylum <= 235, warn=True, unit="/255",
                              note=f"{n_sq} light squares; run the colour stage (calibrate.sh colour) if outside"))
                g.append(gate(f"{name}: colour cast |B/G-1|+|R/G-1|", round(cast, 3), 0.6, warn=True, unit="",
                              note="run the colour stage (calibrate.sh colour) if large; the light changes between day and night"))
    st = Path.home() / "Desktop/chess/run_logs/board_state/state.json"
    if st.exists():
        try:
            d = json.loads(st.read_text())
            age = time.time() - float(d.get("t", 0))
            g.append(gate("board-state service fresh", round(age, 1), 20.0, warn=True, unit="s",
                          note=f"tracked {d.get('fen', '?')}; the game reads this file (--board-state)"))
        except Exception as e:                                       # noqa: BLE001
            g.append(gate("board-state service", "unreadable", "-", ok=False, warn=True, unit="", note=str(e)))
    else:
        g.append(gate("board-state service", "not running", "running", ok=False, warn=True, unit="",
                      note="start it before the game (it needs the cameras' live frames)"))
    return g


def stage_colour(ctx: Ctx) -> list[dict]:
    """No motion. White balance and brightness of each fixed camera for the light NOW, with the board's light squares as
    the white reference, found without a camera pose (so a moved camera is fine). As white_balance.py: auto white balance
    and auto exposure off; brightness (overhead: gain, side: exposure) until the light squares' brightest channel is at
    TARGET; the colour temperature that makes them most neutral; software gains to exact neutral. The controls are set
    with v4l2-ctl while the session streams. Writes calib/camera_color.json (dated backup) after a typed y; otherwise
    the old settings come back."""
    import cv2
    import shutil
    import subprocess
    from .white_balance import TARGET, TEMPS, settings_path
    j, cfg = ctx.j, ctx.sess.cfg
    rig = getattr(ctx.sess, "rig", None) or {}
    BS = _lattice()
    if BS is None:
        return [gate("lattice finder importable", "no", "yes", ok=False, unit="", note="~/Desktop/chess/run_logs/board_state")]
    if shutil.which("v4l2-ctl") is None:
        return [gate("v4l2-ctl installed", "no", "yes", ok=False, unit="", note="sudo apt install v4l-utils")]
    path = settings_path(cfg)
    old = json.loads(path.read_text()) if path.exists() else {}
    new = json.loads(json.dumps(old))
    bright = {"overhead": ("gain", 0, 255), "diagonal": ("exposure_time_absolute", 20, 1000)}
    g, touched = [], {}

    def ctl(dev, **kw):
        subprocess.run(["v4l2-ctl", "-d", dev, "-c", ",".join(f"{k}={v}" for k, v in kw.items())],
                       capture_output=True, text=True, timeout=5)

    def ctl_get(dev):
        out = subprocess.run(["v4l2-ctl", "-d", dev, "-C", "gain,exposure_time_absolute,white_balance_temperature"],
                             capture_output=True, text=True, timeout=5).stdout
        return {k.strip(): int(v) for k, v in (ln.split(":", 1) for ln in out.splitlines() if ":" in ln) if v.strip().lstrip("-").isdigit()}

    def grab(cam):
        time.sleep(0.8)                                              # frames under the new controls
        fr = []
        for _ in range(3):
            try:
                fr.append(np.asarray(cam.latest(), np.float32))
            except Exception:                                        # noqa: BLE001
                pass
            time.sleep(0.12)
        return None if not fr else cv2.cvtColor(np.median(np.array(fr), 0).astype(np.uint8), cv2.COLOR_RGB2BGR)

    where = {}                                                       # view -> the board's homography (the camera is fixed)

    def measure(cam, view=None):
        img = grab(cam)
        return (None, "no frame") if img is None else light_squares(img, BS, where.get(view))

    def locate(cam, view, dev, saved_ctl):
        """The board in this camera: up to 10 frames as the camera is set now, then (a lamp-lit room can be too dark for the
        finder under the saved exposure) up to 12 frames under auto exposure; the saved controls come back either way."""
        why = "no frame"
        for auto in (False, True):
            if auto:
                ctl(dev, auto_exposure=3, white_balance_automatic=1)
                time.sleep(2.5)
            for _ in range(12 if auto else 10):
                img = grab(cam)
                if img is None:
                    continue
                H, why = find_board(img, BS)
                if H is not None:
                    if auto:
                        ctl(dev, **{k: v for k, v in saved_ctl.items()})
                    j.say(f"  {view}: board found{' (under auto exposure)' if auto else ''}")
                    return H, None
        ctl(dev, **{k: v for k, v in saved_ctl.items()})
        return None, why

    for view in ("overhead", "diagonal"):
        cam, dev = rig.get(view), getattr(cfg, f"cam_{view}", None)
        if cam is None or not dev or not Path(dev).exists():
            g.append(gate(f"{view}: colour tuned", "no camera", "-", ok=False, warn=True, unit=""))
            continue
        saved_ctl = ctl_get(dev)
        H, why = locate(cam, view, dev, saved_ctl)
        if H is None:
            g.append(gate(f"{view}: colour tuned", "board not found", "-", ok=False, warn=True, unit="", note=str(why)))
            continue
        where[view] = H
        before, why = measure(cam, view)
        if before is None:
            g.append(gate(f"{view}: colour tuned", "light squares not measured", "-", ok=False, warn=True, unit="", note=str(why)))
            continue
        saved_colour, saved_live = cam.colour, getattr(cam, "_live", None)
        touched[view] = (cam, dev, saved_colour, saved_ctl)
        cam.colour = {}                                              # raw frames while tuning
        if hasattr(cam, "_live"):
            cam._live = None                                         # the board-state service does not see the sweep
        try:
            name, lo, hi = bright[view]
            ctl(dev, white_balance_automatic=0, auto_exposure=1)
            if view == "overhead":
                ctl(dev, exposure_time_absolute=int(old.get(view, {}).get("exposure", 156)))

            def set_brightness():
                a, b_ = lo, hi
                for _ in range(8):
                    mid = int(round((a + b_) / 2))
                    ctl(dev, **{name: mid})
                    c, _ = measure(cam, view)
                    v = -1 if c is None else float(np.max(c))
                    j.say(f"  {view} {name} {mid}: light squares {v:.0f}")
                    a, b_ = (mid, b_) if v < TARGET else (a, mid)
                    if b_ - a < 2:
                        break
                val = int(round((a + b_) / 2))
                ctl(dev, **{name: val})
                return val
            ctl(dev, white_balance_temperature=4300)
            set_brightness()
            sweep = []
            for t in TEMPS:
                ctl(dev, white_balance_temperature=t)
                c, _ = measure(cam, view)
                if c is None:
                    continue
                cs = abs(c[0] / c[1] - 1) + abs(c[2] / c[1] - 1)
                sweep.append((cs, t, c))
                j.say(f"  {view} {t} K: light squares BGR {np.round(c).tolist()}, cast {cs:.2f}")
            if not sweep:
                raise RuntimeError("the board was not found during the sweep")
            _, t, c = min(sweep, key=lambda x: x[0])
            ctl(dev, white_balance_temperature=t)
            if float(np.max(c)) > 245:
                set_brightness()
            c, why = measure(cam, view)
            if c is None:
                raise RuntimeError(f"light squares not measured after tuning: {why}")
            gains = (c.mean() / c).tolist()
            cur = ctl_get(dev)
            new[view] = dict(wb_temperature=int(t), gains_bgr=[round(x, 4) for x in gains],
                             exposure=int(cur.get("exposure_time_absolute", old.get(view, {}).get("exposure", 156))),
                             gain=int(cur.get("gain", 0)), light_squares_bgr_raw=[round(float(x), 1) for x in c],
                             measured=time.strftime("%Y-%m-%d %H:%M"), how="calibrate.py colour (lattice, no camera pose)")
            cam.colour = {**saved_colour, view: new[view]}
            after, _ = measure(cam, view)
        except Exception as e:                                       # noqa: BLE001
            j.say(f"  {view}: tuning failed ({e}); the old settings stay", kind="warn")
            cam.colour = saved_colour
            ctl(dev, **{k: v for k, v in saved_ctl.items()})
            touched.pop(view, None)
            g.append(gate(f"{view}: colour tuned", "failed", "-", ok=False, warn=True, unit="", note=str(e)))
            continue
        finally:
            if hasattr(cam, "_live"):
                cam._live = saved_live

        def stats(col):
            b, gg, r = col
            return round(float(0.114 * b + 0.587 * gg + 0.299 * r)), round(float(abs(b / gg - 1) + abs(r / gg - 1)), 3)
        yb, cb = stats(before)
        ya, ca = (None, None) if after is None else stats(after)
        j.say(f"COLOUR {view}: {new[view]['wb_temperature']} K, {name} {new[view]['gain' if name == 'gain' else 'exposure']}, "
              f"gains BGR {new[view]['gains_bgr']}: light squares brightness {yb} -> {ya}, cast {cb} -> {ca}", kind="measure")
        g.append(gate(f"{view}: colour cast after tuning", ca, 0.15, ok=ca is not None and ca <= 0.15, warn=True, unit="",
                      note=f"before: {cb} (a WARN: colour never blocks the arm's calibration)"))
        g.append(gate(f"{view}: light-square brightness after tuning", ya, "150-235", ok=ya is not None and 150 <= ya <= 235,
                      warn=True, unit="/255", note=f"before: {yb}"))
        ctx.j.image(f"colour_{view}_after.jpg", np.asarray(cam.latest()))
    if touched:
        a = ctx.ask(f"Write the new camera colour settings ({', '.join(touched)}) to {path.name}? (the old file is kept as a dated "
                    "backup; the game and the board-state reader use it) y = write | Enter = no, put the old settings back")
        if a is not None and a.strip().lower() == "y":
            if path.exists():
                bak = path.with_name(path.name + time.strftime(".bak-%Y%m%d_%H%M%S"))
                shutil.copy2(path, bak)
            path.write_text(json.dumps(new, indent=1) + "\n")
            j.say(f"  written {path}", kind="measure")
            g.append(gate("camera colour written", "yes", "-", ok=True, unit=""))
        else:
            for view, (cam, dev, saved_colour, saved_ctl) in touched.items():
                cam.colour = saved_colour
                ctl(dev, **{k: v for k, v in saved_ctl.items()})
            g.append(gate("camera colour written", "no", "-", ok=True, warn=True, unit="", note="the old settings are back"))
    return g


def _photos(ctx: Ctx, tag: str):
    w = ctx.j.image(f"{tag}_wrist.jpg", frame(ctx.sess, "wrist"))
    o = ctx.j.image(f"{tag}_overhead.jpg", frame(ctx.sess, "overhead"))
    return w, o


def _camera_hint(ctx: Ctx, cur, center):
    """The wrist camera's view of the lattice here -> a suggested jog (mm, board directions), or None."""
    from .wrist_board import WristBoard
    f = frame(ctx.sess, "wrist")
    if f is None:
        return None, "no wrist frame"
    wb = WristBoard(ctx.sess.twin, ctx.sess.cfg, ctx.sess.bm)
    info = wb.look(f, ctx.sess.q_now()[:5])
    m = wrist_metrics(info["offsets"])
    if m["n"] < 3:
        return None, f"the wrist camera confirmed only {m['n']} lattice corners here (it searches +-0.55 square around the model)"
    tgt = np.array([center[0] + m["dx"] / 1000.0, center[1] + m["dy"] / 1000.0])
    d = tgt - np.asarray(cur[:2])
    bm = ctx.sess.bm
    fd, rd = np.asarray(bm.files_dir, float)[:2], np.asarray(bm.ranks_dir, float)[:2]
    fmm, rmm = float(d @ fd / np.linalg.norm(fd)) * 1000, float(d @ rd / np.linalg.norm(rd)) * 1000
    return f"f{fmm:+.1f} r{rmm:+.1f}", f"{m['n']} corners, board here {m['dx']:+.1f}/{m['dy']:+.1f} mm (x/y) from the model"


def _touch_down(ctx: Ctx, cur, sq) -> float | None:
    """Slow powered touch-down at `cur` xy: 1 mm per Enter, a load jump stops it and asks. -> commanded TCP z (mm) at contact."""
    sess, ask, j = ctx.sess, ctx.ask, ctx.j
    base = sess.driver.read_load() if ctx.real else None
    start = np.array(cur, float)
    p = start.copy()
    # the twin does not stop the jaw at the board: the limit is the board model's top minus touch_below_mm (default 10 mm), so a
    # missed "t" presses at most that far into the board
    max_down = (float(getattr(ctx.args, "low_mm", 15.0)) + float(getattr(ctx.args, "touch_below_mm", 10.0))) / 1000.0
    j.say(f"TOUCH-DOWN {sq}: 1 mm per Enter. Slide a sheet of paper under the jaw tip: type t the moment it pinches the paper. "
          f"u = back up and stop. At most {max_down * 1000:.0f} mm down.", kind="motion")
    while True:
        a = ask(f"touch {sq}: Enter = 1 mm down | 2..5 = that many mm | t = touching now | u = up, stop  "
                f"(the jaw is {(start[2] - p[2]) * 1000:.0f} mm below where it started)")
        if a is None or a.strip().lower() in ("u", "up", "abort", "q"):
            goto(ctx, start, "touch: back up")
            return None
        a = a.strip().lower()
        if a == "t":
            z = p[2] * 1000.0
            j.say(f"  {sq}: contact at commanded TCP z {z:.1f} mm", kind="measure", square=sq, z_mm=z)
            goto(ctx, start, "touch: back up")
            return z
        step = 1.0 if a == "" else (float(a) if a.replace(".", "", 1).isdigit() else None)
        if step is None or not 0 < step <= 5:
            j.say("  ?  (Enter, a number 1-5, t or u)")
            continue
        if start[2] - (p[2] - step / 1000.0) > max_down:
            j.say(f"  that is more than {max_down * 1000:.0f} mm below the start ({float(getattr(ctx.args, 'touch_below_mm', 10.0)):.0f} mm "
                  "below the board model's top): if it still has not touched, the model is badly off in height. t or u", kind="warn")
            continue
        q = p.copy()
        q[2] -= step / 1000.0
        try:
            goto(ctx, q, f"touch: down {step:.0f} mm")
        except NoPlan as e:                    # the planner refuses (nothing moved): the jaw would go into the board model
            j.say(f"  the planner will not go lower ({e}): the jaw tip is at the board model's top here. If it has not "
                  "touched yet, the board is lower than the model: type t only when it touches; u = up", kind="warn")
            continue
        p = q
        if base is not None:
            ld = sess.driver.read_load()
            dl = np.abs(ld[1:4] - base[1:4]).max()
            if dl > float(getattr(ctx.args, "touch_load_pct", 8.0)):
                j.say(f"  the servo load changed by {dl:.1f} % (lift/elbow/wrist): the jaw may be touching", kind="warn", load=ld.tolist())


def stage_teach(ctx: Ctx) -> list[dict]:
    """MOTION. Teach the board: the closed jaw over the centres of spread EMPTY squares, with the arm powered."""
    sess, j, ask = ctx.sess, ctx.j, ctx.ask
    bm, cfg = sess.bm, sess.cfg
    anchors = ctx.args.anchors.split(",") if ctx.args.anchors else choose_anchors(ctx.fen, 4)
    board = ctx.board()
    for a in anchors:
        import chess
        if board.piece_at(chess.parse_square(a)) is not None:
            return [gate(f"anchor {a} is empty", "occupied", "empty", ok=False, unit="", note="teach only on empty squares")]
    top = float(bm.top_surface_z_mm) / 1000.0
    z_hi = top + float(cfg.hover_height_m)                                 # clears a king
    low_mm = float(getattr(ctx.args, "low_mm", 15.0))
    z_lo = top + TIP_BELOW_TCP + low_mm / 1000.0                          # the jaw tip low_mm above the model's top
    j.set(stage="teach", anchors=anchors)
    j.say(f"TEACH: anchors {', '.join(anchors)}. For each: the arm goes {cfg.hover_height_m * 1000:.0f} mm above the square "
          f"(where the board model says it is), you nudge it over the square's centre, it goes down to {low_mm:.0f} mm, you centre it "
          "exactly, Enter records it. f = toward the h-file, r = toward rank 8 (mm); x / y / z = the robot frame.", kind="motion")
    a = ask(f"MOTION next: quarter speed from the rest pose to {anchors[0]} ({cfg.hover_height_m * 1000:.0f} mm up). "
            "Hands clear, someone at the power switch. Enter = go | q = stop here")
    if a is None or a.strip().lower() == "q":
        return [gate("teach", "stopped", "-", ok=False, unit="", note="stopped before any motion")]
    taught, meas, touches, skipped = {}, {}, {}, []
    first = True
    for sq in anchors:
        c = np.asarray(bm.square_center(sq), float) / 1000.0
        center = np.array([c[0], c[1], z_hi])
        cur = center.copy()
        try:
            if first:
                sess.hover_squares(board, [sq], height=float(cfg.hover_height_m))
                first = False
            else:
                q = sess.q_now()
                p = sess.twin.tcp_of(q[:5])
                if p[2] < z_hi - 0.005:
                    goto(ctx, [p[0], p[1], z_hi], "up to the transit height")
                goto(ctx, cur, f"over {sq} (high)")
        except Exception as e:                                       # noqa: BLE001
            j.say(f"  cannot reach {sq}: {e}", kind="error")
            skipped.append(sq)
            continue
        _photos(ctx, f"teach_{sq}_high")
        hi_total = np.zeros(3)
        phase, lo_total, done = "high", np.zeros(3), False
        while not done:
            if phase == "high":
                a = ask(f"TEACH {sq} (high): is the jaw above the centre of {sq}? Enter = yes, go down to {low_mm:.0f} mm | "
                        "f+N r+N (mm, <= 20 per line) | cam = ask the wrist camera | photo | skip | abort")
            else:
                a = ask(f"TEACH {sq} (low, {low_mm:.0f} mm): centre the jaw tip on {sq}'s centre. Enter = record | "
                        "f/r/x/y+-N (mm, <= 5 per line) | cam | photo | touch | up | skip | abort")
            if a is None:
                park(ctx, "no answer")
                return [gate("teach", "timed out", "-", ok=False, unit="", note="parked")] + _teach_gates(ctx, taught, meas, touches)
            a = a.strip().lower()
            if a == "abort":
                park(ctx, "abort")
                return [gate("teach", "aborted", "-", ok=False, unit="")] + _teach_gates(ctx, taught, meas, touches)
            if a == "skip":
                skipped.append(sq)
                break
            if a == "photo":
                w, o = _photos(ctx, f"teach_{sq}_{phase}_{time.strftime('%H%M%S')}")
                j.say(f"  photos: {w} {o}")
                continue
            if a == "cam":
                hint, why = _camera_hint(ctx, cur, c)
                j.say(f"  wrist camera: {why}" + (f" -> suggested jog: {hint}" if hint else ""), kind="hint", hint=hint)
                continue
            if a == "up" and phase == "low":
                goto(ctx, [cur[0], cur[1], z_hi], "up")
                cur[2] = z_hi
                phase = "high"
                continue
            if a == "touch" and phase == "low":
                if not ctx.real:
                    j.say("  (dry run: no touch-down)")
                    continue
                z = _touch_down(ctx, cur, sq)
                if z is not None:
                    touches[sq] = z
                continue
            if a == "" and phase == "high":
                goto(ctx, [cur[0], cur[1], z_lo], f"down over {sq}")
                cur[2] = z_lo
                phase = "low"
                _photos(ctx, f"teach_{sq}_low")
                continue
            if a == "" and phase == "low":
                q = sess.q_now()
                taught[sq] = (cur * 1000.0).tolist()
                meas[sq] = (np.asarray(sess.twin.tcp_of(q[:5])) * 1000.0).tolist()
                gap = np.linalg.norm(np.asarray(taught[sq][:2]) - np.asarray(meas[sq][:2]))
                j.say(f"  {sq}: recorded commanded TCP {np.round(taught[sq], 1).tolist()} mm (measured-joint FK {np.round(meas[sq], 1).tolist()}, "
                      f"xy gap {gap:.1f} mm); jogged {np.round((cur - center)[:2] * 1000, 1).tolist()} mm from the model",
                      kind="measure", square=sq, cmd_mm=taught[sq], meas_mm=meas[sq])
                _photos(ctx, f"teach_{sq}_recorded")
                a2 = ask(f"touch down on {sq} too (measures the board height, slow, ~1 min)? t = yes | Enter = no")
                if a2 is not None and a2.strip().lower() == "t":
                    z = _touch_down(ctx, cur, sq)
                    if z is not None:
                        touches[sq] = z
                goto(ctx, [cur[0], cur[1], z_hi], f"up from {sq}")
                cur[2] = z_hi
                done = True
                continue
            d = parse_jog(a, bm.files_dir, bm.ranks_dir)
            if d is None:
                j.say("  ?  (see the choices above)")
                continue
            step_max = 0.020 if phase == "high" else 0.005
            tot = hi_total if phase == "high" else lo_total
            tot_max = 0.100 if phase == "high" else 0.012
            if np.abs(d).max() > step_max + 1e-9:
                j.say(f"  at most {step_max * 1000:.0f} mm per line at this height")
                continue
            if np.linalg.norm((tot + d)[:2]) > tot_max:
                j.say(f"  more than {tot_max * 1000:.0f} mm from where this height started: "
                      + ("the board model is very far off; re-check the square" if phase == "high" else "go up and re-centre high"))
                continue
            if phase == "low" and d[2] < -1e-9:
                j.say("  no z- at this height (use touch for the slow touch-down)")
                continue
            tot += d
            cur = cur + d
            goto(ctx, cur, f"jog {a}")
    park(ctx, "teach done")
    ctx.results["teach"] = dict(taught=taught, meas=meas, touches=touches, skipped=skipped)
    (j.dir / "teach.json").write_text(json.dumps(_jsonable(ctx.results["teach"]), indent=1) + "\n")
    return _teach_gates(ctx, taught, meas, touches)


def _teach_gates(ctx, taught, meas, touches):
    g = [gate("anchors taught", len(taught), ">= 3", ok=len(taught) >= 3, unit="")]
    if meas:
        gaps = [float(np.linalg.norm(np.asarray(taught[k][:2]) - np.asarray(meas[k][:2]))) for k in taught]
        g.append(gate("commanded vs measured-joint TCP (xy, worst)", round(max(gaps), 1), 10.0, warn=True,
                      note="servo compliance / lag at the hold; recorded, not corrected here"))
    return g


def stage_fit(ctx: Ctx) -> list[dict]:
    """No motion. The board model onto the taught centres; written (with a backup) only after a yes."""
    j, sess = ctx.j, ctx.sess
    tp = j.dir / "teach.json"
    if not tp.exists():
        return [gate("teach.json", "missing", "present", ok=False, unit="", note="run the teach stage first")]
    t = json.loads(tp.read_text())
    taught = {k: v for k, v in t["taught"].items()}
    bm = sess.bm
    hover_mm = TIP_BELOW_TCP * 1000.0 + float(getattr(ctx.args, "low_mm", 15.0))
    try:
        new, rep = anchor_fit(bm, taught, hover_mm=hover_mm)
    except ValueError as e:
        return [gate("fit", "impossible", "-", ok=False, unit="", note=str(e))]
    j.say(f"FIT: shift {rep['shift_mm']} mm, yaw {rep['yaw_deg']:+.2f} deg, scale {rep['scale_ratio']:.4f}, residuals {rep['residuals_mm']}",
          kind="measure", fit=rep)
    gates = rep["gates"]
    if t.get("touches"):
        trep = touch_fit(bm, t["touches"], TIP_BELOW_TCP * 1000.0)
        j.say(f"TOUCH: board top per touch {trep['tops_mm']} mm (model {bm.top_surface_z_mm:.1f}); dz {trep['dz_mm']:+.1f} mm, "
              f"spread {trep['spread_mm']:.1f} mm", kind="measure", touch=trep)
        gates += trep["gates"]
    (j.dir / "fit.json").write_text(json.dumps(_jsonable(rep), indent=1) + "\n")
    j.gates("fit", gates)
    if any(g_["status"] == "FAIL" for g_ in gates):
        j.say("FIT FAILED: the board model is NOT changed. Re-teach the anchor the gates name (calibrate.sh teach), then fit again.", kind="error")
        return gates
    a = ctx.ask(f"Write the new board position to {sess.cfg.board_model}? (the old one is kept as a dated backup) y = write | Enter = no")
    if a is None or a.strip().lower() != "y":
        j.say("  not written", kind="info")
        return gates + [gate("board model written", "no", "yes", ok=False, warn=True, unit="")]
    p = Path(sess.cfg.board_model)
    bak = p.with_name(p.name + ".bak-" + time.strftime("%Y%m%d_%H%M%S"))
    bak.write_text(p.read_text())
    from dataclasses import replace as _replace
    new = _replace(new, notes={**(new.notes or {}), "calibrate_" + time.strftime("%Y%m%d_%H%M"): {
        "method": "powered jog-teach of square centres (ik_chess/real/calibrate.py)", "session": str(j.dir),
        "anchors": list(taught), "residuals_mm": rep["residuals_mm"], "yaw_deg": rep["yaw_deg"], "shift_mm": rep["shift_mm"],
        "scale_ratio": rep["scale_ratio"], "backup": str(bak)}})
    new.save(p)
    j.say(f"  written {p} (backup {bak})", kind="write", path=str(p), backup=str(bak))
    return gates + [gate("board model written", "yes", "yes", ok=True, unit="")]


def _wrist_looks(ctx: Ctx, squares, height):
    """Hover (never descending) over each square at `height` (TCP above the board, m), planned against the REAL position,
    and let the wrist camera measure the board lattice there (wrist_board.WristBoard.look). -> {square: wrist_metrics}."""
    import cv2
    from .wrist_board import WristBoard
    sess, j = ctx.sess, ctx.j
    board = ctx.board()
    wb = WristBoard(sess.twin, sess.cfg, sess.bm)
    king_clear = sess.twin.L.piece_height("king") + TIP_BELOW_TCP + 0.004
    floor = sess.twin.L.top_max + min(height, king_clear + 0.015) - 0.015       # as Session.hover_squares: transits stay above a king
    sess.go_ready(board)
    per = {}
    for sq in squares:
        q0 = sess.q_now()
        sess.execute(sess.twin.plan_hover(board, [sq], q0, height, False), floor=floor, lock=q0[5])
        time.sleep(float(getattr(ctx.args, "settle_s", 0.8)))
        q = np.median(np.array([sess.q_now() for _ in range(3)]), 0)
        f = frame(sess, "wrist")
        if f is None:
            per[sq] = wrist_metrics([])
            j.say(f"  {sq}: no wrist frame", kind="warn")
            continue
        info = wb.look(f, q[:5])
        m = wrist_metrics(info["offsets"])
        m["coarse_mm"] = info.get("coarse_mm")
        per[sq] = m
        tag = f"look_{sq}_{int(round(height * 1000))}"
        cv2.imwrite(str(j.dir / f"{tag}.jpg"), cv2.cvtColor(np.asarray(info["vis"]), cv2.COLOR_RGB2BGR))
        j.event("look", tag, square=sq, height_m=height, q=q[:5], metrics=m,
                corners=[[c[0], c[1], c[2], c[3]] for c in info.get("corners", [])])
    return per, None


def stage_wristchain(ctx: Ctx) -> list[dict]:
    """MOTION, hover only. The wrist camera over two taught squares from two heights: does it see the board where the jaw
    was taught, at the right size, the same from both heights? (If not, the game's wrist loop cannot find the board.)"""
    import chess
    board = ctx.board()
    t = json.loads((ctx.j.dir / "teach.json").read_text()) if (ctx.j.dir / "teach.json").exists() else {}
    sqs = list((t.get("taught") or {}).keys())[:2] or [s for s in ("c4", "f5") if board.piece_at(chess.parse_square(s)) is None]
    hs = [float(h) for h in str(getattr(ctx.args, "chain_heights", "0.09,0.15")).split(",")]
    a = ctx.ask(f"MOTION next: hover only (never descends), quarter speed, over {', '.join(sqs)} at {', '.join(f'{h * 1000:.0f}' for h in hs)} mm, "
                "a wrist photo at each, then home. Enter = go | q = skip this stage")
    if a is None or a.strip().lower() == "q":
        return [gate("wrist chain", "skipped", "-", ok=False, warn=True, unit="")]
    res = {}
    for h in hs:
        per, _ = _wrist_looks(ctx, sqs, h)
        for sq, m in per.items():
            res[(sq, h)] = m
            ctx.j.say(f"  {sq} at {h * 1000:.0f} mm: {m}", kind="measure", square=sq, height_m=h, metrics=m)
    park(ctx, "wrist chain done")
    g = []
    for (sq, h), m in res.items():
        tag = f"{sq}@{h * 1000:.0f}mm"
        g.append(gate(f"{tag}: lattice corners confirmed", m["n"], f">= {GATES['wrist_min_corners']}", ok=m["n"] >= GATES["wrist_min_corners"], unit=""))
        if m["n"]:
            g.append(gate(f"{tag}: board offset from the model", m["offset"], GATES["wrist_offset_mm"]))
        if m["scale"] is not None:
            g.append(gate(f"{tag}: square size vs 42 mm", round((m["scale"] - 1) * 100, 2), GATES["wrist_scale_tol"] * 100, unit="%"))
    for sq in sqs:
        ms = [res[(sq, h)] for h in hs if res.get((sq, h), {}).get("n")]
        if len(ms) >= 2:
            d = float(np.hypot(ms[0]["dx"] - ms[1]["dx"], ms[0]["dy"] - ms[1]["dy"]))
            g.append(gate(f"{sq}: same offset from both heights", round(d, 2), GATES["wrist_height_consistency_mm"],
                          note="differs: the wrist hand-eye or the arm's angles are off (fix that before the game; docs/CALIBRATION.md)"))
    ctx.results["wristchain"] = {f"{k[0]}@{k[1]}": v for k, v in res.items()}
    (ctx.j.dir / "wristchain.json").write_text(json.dumps(_jsonable(ctx.results["wristchain"]), indent=1) + "\n")
    return g


def checkup_squares(fen: str) -> list[str]:
    """Spread over the WHOLE board, back ranks included (pieces there are fine: hover only, the camera sees the lattice around)."""
    return ["b2", "g2", "d4", "e5", "b7", "g7", "a5", "h4"]


def stage_checkup(ctx: Ctx) -> list[dict]:
    """MOTION, hover only. The wrist camera measures the board under squares spread over the whole board."""
    sqs = ctx.args.checkup_squares.split(",") if getattr(ctx.args, "checkup_squares", None) else checkup_squares(ctx.fen)
    h = float(getattr(ctx.args, "checkup_height", 0.12))
    a = ctx.ask(f"MOTION next: hover only (never descends), quarter speed, {h * 1000:.0f} mm over {', '.join(sqs)}, a wrist photo at each, "
                "then home. Enter = go | q = skip this stage")
    if a is None or a.strip().lower() == "q":
        return [gate("checkup", "skipped", "-", ok=False, warn=True, unit="")]
    per, _ = _wrist_looks(ctx, sqs, h)
    park(ctx, "checkup done")
    g = []
    for sq, m in per.items():
        ctx.j.say(f"  {sq}: {m}", kind="measure", square=sq, metrics=m)
        if m["n"] < 3:
            g.append(gate(f"{sq}: lattice corners confirmed", m["n"], ">= 3", ok=False, unit="",
                          note="the board is not where the model says (or the wrist camera chain is off)"))
        else:
            g.append(gate(f"{sq}: board offset from the model", m["offset"], GATES["checkup_offset_mm"]))
    ctx.results["checkup"] = per
    (ctx.j.dir / "checkup.json").write_text(json.dumps(_jsonable(per), indent=1) + "\n")
    return g


STAGES = {"preflight": (stage_preflight, False), "cameras": (stage_cameras, False), "colour": (stage_colour, False),
          "teach": (stage_teach, True),
          "fit": (stage_fit, False), "wristchain": (stage_wristchain, True), "checkup": (stage_checkup, True)}


def run(sess, args) -> int:
    """Run args.stages in order. -> exit code: 0 all PASS/WARN, 1 a FAIL (the procedure stopped there), 2 stopped by the person."""
    j = Journal(args.session)
    fen = args.fen or START_FEN
    ctx = Ctx(sess, j, None, args, fen)
    ctx.ask = Ask(j, timeout_s=float(args.prompt_timeout), heartbeat=make_heartbeat(ctx))
    sess.input = lambda prompt="": ctx.ask(prompt) or ""
    stages = [s.strip() for s in args.stages.split(",") if s.strip()]
    j.set(stage=None, stages=stages, fen=fen, mode=("REAL" if ctx.real else "dry run"), pid=os.getpid(), state="running")
    j.say(f"CALIBRATION session {j.dir} ({'REAL ARM' if ctx.real else 'dry run, twin only'}), stages {', '.join(stages)}, position {fen}", kind="start")
    code = 0
    try:
        for name in stages:
            fn, moves = STAGES[name]
            j.set(stage=name)
            j.say(f"\n=== STAGE {name}{' (MOTION)' if moves else ' (no motion)'} ===", kind="stage_start")
            gates = fn(ctx)
            if name != "fit":
                j.gates(name, gates)
            fails = [g for g in gates if g["status"] == "FAIL"]
            j.event("stage_end", name, n_fail=len(fails))
            if fails:
                j.say(f"STAGE {name}: FAIL ({len(fails)}): " + "; ".join(g["name"] for g in fails), kind="stage_fail")
                if not args.keep_going:
                    a = ctx.ask(f"{name} FAILED. c = continue anyway (the result will say so) | Enter = stop here")
                    if a is None or a.strip().lower() != "c":
                        code = 1
                        break
                    j.event("forced", name)
                code = 1
            else:
                j.say(f"STAGE {name}: PASS" + (" (with warnings)" if any(g["status"] == "WARN" for g in gates) else ""), kind="stage_pass")
    except KeyboardInterrupt:
        j.say("stopped (Ctrl-C)", kind="stopped")
        code = 2
    except Exception as e:                                           # noqa: BLE001
        j.say(f"ERROR: {type(e).__name__}: {e}", kind="error")
        code = 1
        raise
    finally:
        j.set(state="finished", exit_code=code, waiting=False)
        write_report(j)
    return code


def write_report(j: Journal):
    st = j.status
    lines = [f"# Calibration session {Path(j.dir).name}", "", f"- position: `{st.get('fen')}`", f"- mode: {st.get('mode')}",
             f"- stages: {', '.join(st.get('stages') or [])}", f"- exit code: {st.get('exit_code')}", ""]
    for stage, gates in (st.get("gates") or {}).items():
        lines.append(f"## {stage}")
        lines.append("")
        lines.append("| | check | value | limit | note |")
        lines.append("|---|---|---|---|---|")
        for g in gates:
            lines.append(f"| {g['status']} | {g['name']} | {g['value']} {g['unit']} | {g['limit']} | {g.get('note', '')} |")
        lines.append("")
    (Path(j.dir) / "report.md").write_text("\n".join(lines) + "\n")
