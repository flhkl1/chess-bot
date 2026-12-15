#!/usr/bin/env python3
"""Remote panel agent for the long-arm chess robot. Runs on the robot PC as a systemd user service.

The web panel (Firebase Hosting, Google sign-in) writes commands to Firestore. This agent reads them over its own
outbound connection and runs ONLY the jobs in `job_argv` below, with checked parameters: nothing on this PC listens
on a port, and no command reaches a shell. The Firestore rules (firestore.rules) let only the emails in
access/allowlist write commands; the agent refuses a command older than STALE_S, so a "start" queued while the
PC was offline never moves the arm later.

    .venv/bin/python agent.py run                        # the service (chessbot-remote.service)
    .venv/bin/python agent.py allow                      # print the allowed emails
    .venv/bin/python agent.py allow a@x.edu b@gmail.com  # replace the list
    .venv/bin/python agent.py revoke a@x.edu             # sign someone out everywhere (panel, chessbot)
"""
import datetime as dt
import fcntl
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path
from queue import Empty, Queue

import firebase_admin
from firebase_admin import credentials, firestore
from google.cloud.firestore_v1.base_query import FieldFilter

from activity import TICK_S, Activity

REPO = Path(os.environ.get("CHESSBOT_REPO", "~/Desktop/chess/chess-bot-long-arm")).expanduser()
KEY = Path(os.environ.get("CHESSBOT_REMOTE_KEY", "~/.config/chessbot-remote/service-account.json")).expanduser()
LOCK = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / "ik_long_arm.lock"   # the same lock scripts/long_arm/ik.sh takes
CONFIG = "calib/ik_real_long.json"
STALE_S = 30           # a command older than this is refused (the agent was offline when it was sent)
MAX_JOB_S = 3 * 3600   # a job running longer than this gets the same stop as the Stop button
LOG_LINES = 300
# other robot programs: one of these running outside the agent means someone at the PC is using the arm or the cameras
ROBOT_PROCS = r"ik_chess/real/run\.py|scripts/long_arm/selfplay\.py|teleop_long\.py|record_long\.py|lerobot-(teleoperate|record)"
ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


class Reject(Exception):
    """A command the agent will not carry out; the message goes back to the panel."""


def load_games():
    games = {}
    for line in (REPO / "ik_chess/games/world_championships.jsonl").read_text().splitlines():
        g = json.loads(line)
        games[g["id"]] = f"{g['id']}: {g['white']} - {g['black']}, {g['result']} ({len(g['uci'])} plies)"
    return games


GAMES = load_games()
_cfg = json.loads((REPO / CONFIG).read_text())
CAMS = {"overhead": _cfg["cam_overhead"], "side": _cfg["cam_diagonal"]}


def int_in(p, key, lo, hi, default):
    v = p.get(key, default)
    if type(v) is not int or not lo <= v <= hi:
        raise Reject(f"{key} must be a whole number from {lo} to {hi}")
    return v


def job_argv(job, p):
    """(argv, lock) for a start command. lock: "hold" = the agent holds the arm lock for the job's life,
    "free" = the lock must be free now (ik.sh takes it itself), None = the job touches no hardware."""
    if not isinstance(p, dict):
        raise Reject("bad parameters")
    real = p.get("real") is True
    ik, ik_py = str(REPO / "scripts/long_arm/ik.sh"), str(REPO / "scripts/long_arm/ik_py.sh")
    if job == "selfcheck":
        return [ik, "selfcheck", "--no-cameras"], None
    if job == "selfplay":
        game = p.get("game")
        if game not in GAMES:
            raise Reject(f"unknown game {game!r}")
        argv = [ik_py, "scripts/long_arm/selfplay.py", "--config", CONFIG, "--game", game,
                "--from-ply", str(int_in(p, "from_ply", 0, 400, 0)), "--max-plies", str(int_in(p, "max_plies", 1, 400, 400))]
        return argv + (["--execute"] if real else ["--no-cameras"]), ("hold" if real else None)
    if job == "play":
        elo = int_in(p, "elo", 0, 3190, 1500)
        if 0 < elo < 1320:
            raise Reject("elo must be 0 (full strength) or 1320..3190")
        argv = [ik, "play", "--elo", str(elo)]
        return argv + (["--execute"] if real else ["--no-cameras", "--no-read"]), ("free" if real else None)
    raise Reject(f"unknown job {job!r}")


def take_lock():
    fd = os.open(LOCK, os.O_WRONLY | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise Reject("another real-arm run holds the arm and the cameras")
    return fd


def robot_procs(exclude=None):
    out = subprocess.run(["pgrep", "-af", ROBOT_PROCS], capture_output=True, text=True).stdout.splitlines()
    mine = set()
    if exclude is not None:
        mine = {exclude} | set(map(int, subprocess.run(["pgrep", "-s", str(exclude)], capture_output=True, text=True).stdout.split()))
    return [l for l in out if int(l.split()[0]) not in mine and "pgrep" not in l]


def jpeg(img, width=960, quality=75):
    import cv2
    h, w = img.shape[:2]
    if w > width:
        img = cv2.resize(img, (width, round(h * width / w)), interpolation=cv2.INTER_AREA)
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()


def grab(path):
    import cv2
    cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise Reject(f"cannot open {path}")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        img = None
        for _ in range(10):  # the first frames are dark while the auto exposure settles
            ok, frame = cap.read()
            img = frame if ok else img
        if img is None:
            raise Reject(f"no frame from {path}")
        return jpeg(img)
    finally:
        cap.release()


class Agent:
    def __init__(self, db):
        self.db, self.cmds = db, Queue()
        self.proc = self.job = self.lock_fd = self.run_dir = self.stop_t = None
        self.log, self.log_mu, self.log_dirty = deque(maxlen=LOG_LINES), threading.Lock(), False
        self.cam_mtime = 0.0
        self.quit = False

    # ---- Firestore
    def status(self, **kw):
        self.db.document("status/robot").set({**kw, "heartbeat": firestore.SERVER_TIMESTAMP}, merge=True)

    def upload(self, data, source, by=""):
        self.db.document("status/camera").set({"jpeg": data, "source": source, "by": by, "at": firestore.SERVER_TIMESTAMP})

    def on_cmds(self, docs, changes, read_time):
        for ch in changes:
            if ch.type.name == "ADDED":
                self.cmds.put(ch.document)

    def handle(self, doc):
        c, ref = doc.to_dict(), doc.reference
        try:
            at = c.get("at")
            if at is None or (dt.datetime.now(dt.timezone.utc) - at).total_seconds() > STALE_S:
                raise Reject(f"older than {STALE_S} s (the robot PC was offline when it was sent): send it again")
            fn = {"start": self.cmd_start, "stop": self.cmd_stop, "input": self.cmd_input, "snapshot": self.cmd_snapshot}.get(c.get("action"))
            if fn is None:
                raise Reject(f"unknown action {c.get('action')!r}")
            ref.update({"state": "done", "note": fn(c) or "", "handled_at": firestore.SERVER_TIMESTAMP})
        except Reject as e:
            ref.update({"state": "rejected", "note": str(e), "handled_at": firestore.SERVER_TIMESTAMP})
        except Exception as e:  # noqa: BLE001  (a bug here must not take the agent down while a job runs)
            ref.update({"state": "rejected", "note": f"agent error: {e!r}", "handled_at": firestore.SERVER_TIMESTAMP})

    # ---- commands
    def cmd_start(self, c):
        if self.proc is not None:
            raise Reject(f"busy: {self.job['job']} started by {self.job['by']}")
        argv, lock = job_argv(c.get("job"), c.get("params") or {})
        others = robot_procs() if lock else []
        if others:
            raise Reject("a robot program started on the PC itself is running: " + others[0][:120])
        fds = ()
        if lock == "hold":
            self.lock_fd = take_lock()
            fds = (self.lock_fd,)
        elif lock == "free":
            os.close(take_lock())
        jid = time.strftime("%Y%m%d_%H%M%S_") + c["job"]
        self.job = {"id": jid, "job": c["job"], "params": c.get("params") or {}, "by": c.get("by", ""), "argv": " ".join(argv),
                    "real": lock is not None}
        with self.log_mu:
            self.log.clear()
            self.log.append(f"$ {self.job['argv']}   (started by {self.job['by']})")
            self.log_dirty = True
        self.run_dir, self.stop_t, self.cam_mtime = None, None, time.time()
        self.proc = subprocess.Popen(argv, cwd=REPO, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     start_new_session=True, pass_fds=fds, text=True, bufsize=1, errors="replace",
                                     env={**os.environ, "PYTHONUNBUFFERED": "1"})
        self.job["started"] = time.time()
        threading.Thread(target=self.read_output, args=(self.proc,), daemon=True).start()
        self.status(state="running", job=self.job, prompt="", started=firestore.SERVER_TIMESTAMP)
        return f"started {jid}"

    def cmd_stop(self, c):
        if self.proc is None:
            raise Reject("nothing is running")
        self.stop(f"stopped by {c.get('by', '?')}")
        return "stopping (Ctrl-C sent: the run's e-stop)"

    def cmd_input(self, c):
        text = c.get("text", "")
        if self.proc is None:
            raise Reject("nothing is running")
        if not isinstance(text, str) or len(text) > 80 or not text.isprintable():
            raise Reject("input must be one line of at most 80 plain characters")
        try:
            self.proc.stdin.write(text + "\n")
            self.proc.stdin.flush()
        except (BrokenPipeError, ValueError):
            raise Reject("the run no longer reads input")
        self.add_line(f"> {text}   ({c.get('by', '')})")
        self.status(prompt="")
        return "sent"

    def cmd_snapshot(self, c):
        cam = (c.get("params") or {}).get("cam", "overhead")
        if cam not in CAMS:
            raise Reject(f"unknown camera {cam!r}")
        if self.proc is not None and self.job["real"]:
            if not self.camera_from_run(force=True, by=c.get("by", "")):
                raise Reject("the run has the cameras and has not saved a photo yet")
            return "latest photo from the run"
        if robot_procs(exclude=self.proc.pid if self.proc else None):
            raise Reject("a robot program started on the PC itself has the cameras")
        fd = take_lock()
        try:
            self.upload(grab(CAMS[cam]), f"{cam} camera", c.get("by", ""))
        finally:
            os.close(fd)
        return f"{cam} photo taken"

    # ---- the running job
    def add_line(self, line):
        with self.log_mu:
            self.log.append(line)
            self.log_dirty = True

    def read_output(self, proc):
        for raw in proc.stdout:
            line = ANSI.sub("", raw.rstrip("\n")).replace("\r", "")
            self.add_line(line)
            m = re.search(r"recording to (\S+)", line)
            if m:
                self.run_dir = (REPO / m.group(1)).resolve()
            if line.startswith("PAUSE:") or "Enter when" in line:
                self.status(prompt=line[:300])

    def stop(self, why):
        if self.stop_t is None:
            self.stop_t = time.time()
            self.add_line(f"--- {why}: Ctrl-C (SIGINT) sent")
            self.status(state="stopping")
            self.job["stopped"] = why
            os.killpg(self.proc.pid, signal.SIGINT)

    def camera_from_run(self, force=False, by=""):
        if self.run_dir is None or not self.run_dir.is_dir():
            return False
        jpgs = [(p.stat().st_mtime, p) for p in self.run_dir.rglob("*.jpg")]
        if not jpgs:
            return False
        mtime, p = max(jpgs)
        if mtime > self.cam_mtime or force:
            import cv2
            self.cam_mtime = mtime
            self.upload(jpeg(cv2.imread(str(p))), f"run photo {p.relative_to(self.run_dir)}", by)
        return True

    def tick_job(self):
        if self.stop_t is not None:
            waited = time.time() - self.stop_t
            sig = signal.SIGKILL if waited > 20 else signal.SIGTERM if waited > 10 else None
            if sig is not None:
                try:
                    os.killpg(self.proc.pid, sig)
                except ProcessLookupError:
                    pass
        elif time.time() - self.job["started"] > MAX_JOB_S:
            self.stop(f"over the {MAX_JOB_S // 3600} h limit")
        rc = self.proc.poll()
        if rc is None:
            return
        time.sleep(0.3)  # the reader thread drains the last lines
        self.add_line(f"--- exited with code {rc}")
        self.flush_log()
        if self.job["real"]:
            self.camera_from_run()
        tail = list(self.log)[-60:]
        rec = {**self.job, "rc": rc, "ended": firestore.SERVER_TIMESTAMP, "run_dir": str(self.run_dir or ""), "tail": tail}
        self.db.document(f"jobs/{self.job['id']}").set(rec)
        self.status(state="idle", job=None, prompt="", last={"id": self.job["id"], "job": self.job["job"], "by": self.job["by"], "rc": rc})
        if self.lock_fd is not None:
            os.close(self.lock_fd)
        self.proc = self.job = self.lock_fd = None

    def flush_log(self):
        with self.log_mu:
            if not self.log_dirty:
                return
            lines, self.log_dirty = list(self.log), False
        self.db.document("status/log").set({"job": self.job["id"] if self.job else "", "lines": lines, "at": firestore.SERVER_TIMESTAMP})

    # ---- main loop
    def run(self):
        self.db.document("meta/games").set({"games": [{"id": k, "label": v} for k, v in GAMES.items()]})
        self.status(state="idle", job=None, prompt="", host=os.uname().nodename, agent_started=firestore.SERVER_TIMESTAMP)
        q = self.db.collection("commands").where(filter=FieldFilter("state", "==", "new"))
        watch = q.on_snapshot(self.on_cmds)
        signal.signal(signal.SIGTERM, lambda *_: setattr(self, "quit", True))
        act = Activity(self.db, ROBOT_PROCS, lambda: self.job["by"] if self.job else "")
        print(f"agent up: repo {REPO}, {len(GAMES)} games, cameras {CAMS}", flush=True)
        last_beat = last_flush = last_cam = last_act = time.time()
        dead_since = None
        while True:
            try:
                self.handle(self.cmds.get(timeout=0.25))
            except Empty:
                pass
            if self.quit and self.proc is None:
                break
            if self.proc is not None:
                if self.quit:
                    self.stop("the agent is shutting down")
                self.tick_job()
            now = time.time()
            if now - last_flush > 1.0:
                self.flush_log()
                last_flush = now
            if self.proc is not None and self.job["real"] and now - last_cam > 3.0:
                self.camera_from_run()
                last_cam = now
            if now - last_beat > 60:
                self.status()
                last_beat = now
            if now - last_act > TICK_S:
                try:
                    act.tick()
                except Exception as e:  # noqa: BLE001  (the Activity tab must never stop the robot agent)
                    print(f"activity: {e!r}", flush=True)
                last_act = now
            dead_since = None if watch.is_active else (dead_since or now)
            if dead_since and now - dead_since > 60 and self.proc is None:
                print("the Firestore listener stopped: exiting so systemd restarts the agent", flush=True)
                sys.exit(1)
        self.status(state="offline", job=None, prompt="")
        watch.unsubscribe()


def main():
    firebase_admin.initialize_app(credentials.Certificate(str(KEY)))
    db = firestore.client()
    cmd = sys.argv[1] if len(sys.argv) > 1 else "run"
    if cmd == "run":
        Agent(db).run()
    elif cmd == "allow":
        ref = db.document("access/allowlist")
        emails = sorted({e.strip().lower() for e in sys.argv[2:]})
        if emails:
            bad = [e for e in emails if not re.fullmatch(r"[^@\s]+@[^@\s]+\.[a-z]{2,}", e)]
            if bad:
                sys.exit(f"not an email: {bad}")
            ref.set({"emails": emails})
        print("allowed:", (ref.get().to_dict() or {}).get("emails", []))
    elif cmd == "revoke":   # sign these people out everywhere (panel, chessbot); they may sign in again while allowed
        from firebase_admin import auth
        for email in sys.argv[2:]:
            auth.revoke_refresh_tokens(auth.get_user_by_email(email.strip().lower()).uid)
            print(f"signed out everywhere: {email} (shells check this at once; the panel within the hour)")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
