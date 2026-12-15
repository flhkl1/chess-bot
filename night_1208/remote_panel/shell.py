#!/usr/bin/env python3
"""Remote shell for the robot PC over a direct WebRTC data channel, for the panel's allowed people: the panel's
Terminal tab, and `chessbot` (chessbot.py) on another computer, which a Claude there can use like its own Bash.

A client writes an offer to shells/{id} in Firestore together with the person's Firebase ID token. This service
checks the token itself (a Google sign-in, not revoked, a verified email on access/allowlist, the same email as the
document), so the Firestore rules are not the only lock; then it answers. Everything after that goes client <-> PC
directly, encrypted (DTLS); Firestore only carries the handshake, and nothing on this PC listens on a port.

The first message on the data channel picks the mode (everything runs as this user):
  shell  "d<keys>" / "r[cols,rows]"   an interactive PTY; inside tmux (its own server, socket "web", one session per
                                      person) when tmux is installed, so a dropped connection leaves programs running
  run    "x{cmd, cwd}"                bash -lc CMD; stdout/stderr come back as b"o..."/b"e...", then "x{code}".
                                      "k" sends Ctrl-C (SIGINT); a closed connection stops the command the same way
  put    "p{path, mode}"              then b"d<data>"..., then "P": the file lands at PATH (relative: ~/Desktop/chess)
  get    "g{path}"                    "g{size, mode}", then b"d<data>"..., then "x{code}"

    .venv/bin/python shell.py          # the service (chessbot-shell.service)

CHESSBOT_ICE: ICE servers, comma-separated, each "url" or "url|username|credential" (a TURN relay on a server of
ours for networks that block direct connections). Default: Google's public STUN server.
"""
import asyncio
import datetime as dt
import fcntl
import json
import os
import re
import shutil
import signal
import struct
import sys
import termios
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import aiortc.rtcsctptransport as sctp
import firebase_admin
from aiortc import RTCConfiguration, RTCIceServer, RTCPeerConnection, RTCSessionDescription
from firebase_admin import auth, credentials, firestore
from google.cloud.firestore_v1.base_query import FieldFilter

HERE = Path(__file__).resolve().parent
KEY = Path(os.environ.get("CHESSBOT_REMOTE_KEY", "~/.config/chessbot-remote/service-account.json")).expanduser()
CWD = Path(os.environ.get("CHESSBOT_SHELL_DIR", "~/Desktop/chess")).expanduser()
ICE = [dict(zip(("urls", "username", "credential"), s.strip().split("|")))
       for s in os.environ.get("CHESSBOT_ICE", "stun:stun.l.google.com:19302").split(",") if s.strip()]
STALE_S = 60            # an offer older than this is refused
OPEN_S = 30             # the data channel must open this soon after the answer
IDLE_S = 2 * 3600       # an interactive shell with no input and no output for this long is closed (tmux keeps it)
MAX_SESSIONS = 10
HIGH, LOW = 1 << 20, 256 << 10   # pause sending above HIGH bytes queued on the channel, resume below LOW
CHUNK = 16384
SESSIONS = set()
REPORTS = ThreadPoolExecutor(max_workers=1)   # Firestore state writes in order: a quick run's "closed" must not overtake its "open"
# The SCTP retransmit floor: RFC 9260 says 1 s, browsers use about 0.2 s. On a network that throttles UDP, 1 s stalls
# leave a quarter of what the network allows (simulated 20 KB/s cap: 5.4 KB/s at 1 s, 13.6 KB/s at 0.2 s).
sctp.SCTP_RTO_MIN = 0.2


class Refuse(Exception):
    """An offer this service will not answer; the message goes back to the client."""


def check_token(token, by, allowlist):
    """The email of a valid, current Google sign-in on the allowlist that matches the document's `by`; else Refuse."""
    try:
        claims = auth.verify_id_token(token, check_revoked=True)
    except Exception as e:  # noqa: BLE001  (expired, revoked, forged, wrong project: all the same answer)
        raise Refuse(f"sign-in not accepted ({type(e).__name__}): sign in again")
    email = (claims.get("email") or "").lower()
    if claims.get("firebase", {}).get("sign_in_provider") != "google.com":
        raise Refuse("only Google sign-in may open a shell")
    if not claims.get("email_verified"):
        raise Refuse("the email of this sign-in is not verified")
    if email != str(by).lower():
        raise Refuse("the sign-in does not match the requester")
    if email not in allowlist:
        raise Refuse(f"{email} is not allowed")
    return email


def shell_argv(email):
    if shutil.which("tmux"):
        name = "web-" + re.sub(r"[^a-z0-9_-]", "_", email.split("@")[0])
        # -e: a new session gets its owner's email (the tmux server keeps the environment of whoever started it)
        return ["tmux", "-L", "web", "-f", str(HERE / "tmux-web.conf"), "new-session", "-A", "-s", name,
                "-e", f"CHESSBOT_WEB_USER={email}"], name
    return ["bash", "-l"], None


def killpg(pid, sig):
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        pass


class Session:
    def __init__(self, email, client, report):
        self.email, self.client, self.report = email, client, report
        self.pc = RTCPeerConnection(RTCConfiguration(iceServers=[RTCIceServer(**s) for s in ICE]))
        self.ch = self.mode = self.pid = self.fd = self.proc = self.put = None
        self.wbuf, self.writing, self.paused, self.closed = b"", False, False, False
        self.t0 = self.last = time.monotonic()
        self.loop = asyncio.get_running_loop()
        self.pc.on("datachannel", self.on_channel)
        self.pc.on("connectionstatechange", self.on_state)
        SESSIONS.add(self)

    def log(self, what):
        print(f"{what}: {self.email} ({self.client})", flush=True)

    def env(self, term):
        env = {k: v for k, v in os.environ.items() if k in ("HOME", "USER", "LOGNAME", "SHELL", "LANG", "LC_ALL", "PATH",
                                                             "XDG_RUNTIME_DIR", "DBUS_SESSION_BUS_ADDRESS")}
        env.update(TERM=term, CHESSBOT_WEB_USER=self.email)
        if term == "dumb":
            env["NO_COLOR"] = "1"
        else:
            env["COLORTERM"] = "truecolor"
        return env

    def path(self, p):
        p = Path(str(p)).expanduser()
        return p if p.is_absolute() else CWD / p

    async def answer(self, offer):
        await self.pc.setRemoteDescription(RTCSessionDescription(sdp=offer["sdp"], type=offer["type"]))
        await self.pc.setLocalDescription(await self.pc.createAnswer())
        self.loop.call_later(OPEN_S, lambda: self.ch is None and self.close("the connection did not open (a network blocks it?)"))
        return {"type": self.pc.localDescription.type, "sdp": self.pc.localDescription.sdp}

    async def on_state(self):
        if self.pc.connectionState in ("failed", "closed"):
            self.close(f"connection {self.pc.connectionState}")

    def on_channel(self, ch):
        if self.ch is not None:
            return
        self.ch = ch
        ch.bufferedAmountLowThreshold = LOW
        ch.on("message", self.on_message)
        ch.on("close", lambda: self.close("closed by the client"))
        ch.on("bufferedamountlow", self.resume)

    def on_message(self, msg):
        self.last = time.monotonic()
        try:
            if self.mode is None:
                self.begin(msg)
            elif self.mode == "shell":
                self.shell_message(msg)
            elif self.mode == "run":
                if msg == "k" and self.proc is not None and self.proc.returncode is None:
                    killpg(self.proc.pid, signal.SIGINT)
            elif self.mode == "put":
                self.put_message(msg)
        except Exception as e:  # noqa: BLE001  (bad input from one client ends that client's request, nothing else)
            self.finish(1, f"{type(e).__name__}: {e}")

    def begin(self, msg):
        kind = msg[:1] if isinstance(msg, str) else ""
        self.mode = {"x": "run", "p": "put", "g": "get"}.get(kind, "shell")
        if self.mode == "shell":
            self.start_shell()
            return self.shell_message(msg)
        spec = json.loads(msg[1:])
        if self.mode == "run":
            self.loop.create_task(self.run(spec))
        elif self.mode == "put":
            self.start_put(spec)
        else:
            self.loop.create_task(self.get(spec))

    def send(self, data):
        if not self.closed and self.ch.readyState == "open":
            self.ch.send(data)

    async def drain(self):
        while self.ch.bufferedAmount > HIGH and not self.closed:
            await asyncio.sleep(0.02)

    def finish(self, code, error=None, **kw):
        """The end of a run / put / get: the result goes back after the output, and the client closes the connection."""
        self.send("x" + json.dumps({"code": code, "error": error, **kw}))
        self.loop.create_task(self.close_when_sent())

    async def close_when_sent(self):
        """Close only once everything queued has gone out (on a slow link that takes minutes), plus 10 s for the client."""
        t0 = time.monotonic()
        while not self.closed and self.ch.bufferedAmount > 0 and time.monotonic() - t0 < 3600:
            await asyncio.sleep(0.5)
        await asyncio.sleep(10)
        self.close("done")

    # ---- shell: an interactive PTY
    def start_shell(self):
        argv, tmux = shell_argv(self.email)
        env = self.env("xterm-256color")
        self.pid, self.fd = os.forkpty()
        if self.pid == 0:  # the child: straight to exec
            try:
                os.chdir(CWD)
                os.execvpe(argv[0], argv, env)
            finally:
                os._exit(127)
        os.set_blocking(self.fd, False)
        self.loop.add_reader(self.fd, self.on_pty)
        self.log(f"shell open ({'tmux ' + tmux if tmux else 'bash'}, pid {self.pid})")
        self.report("open", mode="shell", detail=tmux or "bash", opened_at=firestore.SERVER_TIMESTAMP)

    def shell_message(self, msg):
        if not isinstance(msg, str) or not msg:
            return
        if msg[0] == "d":
            self.write(msg[1:].encode())
        elif msg[0] == "r":
            cols, rows = json.loads(msg[1:])
            if 10 <= cols <= 1000 and 4 <= rows <= 500:
                fcntl.ioctl(self.fd, termios.TIOCSWINSZ, struct.pack("HHHH", rows, cols, 0, 0))

    def write(self, data):
        self.wbuf += data
        self.flush()

    def flush(self):
        try:
            n = os.write(self.fd, self.wbuf) if self.wbuf else 0
        except BlockingIOError:
            n = 0
        except OSError:
            return self.close("the shell exited")
        self.wbuf = self.wbuf[n:]
        if self.wbuf and not self.writing:
            self.loop.add_writer(self.fd, self.flush)
            self.writing = True
        elif not self.wbuf and self.writing:
            self.loop.remove_writer(self.fd)
            self.writing = False

    def on_pty(self):
        try:
            data = os.read(self.fd, CHUNK)
        except BlockingIOError:
            return
        except OSError:
            data = b""
        if not data:
            return self.close("the shell exited")
        if self.ch.readyState != "open":
            return self.close("the channel closed")
        self.last = time.monotonic()
        self.ch.send(data)
        if self.ch.bufferedAmount > HIGH and not self.paused:
            self.loop.remove_reader(self.fd)
            self.paused = True

    def resume(self):
        if self.paused and not self.closed:
            self.loop.add_reader(self.fd, self.on_pty)
            self.paused = False

    # ---- run: one command, plain pipes
    async def run(self, spec):
        cmd, cwd = spec.get("cmd"), self.path(spec.get("cwd") or ".")
        if not isinstance(cmd, str) or not cmd.strip():
            return self.finish(2, "empty command")
        self.log(f"run in {cwd}: {cmd[:300]!r}")
        self.report("open", mode="run", detail=cmd[:500], opened_at=firestore.SERVER_TIMESTAMP)
        try:
            self.proc = await asyncio.create_subprocess_exec(
                "bash", "-lc", cmd, cwd=cwd, stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE, start_new_session=True, env=self.env("dumb"))
        except OSError as e:
            return self.finish(127, f"{e.strerror}: {cwd}")
        await asyncio.gather(self.pump(self.proc.stdout, b"o"), self.pump(self.proc.stderr, b"e"))
        rc = await self.proc.wait()
        self.finish(rc if rc >= 0 else 128 - rc)

    async def pump(self, stream, tag):
        while chunk := await stream.read(CHUNK):
            self.send(tag + chunk)
            await self.drain()

    # ---- put / get: files
    def start_put(self, spec):
        dest = self.path(spec["path"])
        if dest.is_dir():
            return self.finish(1, f"{dest} is a directory: give the file's full path")
        dest.parent.mkdir(parents=True, exist_ok=True)
        part = dest.with_name(f".{dest.name}.chessbot-part")
        self.put = {"dest": dest, "part": part, "mode": int(spec.get("mode", 0o644)) & 0o777, "n": 0, "f": open(part, "wb")}
        self.log(f"put {dest}")
        self.report("open", mode="put", detail=str(dest), opened_at=firestore.SERVER_TIMESTAMP)

    def put_message(self, msg):
        p = self.put
        if p is None or p["f"] is None:
            return
        if isinstance(msg, bytes) and msg[:1] == b"d":
            p["f"].write(msg[1:])
            p["n"] += len(msg) - 1
        elif msg == "P":
            p["f"].close()
            p["f"] = None
            os.chmod(p["part"], p["mode"])
            os.replace(p["part"], p["dest"])
            self.finish(0, bytes=p["n"], path=str(p["dest"]))

    async def get(self, spec):
        src = self.path(spec["path"])
        self.log(f"get {src}")
        self.report("open", mode="get", detail=str(src), opened_at=firestore.SERVER_TIMESTAMP)
        try:
            f = open(src, "rb")
        except OSError as e:
            return self.finish(1, f"{e.strerror}: {src}")
        with f:
            st = os.fstat(f.fileno())
            self.send("g" + json.dumps({"size": st.st_size, "mode": st.st_mode & 0o777}))
            while (chunk := f.read(CHUNK)) and not self.closed:
                self.send(b"d" + chunk)
                await self.drain()
        self.finish(0, bytes=st.st_size, path=str(src))

    # ---- the end
    def close(self, why):
        if self.closed:
            return
        self.closed = True
        SESSIONS.discard(self)
        if self.fd is not None:
            self.loop.remove_reader(self.fd)
            if self.writing:
                self.loop.remove_writer(self.fd)
            os.kill(self.pid, signal.SIGHUP)   # a tmux client detaches; a bare bash ends
            os.close(self.fd)
            self.loop.call_later(3, self.reap)
        if self.proc is not None and self.proc.returncode is None:   # like Ctrl-C at a terminal, then harder
            pg = self.proc.pid
            killpg(pg, signal.SIGINT)
            self.loop.call_later(5, killpg, pg, signal.SIGTERM)
            self.loop.call_later(10, killpg, pg, signal.SIGKILL)
            why += " (the command was interrupted)"
        if self.put is not None and self.put["f"] is not None:
            self.put["f"].close()
            self.put["part"].unlink(missing_ok=True)
        self.loop.create_task(self.pc.close())
        self.log(f"{self.mode or 'connection'} closed after {(time.monotonic() - self.t0) / 60:.1f} min: {why}")
        self.report("closed", note=why, closed_at=firestore.SERVER_TIMESTAMP)

    def reap(self):
        try:
            if os.waitpid(self.pid, os.WNOHANG) == (0, 0):
                os.kill(self.pid, signal.SIGKILL)
                os.waitpid(self.pid, 0)
        except ChildProcessError:
            pass


async def handle(db, doc):
    ref, c = doc.reference, doc.to_dict()
    loop = asyncio.get_running_loop()

    def report(state, **kw):  # Firestore writes off the event loop, in order
        loop.run_in_executor(REPORTS, lambda: ref.update({"state": state, **kw}))

    try:
        at = c.get("at")
        if at is None or (dt.datetime.now(dt.timezone.utc) - at).total_seconds() > STALE_S:
            raise Refuse("the request is too old: connect again")
        allow = await asyncio.to_thread(lambda: (db.document("access/allowlist").get().to_dict() or {}).get("emails", []))
        email = await asyncio.to_thread(check_token, c.get("token", ""), c.get("by", ""), allow)
        if len(SESSIONS) >= MAX_SESSIONS:
            raise Refuse(f"{MAX_SESSIONS} connections are open already")
        offer = c.get("offer") or {}
        if offer.get("type") != "offer" or not isinstance(offer.get("sdp"), str):
            raise Refuse("bad offer")
        s = Session(email, str(c.get("client", "web"))[:20], report)
        answer = await s.answer(offer)
        await asyncio.to_thread(ref.update, {"state": "answer", "answer": answer, "token": firestore.DELETE_FIELD,
                                             "answered_at": firestore.SERVER_TIMESTAMP})
    except Refuse as e:
        print(f"refused {c.get('by')}: {e}", flush=True)
        await asyncio.to_thread(ref.update, {"state": "rejected", "note": str(e), "token": firestore.DELETE_FIELD})
    except Exception as e:  # noqa: BLE001  (one bad offer must not take the service down)
        print(f"error for {c.get('by')}: {e!r}", flush=True)
        await asyncio.to_thread(ref.update, {"state": "rejected", "note": f"error: {e!r}", "token": firestore.DELETE_FIELD})


async def main():
    firebase_admin.initialize_app(credentials.Certificate(str(KEY)))
    db = firestore.client()
    loop, q = asyncio.get_running_loop(), asyncio.Queue()
    db.document("meta/ice").set({"servers": ICE})

    def on_offers(docs, changes, read_time):
        for ch in changes:
            if ch.type.name == "ADDED":
                loop.call_soon_threadsafe(q.put_nowait, ch.document)

    watch = db.collection("shells").where(filter=FieldFilter("state", "==", "offer")).on_snapshot(on_offers)
    print(f"shell service up: {'tmux' if shutil.which('tmux') else 'bash (no tmux)'}, start dir {CWD}, ICE {[s['urls'] for s in ICE]}", flush=True)
    dead_since = None
    while True:
        try:
            doc = await asyncio.wait_for(q.get(), timeout=30)
            loop.create_task(handle(db, doc))
        except asyncio.TimeoutError:
            pass
        now = time.monotonic()
        for s in list(SESSIONS):
            if s.mode == "shell" and now - s.last > IDLE_S:
                s.close(f"idle for {IDLE_S // 3600} h")
        dead_since = None if watch.is_active else (dead_since or now)
        if dead_since and now - dead_since > 60 and not SESSIONS:
            print("the Firestore listener stopped: exiting so systemd restarts the service", flush=True)
            sys.exit(1)


if __name__ == "__main__":
    asyncio.run(main())
