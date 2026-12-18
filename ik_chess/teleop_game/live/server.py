#!/usr/bin/env python3
"""Live teleop game, the laptop half (2026-12-06): serves the game page on http://localhost:8771 and connects it to the REAL arm.

The browser makes a WebRTC offer; this server hands it to the robot PC with `chessbot run` (bridge.py there answers and starts the
arm controller) and returns the answer. From then on the browser and the robot PC talk directly (video one way, controls the
other); the `chessbot run` stays open as the lifeline: stopping it (POST /api/stop, Ctrl-C here, or this server dying) sends Ctrl-C
to the robot side, which freezes the arm and ends. One session at a time.

  python ik_chess/teleop_game/live/server.py [--port 8771] [--push]     (--push: copy bridge.py + robot_teleop.py to the robot PC first)
"""
from __future__ import annotations

import argparse
import collections
import importlib.machinery
import importlib.util
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
REMOTE_DIR = os.environ.get("TELEOP_REMOTE_DIR", "teleop_game")   # relative to ~/Desktop/chess on the robot PC (tests: a scratch folder)
PANEL_PY = "~/Desktop/chess/remote-panel/.venv/bin/python"
CHESSBOT = shutil.which("chessbot") or str(Path("~/.local/bin/chessbot").expanduser())
LOG = collections.deque(maxlen=400)
LOG_FILE = HERE / ("live_session.log" if REMOTE_DIR == "teleop_game" else "live_session_test.log")   # tests keep out of the real log


def note(line: str):
    line = line.rstrip()
    LOG.append(f"{time.strftime('%H:%M:%S')} {line}")
    with open(LOG_FILE, "a") as f:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {line}\n")


def ice_servers():
    """The robot panel's ICE servers (Firestore meta/ice), read with this laptop's chessbot sign-in."""
    try:
        ld = importlib.machinery.SourceFileLoader("chessbot_cli", CHESSBOT)
        cb = importlib.util.module_from_spec(importlib.util.spec_from_loader("chessbot_cli", ld))
        ld.exec_module(cb)
        cfg = cb.load()
        d = cb.http("GET", f"{cb.docs(cfg['project'])}/meta/ice", None, cb.id_token(cfg))
        s = cb.fs_doc(d).get("servers")
        if s:
            return s
    except Exception as e:                       # noqa: BLE001
        note(f"server: ICE servers from the panel failed ({e}); using Google STUN")
    return [{"urls": "stun:stun.l.google.com:19302"}]


class Session:
    def __init__(self):
        self.proc: subprocess.Popen | None = None
        self.mu = threading.Lock()

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self, wait=10.0):
        p = self.proc
        if p is None or p.poll() is not None:
            return
        note("server: stopping the robot session (Ctrl-C to the robot PC)")
        p.send_signal(signal.SIGINT)            # chessbot sends Ctrl-C to the robot side: the arm freezes, the controller ends
        try:
            p.wait(wait)
        except subprocess.TimeoutExpired:
            p.send_signal(signal.SIGINT)        # a second Ctrl-C disconnects; the robot PC stops the command too
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()

    def start(self, offer: dict, dry: bool, timeout=60.0) -> dict:
        with self.mu:
            self.stop()
            spec = {"offer": offer, "ice": ice_servers(), "args": (["--dry"] if dry else [])}
            script = (f"cd ~/Desktop/chess/{REMOTE_DIR} && exec {PANEL_PY} -u bridge.py <<'__TELEOP_OFFER__'\n"
                      f"{json.dumps(spec)}\n__TELEOP_OFFER__\n")
            note(f"server: starting a {'DRY' if dry else 'LIVE'} session on the robot PC")
            p = subprocess.Popen([CHESSBOT, "run", "-"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                 text=True, bufsize=1, errors="replace")
            p.stdin.write(script)
            p.stdin.close()
            self.proc = p
            answer, got = {}, threading.Event()

            def out_reader():
                for line in p.stdout:
                    if line.startswith("ANSWER ") and not got.is_set():
                        answer.update(json.loads(line[7:]))
                        got.set()
                        note("server: the robot PC answered")
                    else:
                        note("robot: " + line)
                got.set()

            def err_reader():
                for line in p.stderr:
                    note("robot: " + line)
                note(f"server: the robot session ended (chessbot exit {p.wait()})")

            threading.Thread(target=out_reader, daemon=True).start()
            threading.Thread(target=err_reader, daemon=True).start()
            if not got.wait(timeout) or not answer:
                self.stop(3)
                raise RuntimeError("no answer from the robot PC: " + " | ".join(list(LOG)[-6:]))
            return answer


SESSION = Session()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body: bytes, ctype="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code, obj):
        self._send(code, json.dumps(obj).encode())

    def do_GET(self):
        self.path = self.path.split("?", 1)[0]
        if self.path in ("/", "/index.html"):
            return self._send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
        if self.path in ("/pad_map.js", "/pad.html"):          # the gamepad mapping (shared with the node test) and the dry controller test page: no arm involved
            return self._send(200, (HERE / self.path[1:]).read_bytes(), "text/javascript; charset=utf-8" if self.path.endswith(".js") else "text/html; charset=utf-8")
        if self.path == "/api/log":
            return self._json(200, {"lines": list(LOG)[-150:], "alive": SESSION.alive()})
        if self.path == "/api/ice":
            return self._json(200, {"iceServers": ice_servers()})
        if self.path == "/api/state":
            return self._json(200, {"alive": SESSION.alive()})
        self._send(404, b"{}")

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        body = json.loads(self.rfile.read(n) or b"{}")
        if self.path == "/api/connect":
            try:
                ans = SESSION.start(body["offer"], bool(body.get("dry")))
                return self._json(200, {"answer": ans})
            except Exception as e:               # noqa: BLE001
                return self._json(500, {"error": str(e)})
        if self.path == "/api/stop":
            threading.Thread(target=SESSION.stop, daemon=True).start()
            return self._json(200, {"ok": True})
        self._send(404, b"{}")


def push():
    for f in ("bridge.py", "robot_teleop.py"):
        r = subprocess.run([CHESSBOT, "put", str(HERE / f), f"{REMOTE_DIR}/{f}"], capture_output=True, text=True)
        print(f"push {f}: {'ok' if r.returncode == 0 else r.stderr.strip()}", flush=True)
        if r.returncode:
            sys.exit(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8771)
    ap.add_argument("--push", action="store_true")
    a = ap.parse_args()
    if a.push:
        push()
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)

    def bye(*_):
        SESSION.stop(8)
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, bye)
    print(f"READY http://localhost:{a.port}", flush=True)
    try:
        srv.serve_forever()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        SESSION.stop(8)


if __name__ == "__main__":
    main()
