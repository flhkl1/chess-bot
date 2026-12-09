#!/usr/bin/env -S uv run --quiet --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["aiortc>=1.9"]
# ///
"""chessbot: work on the chess robot PC from another computer (Linux or macOS), for the robot panel's allowed
people and the Claude working for them.

  chessbot login                  sign in once: open the link it prints and sign in with an allowed Google account
  chessbot run 'git status'       run a command on the robot PC (bash, in ~/Desktop/chess): its output and exit code here
  chessbot run - < script.sh      the command from stdin (multi-line scripts)
  chessbot run --cwd DIR '...'    in another directory (relative to ~/Desktop/chess)
  chessbot put LOCAL REMOTE       copy a file to the robot PC (REMOTE relative to ~/Desktop/chess; folders are made)
  chessbot get REMOTE [LOCAL]     copy a file from the robot PC
  chessbot attach                 an interactive shell for a person (tmux, the same session as the panel's Terminal tab)
  chessbot whoami / logout

Each connection is checked on the robot PC (Google sign-in, allowlist) and then goes straight to it, encrypted; setting
one up takes 1-3 s. Ctrl-C during `run` sends Ctrl-C to the command on the robot PC (a robot run's e-stop); stopping
chessbot stops the command too. Commands run as the PC's user with the PC's own logins (git, gh, claude).

Install: uv (https://docs.astral.sh/uv/getting-started/installation/), then
  curl -fsSL https://chess-1d1b6.firebaseapp.com/chessbot.py -o ~/.local/bin/chessbot && chmod +x ~/.local/bin/chessbot
"""
import argparse
import asyncio
import base64
import json
import logging
import os
import secrets
import signal
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import webbrowser
from pathlib import Path

SITE = os.environ.get("CHESSBOT_SITE", "https://chess-1d1b6.firebaseapp.com")
CONF = Path(os.environ.get("CHESSBOT_CONFIG", "~/.config/chessbot/login.json")).expanduser()
HIGH, CHUNK = 1 << 20, 16384


class Fail(Exception):
    def __init__(self, msg, code=None):
        super().__init__(msg)
        self.code = code


def http(method, url, body=None, token=None, form=False):
    headers, data = {}, None
    if body is not None:
        data = urllib.parse.urlencode(body).encode() if form else json.dumps(body).encode()
        headers["Content-Type"] = "application/x-www-form-urlencoded" if form else "application/json"
    if token:
        headers["Authorization"] = "Bearer " + token
    try:
        with urllib.request.urlopen(urllib.request.Request(url, data=data, headers=headers, method=method), timeout=20) as r:
            raw = r.read()
            return json.loads(raw) if raw else {}
    except urllib.error.HTTPError as e:
        try:
            err = json.loads(e.read()).get("error", "")
        except ValueError:
            err = ""
        raise Fail(f"HTTP {e.code} {err.get('message', '') if isinstance(err, dict) else err}".strip(), e.code) from None
    except urllib.error.URLError as e:
        raise Fail(f"cannot reach {urllib.parse.urlsplit(url).netloc}: {e.reason}") from None


def b64u(b):
    return base64.urlsafe_b64encode(b).rstrip(b"=").decode()


def unb64u(s):
    return base64.urlsafe_b64decode(s + "=" * (-len(s) % 4))


# ---- Firestore over REST (values in its typed JSON)
def docs(project):
    return f"https://firestore.googleapis.com/v1/projects/{project}/databases/(default)/documents"


def fs_val(v):
    if isinstance(v, bool):
        return {"booleanValue": v}
    if isinstance(v, int):
        return {"integerValue": str(v)}
    if isinstance(v, dict):
        return {"mapValue": {"fields": {k: fs_val(x) for k, x in v.items()}}}
    return {"stringValue": str(v)}


def fs_plain(v):
    (kind, x), = v.items()
    if kind == "mapValue":
        return {k: fs_plain(y) for k, y in x.get("fields", {}).items()}
    if kind == "arrayValue":
        return [fs_plain(y) for y in x.get("values", [])]
    if kind == "integerValue":
        return int(x)
    return None if kind == "nullValue" else x


def fs_doc(d):
    return {k: fs_plain(v) for k, v in d.get("fields", {}).items()}


# ---- the sign-in on this computer
def load():
    try:
        return json.loads(CONF.read_text())
    except FileNotFoundError:
        raise Fail("not signed in: run `chessbot login` first") from None


def save(cfg):
    CONF.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    tmp = CONF.with_suffix(".tmp")
    with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
        json.dump(cfg, f)
    os.replace(tmp, CONF)


def id_token(cfg):
    if cfg.get("id_token") and cfg.get("expires", 0) > time.time() + 300:
        return cfg["id_token"]
    try:
        r = http("POST", f"https://securetoken.googleapis.com/v1/token?key={cfg['api_key']}",
                 {"grant_type": "refresh_token", "refresh_token": cfg["refresh_token"]}, form=True)
    except Fail as e:
        if e.code in (400, 401, 403):
            raise Fail(f"the sign-in was revoked or has expired ({e}): run `chessbot login`") from None
        raise
    cfg.update(id_token=r["id_token"], refresh_token=r["refresh_token"], expires=time.time() + int(r["expires_in"]))
    save(cfg)
    return cfg["id_token"]


def login(no_browser):
    """A device-style sign-in: the page at the link signs in with Google and hands the sign-in back through Firestore,
    encrypted with a key that exists only here and in the link's #fragment (never sent to a server)."""
    from cryptography.hazmat.primitives.ciphers.aead import AESGCM
    init = http("GET", SITE + "/__/firebase/init.json")
    doc_id, key = secrets.token_urlsafe(24), AESGCM.generate_key(bit_length=256)
    url = f"{SITE}/cli.html#id={doc_id}&k={b64u(key)}"
    print(f"Open this link and sign in with an allowed Google account (any browser, any device):\n\n  {url}\n", flush=True)
    if not no_browser:
        try:
            webbrowser.open(url)
        except Exception:  # noqa: BLE001  (no browser here: the printed link is enough)
            pass
    base, deadline = docs(init["projectId"]), time.time() + 600
    while True:
        try:
            d = fs_doc(http("GET", f"{base}/cli_logins/{doc_id}"))
            break
        except Fail as e:
            if e.code not in (403, 404):   # 403 too: some servers answer from older rules for a few minutes after a deploy
                raise
            last = e
        if time.time() > deadline:
            raise Fail(f"no sign-in within 10 minutes ({last}): run `chessbot login` again")
        time.sleep(2)
    got = json.loads(AESGCM(key).decrypt(unb64u(d["iv"]), unb64u(d["ct"]), None))
    cfg = {"site": SITE, "project": init["projectId"], "api_key": init["apiKey"], "email": got["email"],
           "refresh_token": got["refreshToken"]}
    tok = id_token(cfg)
    http("DELETE", f"{base}/cli_logins/{doc_id}", token=tok)
    print(f"Signed in as {cfg['email']}. Try:  chessbot run 'hostname; uptime'")


# ---- a connection to the robot PC
async def connect(cfg, client="cli"):
    import aiortc.rtcsctptransport as sctp
    from aiortc import RTCConfiguration, RTCIceServer, RTCPeerConnection, RTCSessionDescription
    sctp.SCTP_RTO_MIN = 0.2   # browsers' retransmit floor, not RFC 9260's 1 s: far fewer stalls on networks that throttle UDP
    tok = await asyncio.to_thread(id_token, cfg)
    base = docs(cfg["project"])
    try:
        ice = fs_doc(await asyncio.to_thread(http, "GET", f"{base}/meta/ice", None, tok)).get("servers")
    except Fail:
        ice = None
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[RTCIceServer(**s) for s in ice or [{"urls": "stun:stun.l.google.com:19302"}]]))
    ch = pc.createDataChannel("tty")
    opened = asyncio.Event()
    ch.on("open", opened.set)
    await pc.setLocalDescription(await pc.createOffer())   # aiortc gathers every candidate here
    doc_id = secrets.token_hex(10)
    fields = {"by": cfg["email"], "state": "offer", "client": client, "token": tok, "cols": 80, "rows": 24,
              "offer": {"type": pc.localDescription.type, "sdp": pc.localDescription.sdp}}
    write = {"update": {"name": f"projects/{cfg['project']}/databases/(default)/documents/shells/{doc_id}",
                        "fields": {k: fs_val(v) for k, v in fields.items()}},
             "updateTransforms": [{"fieldPath": "at", "setToServerValue": "REQUEST_TIME"}],
             "currentDocument": {"exists": False}}
    await asyncio.to_thread(http, "POST", f"{base.rsplit('/documents', 1)[0]}/documents:commit", {"writes": [write]}, tok)
    t0 = time.monotonic()
    while True:
        d = fs_doc(await asyncio.to_thread(http, "GET", f"{base}/shells/{doc_id}", None, tok))
        if d.get("state") == "answer":
            break
        if d.get("state") == "rejected":
            raise Fail("refused by the robot PC: " + str(d.get("note")))
        if time.monotonic() - t0 > 30:
            raise Fail("no answer from the robot PC in 30 s: is it online?")
        await asyncio.sleep(0.25)
    await pc.setRemoteDescription(RTCSessionDescription(sdp=d["answer"]["sdp"], type=d["answer"]["type"]))
    try:
        await asyncio.wait_for(opened.wait(), 20)
    except asyncio.TimeoutError:
        await pc.close()
        raise Fail("could not reach the robot PC directly (this network may block it)") from None
    return pc, ch


def until_done(ch, loop):
    """A future for the robot PC's "x{code, ...}" result (or the connection closing first)."""
    done = loop.create_future()

    def settle(res):
        if not done.done():
            done.set_result(res)
    ch.on("close", lambda: settle({"code": 255, "error": "the connection to the robot PC closed"}))
    return done, settle


async def run(cfg, cmd, cwd):
    pc, ch = await connect(cfg)
    loop = asyncio.get_running_loop()
    done, settle = until_done(ch, loop)
    out, err = sys.stdout.buffer, sys.stderr.buffer

    @ch.on("message")
    def on_msg(m):
        if isinstance(m, bytes):
            f = out if m[:1] == b"o" else err
            f.write(m[1:])
            f.flush()
        elif m[:1] == "x":
            settle(json.loads(m[1:]))

    def interrupt():
        if not getattr(interrupt, "sent", False):
            interrupt.sent = True
            ch.send("k")
            print("\n[chessbot: Ctrl-C sent to the robot PC; press it again to disconnect]", file=sys.stderr, flush=True)
        else:
            settle({"code": 130, "error": "disconnected (the robot PC stops the command)"})
    loop.add_signal_handler(signal.SIGINT, interrupt)
    for sig in (signal.SIGTERM, signal.SIGHUP):  # killed by a timeout: close cleanly so the robot PC stops the command now
        loop.add_signal_handler(sig, lambda s=sig: settle({"code": 128 + s, "error": "stopped (the robot PC stops the command)"}))
    ch.send("x" + json.dumps({"cmd": cmd, "cwd": cwd}))
    res = await done
    await pc.close()
    if res.get("error"):
        print(f"chessbot: {res['error']}", file=sys.stderr)
    return res["code"]


async def put(cfg, local, remote):
    src = Path(local)
    if not src.is_file():
        raise Fail(f"{local} is not a file (copy folders as a tar: tar czf x.tgz DIR, put, then run 'tar xzf ...')")
    pc, ch = await connect(cfg)
    done, settle = until_done(ch, asyncio.get_running_loop())
    ch.on("message", lambda m: m[:1] == "x" and settle(json.loads(m[1:])) if isinstance(m, str) else None)
    ch.send("p" + json.dumps({"path": remote, "mode": src.stat().st_mode & 0o777}))
    with open(src, "rb") as f:
        while (chunk := f.read(CHUNK)) and not done.done():
            ch.send(b"d" + chunk)
            while ch.bufferedAmount > HIGH:
                await asyncio.sleep(0.01)
    ch.send("P")
    res = await done
    await pc.close()
    if res["code"] == 0:
        print(f"{src} -> robot PC {res['path']} ({res['bytes']} bytes)")
    else:
        print(f"chessbot: {res.get('error')}", file=sys.stderr)
    return res["code"]


async def get(cfg, remote, local):
    dest = Path(local)
    if dest.is_dir():
        dest = dest / Path(remote).name
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_name(f".{dest.name}.chessbot-part")
    pc, ch = await connect(cfg)
    done, settle = until_done(ch, asyncio.get_running_loop())
    st = {"f": None, "mode": 0o644}

    @ch.on("message")
    def on_msg(m):
        if isinstance(m, bytes) and m[:1] == b"d" and st["f"]:
            st["f"].write(m[1:])
        elif isinstance(m, str) and m[:1] == "g":
            st["mode"], st["f"] = json.loads(m[1:])["mode"], open(part, "wb")
        elif isinstance(m, str) and m[:1] == "x":
            settle(json.loads(m[1:]))
    ch.send("g" + json.dumps({"path": remote}))
    res = await done
    await pc.close()
    if st["f"]:
        st["f"].close()
    if res["code"] == 0:
        os.chmod(part, st["mode"])
        os.replace(part, dest)
        print(f"robot PC {res['path']} -> {dest} ({res['bytes']} bytes)")
    else:
        part.unlink(missing_ok=True)
        print(f"chessbot: {res.get('error')}", file=sys.stderr)
    return res["code"]


async def attach(cfg):
    import codecs
    import termios
    import tty
    if not sys.stdin.isatty():
        raise Fail("attach needs a terminal; use `chessbot run` for commands")
    pc, ch = await connect(cfg, client="cli-attach")
    loop = asyncio.get_running_loop()
    done, settle = until_done(ch, loop)
    fd, dec = sys.stdin.fileno(), codecs.getincrementaldecoder("utf-8")("replace")
    old = termios.tcgetattr(fd)

    def size():
        c, r = os.get_terminal_size()
        ch.send("r" + json.dumps([c, r]))

    def key():
        data = os.read(fd, 4096)
        if data:
            ch.send("d" + dec.decode(data))
    ch.on("message", lambda m: os.write(sys.stdout.fileno(), m) if isinstance(m, bytes) else None)
    tty.setraw(fd)
    try:
        size()
        loop.add_reader(fd, key)
        loop.add_signal_handler(signal.SIGWINCH, size)
        await done
    finally:
        loop.remove_reader(fd)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        await pc.close()
    print("\r\n[chessbot: disconnected; a tmux session keeps running on the robot PC]")
    return 0


def main():
    ap = argparse.ArgumentParser(prog="chessbot", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("login", help="sign in (once per computer)").add_argument("--no-browser", action="store_true")
    sub.add_parser("logout", help="forget the sign-in on this computer")
    sub.add_parser("whoami", help="who this computer is signed in as")
    p = sub.add_parser("run", help="run a command on the robot PC")
    p.add_argument("--cwd", default=None, help="directory on the robot PC (relative to ~/Desktop/chess)")
    p.add_argument("command", nargs="+", help="the command line, best as ONE quoted string; '-' reads it from stdin")
    p = sub.add_parser("put", help="copy a file to the robot PC")
    p.add_argument("local")
    p.add_argument("remote")
    p = sub.add_parser("get", help="copy a file from the robot PC")
    p.add_argument("remote")
    p.add_argument("local", nargs="?", default=".")
    sub.add_parser("attach", help="an interactive shell (for a person at a terminal)")
    a = ap.parse_args()
    for name in ("aioice", "aiortc"):
        logging.getLogger(name).setLevel(logging.ERROR)
    try:
        if a.cmd == "login":
            return login(a.no_browser)
        if a.cmd == "logout":
            CONF.unlink(missing_ok=True)
            return print("signed out on this computer (`agent.py revoke` on the robot PC signs out everywhere)")
        cfg = load()
        if a.cmd == "whoami":
            return print(f"{cfg['email']} -> {cfg['site']}")
        if a.cmd == "run":
            cmd = sys.stdin.read() if a.command == ["-"] else " ".join(a.command)
            sys.exit(asyncio.run(run(cfg, cmd, a.cwd)))
        if a.cmd == "put":
            sys.exit(asyncio.run(put(cfg, a.local, a.remote)))
        if a.cmd == "get":
            sys.exit(asyncio.run(get(cfg, a.remote, a.local)))
        if a.cmd == "attach":
            sys.exit(asyncio.run(attach(cfg)))
    except Fail as e:
        print(f"chessbot: {e}", file=sys.stderr)
        sys.exit(255)


if __name__ == "__main__":
    main()
