#!/usr/bin/env python3
"""WebRTC bridge of the live teleop game: the operator's browser <-> robot_teleop.py (2026-12-06).

Started on the robot PC by the laptop's server.py through `chessbot run`, with {"offer": ..., "ice": [...], "args": [...]} on stdin
(the browser's offer; non-trickle). Prints `ANSWER {json}` on stdout, starts robot_teleop.py under scripts/long_arm/ik_py.sh, and
relays until either side ends:
  browser "ctl" (reliable) and "in" (unordered, no retransmits) -> the controller's stdin, one JSON line per message;
  the controller's framed stdout -> "ctl" (status JSON) and "vid" (camera frames; dropped while the channel is backed up).
Runs with the panel's venv (aiortc). The chessbot connection is the lifeline: when it closes, the robot PC sends Ctrl-C to this
whole process group and the controller freezes the arm and ends. A lost browser link ends the controller the same way.
"""
import asyncio
import json
import os
import signal
import struct
import sys
import time
from pathlib import Path

from aiortc import RTCConfiguration, RTCIceServer, RTCPeerConnection, RTCSessionDescription

HERE = Path(__file__).resolve().parent
REPO = Path.home() / "Desktop/chess/chess-bot-long-arm"
VID_BACKLOG = 400_000          # bytes queued on the video channel above which frames are dropped (latency over completeness)


def log(*a):
    print("bridge:", *a, file=sys.stderr, flush=True)


async def main():
    spec = json.loads(sys.stdin.read())
    ice = spec.get("ice") or [{"urls": "stun:stun.l.google.com:19302"}]
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[RTCIceServer(**s) for s in ice]))
    ch, proc, hello = {}, None, None
    early = []                     # log / fatal lines from before the browser's ctl channel opened (e.g. 'the arm is in use')
    ended = asyncio.Event()
    opened = asyncio.Event()

    def to_robot(line: str):
        if proc is not None and proc.stdin is not None and not proc.stdin.is_closing():
            proc.stdin.write((line.replace("\n", " ") + "\n").encode())

    @pc.on("datachannel")
    def on_dc(c):
        ch[c.label] = c
        log(f"channel {c.label} open")
        if c.label == "ctl":
            opened.set()
            if hello is not None:
                c.send(hello)
            for text in early:
                c.send(text)
            early.clear()

        @c.on("message")
        def on_message(m):
            if isinstance(m, bytes):
                m = m.decode("utf-8", "replace")
            if c.label == "ctl" and m.startswith('{"t":"hello?"'):
                if hello is not None:
                    c.send(hello)
                return
            to_robot(m)

    @pc.on("connectionstatechange")
    async def on_state():
        log(f"link {pc.connectionState}")
        if pc.connectionState in ("failed", "closed"):
            to_robot(json.dumps({"t": "lost", "why": f"browser link {pc.connectionState}"}))
            ended.set()

    await pc.setRemoteDescription(RTCSessionDescription(sdp=spec["offer"]["sdp"], type=spec["offer"]["type"]))
    await pc.setLocalDescription(await pc.createAnswer())
    print("ANSWER " + json.dumps({"type": pc.localDescription.type, "sdp": pc.localDescription.sdp}), flush=True)

    env = dict(os.environ)
    proc = await asyncio.create_subprocess_exec(
        str(REPO / "scripts/long_arm/ik_py.sh"), str(HERE / "robot_teleop.py"), *spec.get("args", []),
        stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=None, env=env, limit=1 << 22)
    log(f"controller started (pid {proc.pid})")

    async def pump():
        nonlocal hello
        n_vid = n_drop = 0
        t_rep = time.monotonic()
        try:
            while True:
                hdr = await proc.stdout.readexactly(5)
                kind, n = hdr[:1], struct.unpack(">I", hdr[1:])[0]
                payload = await proc.stdout.readexactly(n)
                if kind == b"S":
                    text = payload.decode()
                    if text.startswith('{"t":"hello"'):
                        hello = text
                    c = ch.get("ctl")
                    if c is not None and c.readyState == "open":
                        c.send(text)
                    elif text.startswith('{"t":"log"') or text.startswith('{"t":"fatal"'):
                        log("(sent when the browser's channel opens)", text[:300])
                        early.append(text)
                elif kind == b"J":
                    c = ch.get("vid")
                    if c is not None and c.readyState == "open":
                        if c.bufferedAmount < VID_BACKLOG:
                            c.send(payload)
                            n_vid += 1
                        else:
                            n_drop += 1
                if time.monotonic() - t_rep > 30:
                    log(f"video: {n_vid} frames sent, {n_drop} dropped in the last 30 s")
                    n_vid = n_drop = 0
                    t_rep = time.monotonic()
        except (asyncio.IncompleteReadError, ConnectionError):
            pass
        log("controller output ended")
        ended.set()

    pump_task = asyncio.create_task(pump())
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):   # chessbot's Ctrl-C / a closed chessbot: the controller gets it too (same group)
        loop.add_signal_handler(sig, lambda s=sig: (log(f"signal {s}: ending"), ended.set()))
    try:
        await asyncio.wait_for(opened.wait(), 30)
    except asyncio.TimeoutError:
        log("the browser never opened the link in 30 s: ending")
        to_robot(json.dumps({"t": "lost", "why": "no browser link within 30 s"}))
        ended.set()
    await ended.wait()
    to_robot(json.dumps({"t": "bye", "why": "bridge ending"}))
    try:
        await asyncio.wait_for(proc.wait(), 15)
    except asyncio.TimeoutError:
        log("controller did not end in 15 s: SIGINT")
        proc.send_signal(signal.SIGINT)
        try:
            await asyncio.wait_for(proc.wait(), 10)
        except asyncio.TimeoutError:
            proc.kill()
    pump_task.cancel()
    c = ch.get("ctl")
    if c is not None and c.readyState == "open":
        await asyncio.sleep(1.0)       # the last status, or a refusal sent just now, reaches the browser before the link closes
    await pc.close()
    log(f"done (controller exit {proc.returncode})")
    return proc.returncode or 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
