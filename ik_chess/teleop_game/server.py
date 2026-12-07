"""Teleop game server: runs the simulation (sim.py) in real time and serves the game page, on THIS computer only.

    cd ik_chess && python teleop_game/server.py [--port 8770]      then open http://localhost:8770

The page sends the held inputs (keyboard / gamepad) over a WebSocket; the server streams the arm's joints and the
pieces' poses back (50 Hz) plus a status message (20 Hz). Bound to 127.0.0.1. SIM ONLY: nothing here talks to a real arm.
"""
from __future__ import annotations

import argparse
import asyncio
import gzip
import json
import math
import sys
import time
from pathlib import Path

from aiohttp import WSMsgType, web

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from teleop_game.sim import CTRL_DT, TeleopSim  # noqa: E402
from viewer.export_bundle import build_static  # noqa: E402


def static_scene(sim):
    """The viewer's static scene (our MuJoCo model's meshes, bodies, cameras, scenery) plus what the game page needs."""
    from ik_chess import pieces as PC
    from ik_chess.geometry import PIECE_NAMES
    m, meta, L = sim.m, sim.meta, sim.L
    st, pieces = build_static(m, meta)
    rb = meta["robots"][0]
    st["robots"] = [dict(prefix=rb["prefix"], gbody=int(rb["gbody"]), site=[float(v) for v in m.site_pos[rb["site"]]],
                         sitebody=int(m.site_bodyid[rb["site"]]))]
    st["layout"] = dict(square=L.square, border=L.border, board_thick=L.board_thick, center=[float(v) for v in L.center],
                        yaw_deg=L.yaw_deg, robots=[[float(v) for v in r] for r in L.robots], robot_white=list(L.robot_white))
    st["piece_profiles"] = {k: dict(name=v, pts=[[round(float(z), 6), round(float(r), 6)] for z, r in PC.profile_points(v, L.piece_scale, L.piece_set)])
                            for k, v in PIECE_NAMES.items()}
    rx, ry = L.robots[0][:2]
    toward = math.atan2(ry - L.center[1], rx - L.center[0])      # from the board toward the arm
    st["facing"] = {"w": toward, "b": toward + math.pi} if not L.robot_white[0] else {"w": toward + math.pi, "b": toward}   # knights face the other side
    st["pieces"] = {k: int(v) for k, v in pieces.items()}
    st["nq"] = int(m.nq)
    st["game"] = dict(squares={s: [float(v[0]), float(v[1])] for s, v in sim.sq.items()}, board_top=sim.board_top,
                      opening=sim.opening, z_min=sim.z_min, pan=[float(v) for v in sim.pan_xy])
    return st


async def sim_loop(app):
    sim, clients = app["sim"], app["clients"]
    n, nxt = 0, time.perf_counter()
    while True:
        sim.tick()
        n += 1
        if clients:
            out = []
            if n % 2 == 0:
                out.append(("b", sim.frame()))
            if n % 5 == 0:
                out.append(("s", json.dumps(sim.status())))
            for ws in list(clients):
                try:
                    for kind, data in out:
                        await (ws.send_bytes(data) if kind == "b" else ws.send_str(data))
                except (ConnectionResetError, RuntimeError):
                    clients.discard(ws)
        elif len(sim.events) > 50:
            del sim.events[:-50]
        nxt += CTRL_DT
        delay = nxt - time.perf_counter()
        if delay < -0.1:                       # fell behind (a slow tick): drop the backlog instead of running fast
            nxt = time.perf_counter()
            delay = 0.0
        await asyncio.sleep(max(0.0, delay))


async def ws_handler(request):
    app = request.app
    ws = web.WebSocketResponse(heartbeat=10.0, max_msg_size=1 << 16)
    await ws.prepare(request)
    app["clients"].add(ws)
    try:
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            try:
                d = json.loads(msg.data)
            except ValueError:
                continue
            if d.get("t") == "in":
                app["sim"].set_input(d)
            elif d.get("t") == "act":
                app["sim"].action(str(d.get("a", "")))
    finally:
        app["clients"].discard(ws)
    return ws


async def page(request):
    return web.FileResponse(HERE / "index.html", headers={"Cache-Control": "no-cache"})


async def static_json(request):
    return web.Response(body=request.app["static_gz"], headers={"Content-Type": "application/json", "Content-Encoding": "gzip",
                                                                 "Cache-Control": "no-cache"})


async def start_loop(app):
    app["task"] = asyncio.create_task(sim_loop(app))


async def stop_loop(app):
    app["task"].cancel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8770)
    a = ap.parse_args()
    t0 = time.perf_counter()
    sim = TeleopSim()
    app = web.Application()
    app["sim"], app["clients"] = sim, set()
    app["static_gz"] = gzip.compress(json.dumps(static_scene(sim), separators=(",", ":")).encode())
    app.router.add_get("/", page)
    app.router.add_get("/api/static", static_json)
    app.router.add_get("/ws", ws_handler)
    app.on_startup.append(start_loop)
    app.on_cleanup.append(stop_loop)
    print(f"teleop game: sim built in {time.perf_counter() - t0:.1f} s; static scene {len(app['static_gz']) / 1e3:.0f} kB gzipped", flush=True)
    print(f"READY http://localhost:{a.port}", flush=True)
    web.run_app(app, host="127.0.0.1", port=a.port, print=None)


if __name__ == "__main__":
    main()
