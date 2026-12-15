"""berkeley-mike for the rig's engine games (2026-12-10, user: "let's have talking aspect setup (and turn off the current TTS) ...
If you have any message to announce (like you have with the current TTS), inform it to the Berkeley Mike").

Mike (github.com/flhkl1/berkeley-mike, Jack's trash-talking GPT-Live voice) connects to this server: game events over the
/events websocket, engine evals on POST /eval. MikeAPI below is the reference server of berkeley-mike's
runtime/CHESSBOT_INTEGRATION.md section 7, copied unchanged, plus connected() and eval_sync() for play_loop.py. play_loop also
sends {"type": "announce", "text": ...}: what spd-say used to say (berkeley-mike branch rig-announce says it aloud).
"""

"""berkeley-mike API for chess-bot: game events over a websocket, engine evals over HTTP.

api = MikeAPI(engine_path="stockfish")
api.start(host="127.0.0.1", port=8765)          # background thread
api.publish({"type": "game_start", "player_color": "white", "clock_s": {"robot": 300, "player": 300}})
api.publish({"type": "move", "by": "player", "san": board.san(move), "eval_cp_before": 30,
             "eval_cp_after": -250, "clock_s": {"robot": 212, "player": 41}, "fen_after": board.fen()})
api.publish({"type": "game_over", "result": "robot_wins", "reason": "checkmate"})
"""

import asyncio
import json
import threading

import chess
import chess.engine
from aiohttp import web


class MikeAPI:
    def __init__(self, engine_path: str = "stockfish", eval_time_s: float = 0.2) -> None:
        self.engine_path = engine_path
        self.limit = chess.engine.Limit(time=eval_time_s)
        self.clients: dict[web.WebSocketResponse, asyncio.Queue[str]] = {}  # one outbox per client
        self.history: list[dict] = []  # current game, re-sent to late joiners with "replay": true
        self.status: dict | None = None  # the latest "robot" event (what the arm does now): re-sent after the history
        self.loop: asyncio.AbstractEventLoop | None = None
        self._engine: chess.engine.UciProtocol | None = None
        self._engine_lock: asyncio.Lock | None = None
        self._ready = threading.Event()

    # -- called by chess-bot, from any thread ------------------------------------------------
    def publish(self, event: dict) -> None:
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._broadcast, dict(event))

    def start(self, host: str = "127.0.0.1", port: int = 8765) -> None:
        threading.Thread(target=self._serve, args=(host, port), daemon=True).start()
        self._ready.wait(10)

    # -- added for play_loop.py (2026-12-10) ---------------------------------------------------------
    def connected(self) -> int:
        """How many berkeley-mike clients listen to /events now."""
        return len(self.clients)

    def eval_sync(self, fen: str, timeout: float = 3.0) -> dict | None:
        """analyse() from the game's own thread; None when the server is not up or the engine is slow."""
        if self.loop is None:
            return None
        try:
            return asyncio.run_coroutine_threadsafe(self.analyse(fen), self.loop).result(timeout)
        except Exception:  # noqa: BLE001
            return None

    # -- engine --------------------------------------------------------------------------------
    async def analyse(self, fen: str) -> dict:
        board = chess.Board(fen)  # raises ValueError on a bad FEN
        assert self._engine_lock is not None
        async with self._engine_lock:
            if self._engine is None:
                _, self._engine = await chess.engine.popen_uci(self.engine_path)
            info = await self._engine.analyse(board, self.limit)
        score = info["score"].white()
        pv = info.get("pv") or []
        return {
            "eval_cp": score.score(),
            "mate_in": score.mate(),
            "best_move": board.san(pv[0]) if pv else None,
        }

    # -- server internals ----------------------------------------------------------------------
    def _broadcast(self, event: dict) -> None:
        if event.get("type") == "robot":  # 2026-12-10: the arm's state now, not game history: only the latest is kept
            self.status = event
        else:
            if event.get("type") == "game_start":
                self.history.clear()
                self.status = None
            self.history.append(event)
        raw = json.dumps(event)
        for outbox in self.clients.values():
            outbox.put_nowait(raw)

    async def _health(self, _request: web.Request) -> web.Response:
        return web.json_response({"ok": True})

    async def _events(self, request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse(heartbeat=20)
        await ws.prepare(request)
        # Queue the replay and register for live events in one step (no await in between), so an
        # event published while the replay is being sent is neither lost nor sent before it.
        outbox: asyncio.Queue[str] = asyncio.Queue()
        for past in self.history + ([self.status] if self.status else []):
            outbox.put_nowait(json.dumps({**past, "replay": True}))
        self.clients[ws] = outbox
        sender = asyncio.ensure_future(self._send_loop(ws, outbox))
        try:
            async for _ in ws:  # berkeley-mike sends nothing; this just waits for close
                pass
        finally:
            self.clients.pop(ws, None)
            sender.cancel()
        return ws

    @staticmethod
    async def _send_loop(ws: web.WebSocketResponse, outbox: asyncio.Queue[str]) -> None:
        while not ws.closed:
            raw = await outbox.get()
            try:
                await ws.send_str(raw)
            except ConnectionError:
                return

    async def _eval(self, request: web.Request) -> web.Response:
        try:
            body = await request.json()
            result = await self.analyse(body["fen"])
        except (ValueError, KeyError, TypeError) as exc:
            return web.json_response({"error": str(exc)}, status=400)
        return web.json_response(result)

    def _serve(self, host: str, port: int) -> None:
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self._engine_lock = asyncio.Lock()
        app = web.Application()
        app.add_routes(
            [
                web.get("/health", self._health),
                web.get("/events", self._events),
                web.post("/eval", self._eval),
            ]
        )
        runner = web.AppRunner(app)
        self.loop.run_until_complete(runner.setup())
        self.loop.run_until_complete(web.TCPSite(runner, host, port).start())
        self._ready.set()
        self.loop.run_forever()
