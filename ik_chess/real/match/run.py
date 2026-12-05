"""run.py match: wire the four roles for a session and play.

  real game         --execute                    Stockfish, the overhead camera, the arm, you at the terminal (Enter = your clock)
  scripted game     --script-game N [--execute]  a recorded game: its White moves are the human's, its Black moves the robot's; the board
                                                 is 'read' as the game says (in a dry run the twin plans every robot move, nothing moves)
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import chess

from . import fakes as F
from .contracts import Stop
from .engine import Stockfish
from .eyes import CameraEyes, TrustingEyes
from .hands import FastHands
from .landing import Landing, landing_path
from .human import TerminalHuman
from .loop import Match, stop_message
from .referee import Referee

GAMES = Path(__file__).resolve().parents[2] / "games" / "world_championships.jsonl"


def recorded(game, path=GAMES):
    games = [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    return games[int(game)] if str(game).isdigit() else next(g for g in games if g.get("id") == game)


def run_match(s, args, out=print):
    robot = chess.BLACK if s.cfg.robot_color == "black" else chess.WHITE
    board = chess.Board(args.fen) if args.fen else chess.Board()
    ref = Referee(robot, board.copy())
    log_dir = s.rec.dir if s.rec else Path("runs") / f"match_{time.strftime('%Y%m%d_%H%M%S')}"
    log_dir.mkdir(parents=True, exist_ok=True)

    def save(r):
        (log_dir / "game.pgn").write_text(r.pgn())
        (log_dir / "game.fen").write_text(r.board.fen() + "\n")

    landing = Landing.load(landing_path(s.cfg), s.twin.L)
    out(f"aim: the pawn tour's landing correction ({landing_path(s.cfg)})" if landing else
        f"aim: none ({landing_path(s.cfg)} missing: run.py tour --execute measures it)")
    hands = FastHands(s, landing=landing, out=out)
    engine = None
    if args.script_game is not None:
        g = recorded(args.script_game)
        mine = (lambda i: i % 2 == 1) if robot == chess.BLACK else (lambda i: i % 2 == 0)
        world = F.World(board)
        human = F.ScriptedHuman(world, [u for i, u in enumerate(g["uci"]) if not mine(i)], echo=out)
        engine = F.ScriptedEngine([u for i, u in enumerate(g["uci"]) if mine(i)])
        eyes, hands = F.TruthEyes(world), F.WorldHands(hands, world)
        out(f"scripted: {g['id']} {g['white']} - {g['black']} ({len(g['uci'])} plies); the robot plays its {'Black' if robot == chess.BLACK else 'White'} moves")
    else:
        engine = Stockfish(args.engine, args.elo, args.think)
        out(f"engine: {engine}")
        human = TerminalHuman(out=out)
        eyes = CameraEyes.overhead(s, log_dir / "reads") if s.rig.get("overhead") is not None else TrustingEyes(ref)
        if isinstance(eyes, TrustingEyes):
            out("no overhead camera: type every move (the board is not checked)")
    m = Match(ref, engine, eyes, hands, human, event=s.event, save=save)
    try:
        m.run(args.max_plies)
    except (Stop, StopIteration) as e:
        out(f"\n{e if isinstance(e, Stop) else 'the recorded game ran out of moves'}; {stop_message(ref)}")
        out(m.summary())
    finally:
        save(ref)
        if engine is not None:
            engine.close()
        s.event("match_end", fen=ref.board.fen(), plies=len(ref.board.move_stack), summary=m.summary())
        out(f"game saved in {log_dir}/game.pgn")
    return m
