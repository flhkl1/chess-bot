"""Play a game against the robot: you type your moves, Stockfish picks the robot's, and the robot's moves
are carried out step by step.

  python src/game/play_chess.py --executor human                   # you move the robot's pieces too
  python src/game/play_chess.py --executor robot --robot real --port /dev/ttyACM0 --overhead 0 --wrist 2

--executor human   prints each physical step of the robot's move for a person to do: full games today.
--executor robot   the arm does the steps it is trained for; today that is moving the king (the pi0.5
                   king checkpoint, run_policy.py's loop). Every other step is printed for a person.
                   NOTE the king checkpoint only ever saw a board with the king alone on it: with all
                   32 pieces it is out of its training. The full-game path is in the README.
Your moves: SAN ("e4", "Nf3", "O-O") or UCI ("e2e4"). Also: "board", "undo", "quit".
"""

import argparse
import os
import random
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / "src" / "robot"),
                os.environ.get("VLA_CHESS", str(ROOT / "third_party" / "vla-chess"))]

from physical import physical_steps  # noqa: E402
from pychess import chess  # noqa: E402

SAY = {"capture": "take the {0} on {1} off the board (into the bowl)",
       "move": "move the {0} from {1} to {2}",
       "promote": "swap the pawn on {1} for a {0}"}


def describe(step):
    return SAY[step[0]].format(*step[1:])


class HumanExecutor:
    def __init__(self, wait=True):
        self.wait = wait

    def do(self, step, board):
        print(f"    robot: {describe(step)}")
        if self.wait:
            input("      (do it, then press Enter) ")


class RobotExecutor:
    """King moves on the arm with the trained checkpoint; anything else falls back to a person."""

    def __init__(self, a):
        from run_policy import make_robot, make_runner

        self.robot, self.runner = make_robot(a), make_runner(a)
        self.human = HumanExecutor()

    def do(self, step, board):
        if step[0] != "move" or step[1] != "king":
            print("    (not trained for this step yet)")
            self.human.do(step, board)
            return
        from chess import task as T  # Kripner's package (pychess keeps the two apart)
        from run_policy import run_move

        _, _, src, dst = step
        prompt = T.move_task(T.cell_from_name(src), T.cell_from_name(dst), "king")
        print(f"    robot: {prompt}")
        self.robot.go_ready()
        end, secs = run_move(self.robot, self.runner, prompt)
        print(f"      {end} after {secs:.1f}s")
        if input(f"      is the king on {dst}? [Y/n] ").strip().lower() not in ("", "y", "yes"):
            input(f"      please put it on {dst}, then press Enter ")

    def close(self):
        self.robot.go_rest()
        self.robot.close()


def make_engine(a):
    if a.engine == "random":
        return None
    path = a.stockfish or shutil.which("stockfish") or "/usr/games/stockfish"
    if not Path(path).exists():
        raise SystemExit("Stockfish not found: sudo apt install stockfish  (or pass --stockfish PATH, "
                         "or --engine random to test without it)")
    eng = chess.engine.SimpleEngine.popen_uci(path)
    if a.elo:
        eng.configure({"UCI_LimitStrength": True, "UCI_Elo": a.elo})
    return eng


def robot_move(board, engine, a, rng):
    if engine is None:
        return rng.choice(list(board.legal_moves))
    return engine.play(board, chess.engine.Limit(time=a.think)).move


def human_move(board, text):
    try:
        return board.parse_san(text)
    except ValueError:
        try:
            m = chess.Move.from_uci(text)
        except ValueError:
            raise ValueError(f"'{text}' is not a move (try e4, Nf3, O-O or e2e4)") from None
        if m not in board.legal_moves:
            raise ValueError(f"{text} is not legal here") from None
        return m


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot-color", choices=["white", "black"], default="black")
    ap.add_argument("--executor", choices=["human", "robot"], default="human")
    ap.add_argument("--engine", choices=["stockfish", "random"], default="stockfish")
    ap.add_argument("--stockfish", default=None)
    ap.add_argument("--elo", type=int, default=1350, help="Stockfish strength (UCI_Elo, 1320-3190); 0 = full")
    ap.add_argument("--think", type=float, default=0.5, help="seconds Stockfish thinks per move")
    ap.add_argument("--no-wait", action="store_true", help="human executor: do not wait for Enter")
    ap.add_argument("--seed", type=int, default=0)
    # robot executor: the same options as src/robot/run_policy.py
    ap.add_argument("--robot", choices=["sim", "real"], default="sim")
    ap.add_argument("--policy", choices=["pi05", "stub"], default="pi05")
    ap.add_argument("--ckpt", default=os.environ.get("CHESS_CKPT", str(ROOT / "checkpoints" / "pi05_king_reach_v1")))
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--offload", action="store_true")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--id", default="follower")
    ap.add_argument("--overhead", default="0")
    ap.add_argument("--wrist", default="2")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--king-at", default=None)
    a = ap.parse_args()

    robot_color = chess.WHITE if a.robot_color == "white" else chess.BLACK
    board, rng = chess.Board(), random.Random(a.seed)
    engine = make_engine(a)
    if a.executor == "robot":
        a.king_at = chess.square_name(board.king(robot_color))
        ex = RobotExecutor(a)
    else:
        ex = HumanExecutor(wait=not a.no_wait)
    print(f"You play {'black' if robot_color else 'white'}. Set up the starting position.")
    try:
        while not board.is_game_over():
            if board.turn == robot_color:
                move = robot_move(board, engine, a, rng)
                print(f"robot plays {board.san(move)}")
                for step in physical_steps(board, move):
                    ex.do(step, board)
                board.push(move)
                continue
            text = input("your move> ").strip()
            if text in ("quit", "exit", "q"):
                break
            if text == "board":
                print(board)
                continue
            if text == "undo" and len(board.move_stack) >= 2:
                board.pop()
                board.pop()
                print("took back your last move and the robot's (put the pieces back)")
                continue
            try:
                board.push(human_move(board, text))
            except ValueError as e:
                print(f"  {e}")
        print(f"game over: {board.result()}" if board.is_game_over() else "stopped")
    finally:
        if engine is not None:
            engine.quit()
        if hasattr(ex, "close"):
            ex.close()


if __name__ == "__main__":
    main()
