"""Short 1080p clip: both robots start parked in the lookup's resting pose, play the first plies of a game and end parked again.
python scripts/restpose_clip.py OUT_PREFIX [PLIES] [CAM]   (MUJOCO_GL=egl through dibs; the game runs first on the CPU, then the trace is rendered)"""
import subprocess, sys
from pathlib import Path
here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent))
out = sys.argv[1]
plies = sys.argv[2] if len(sys.argv) > 2 else "2"
cam = sys.argv[3] if len(sys.argv) > 3 else "threeq"
subprocess.run([sys.executable, str(here / "play_game.py"), "--pgn", str(here.parent / "games/alphazero_stockfish8_2017_immortal_zugzwang.pgn"), "--arm", "long",
                "--max-plies", plies, "--out-prefix", out], check=True)
from ik_chess.record import render_trace
render_trace(out + ".trace.npz", out + ".mp4", cam=cam, size=(1920, 1080), workers=2, crf=18, fps=25, interp=2)
print("wrote", out + ".mp4")
