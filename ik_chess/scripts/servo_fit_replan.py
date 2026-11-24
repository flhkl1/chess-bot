"""#189 task 2: re-plan the logged relocate moves with the code that ran, and compare with the logged command.
  python servo_fit_replan.py CODE_ROOT RUN_ID RELOCATE_DIR TO_SQUARE [FROM_SQUARE]
CODE_ROOT is a checkout (sparse: ik_chess src calib) of the commit that ran. The board = the single detected piece (relocate), offsets = pieces.json centre_mm (the wrist recentre of the real run is not logged).
Prints the reproduction gap (max joint distance, deg, from every logged command row to the re-planned path, and back) and writes plan.traj / clear_m / kinds to OUT.npz."""
import json, os, sys
from pathlib import Path
import numpy as np
code = Path(sys.argv[1]); run = sys.argv[2]; reloc = Path(sys.argv[3]); to = sys.argv[4]
sys.path.insert(0, str(code / "ik_chess")); sys.path.insert(0, str(code / "src"))
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session

DATA = Path(__file__).resolve().parents[2]
cfg = Config.load(str(code / "calib" / "ik_real.json"))
cfg.setup = dict(cfg.setup); cfg.setup["piece_profiles"] = str(code / "calib" / "piece_profiles.json")
s = Session(cfg, load_model(str(code / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None)
pc = json.load(open(reloc / "pieces.json"))[0]
frm = chess.parse_square(pc["square"]); piece = chess.Piece(chess.PIECE_NAMES.index(pc["piece"]), chess.WHITE if pc["colour"] == "white" else chess.BLACK)
board = chess.Board(None); board.set_piece_at(frm, piece); board.turn = piece.color
offsets = {pc["square"]: np.array(pc["centre_mm"], float) / 1000.0}
rows = [json.loads(l) for l in open(DATA / "runs" / run / "joints.jsonl")]
ev = [json.loads(l) for l in open(DATA / "runs" / run / "events.jsonl")]
t_plan = [e["t"] for e in ev if e.get("event") == "plan" and e["name"].startswith("move")][0]
t = np.array([r["t"] for r in rows]); i0 = int(np.searchsorted(t, t_plan - 0.03))
nxt = [e["t"] for e in ev if e.get("event") == "plan" and e["t"] > t_plan]
i1 = int(np.searchsorted(t, nxt[0])) if nxt else len(t)
cmd = np.array([r["cmd"] for r in rows[i0:i1]], float)
plan = s.twin.plan_move(board, chess.Move(frm, chess.parse_square(to)), cmd[0], offsets)
print(run, "plan ok", plan.ok, plan.why, "ticks", len(plan.traj), "logged rows", len(cmd))
if not plan.ok:
    sys.exit(1)
P = np.asarray(plan.traj, float)
def gap(A, B):  # max-joint distance from each row of A to the polyline of B (dense resample)
    dense = np.concatenate([B[k] + (B[k + 1] - B[k]) * np.linspace(0, 1, 8, endpoint=False)[:, None] for k in range(len(B) - 1)] + [B[-1:]])
    return np.array([np.abs(dense[:, :5] - a[:5]).max(1).min() for a in A])
g1 = np.degrees(gap(cmd, P)); g2 = np.degrees(gap(P, cmd))
print("logged -> plan  max %.2f deg  p95 %.2f | plan -> logged max %.2f p95 %.2f" % (g1.max(), np.percentile(g1, 95), g2.max(), np.percentile(g2, 95)))
np.savez_compressed(sys.argv[5] if len(sys.argv) > 5 else "/dev/null", traj=P, clear_m=np.asarray(getattr(plan, "clear_m", [np.nan]), float), kinds=np.array(getattr(plan, "kinds", None) or [""]), dt=plan.dt, cmd=cmd)
