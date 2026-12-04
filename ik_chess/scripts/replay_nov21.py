"""cb-rix3 task 2: replay every Nov 21 single-piece relocate in the stock-rig twin with the CURRENT main planner and compare with what really happened.

For each run: a board with the one piece (and two kings), the twin built from calib/ik_real.json (stock rig), the piece at the camera-measured position the runner used (relocate_*/pieces.json), start pose = the
first logged command. Reported per run: did the planner plan it (ok / why), plan duration, and the PATH difference to the real run's logged command stream (time-independent: for every logged command
row, the distance in joint space to the nearest planned row; max and median, deg), the end pose difference, and the real stream's own tracking (measured - commanded) for the sim-vs-real gap.
    python ik_chess/scripts/replay_nov21.py --out DIR            (run from the repo root, via dibs: it builds the twin)"""
import argparse, json, os, sys
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "robot"))

# run -> (relocate grab that supplied the measured position, piece type, from, to). Types: the grab's YOLO call, except 16:06 where the log's own note says the queen was moved.
RUNS = {
    "20261121_141803": ("relocate_20261121_141745", "queen", "d5", "a2"), "20261121_151732": ("relocate_20261121_151713", "queen", "d5", "a2"),
    "20261121_152400": ("relocate_20261121_152333", "queen", "d5", "a2"), "20261121_153226": ("relocate_20261121_153217", "queen", "d5", "a2"),
    "20261121_153648": ("relocate_20261121_153637", "queen", "d5", "a2"), "20261121_154744": ("relocate_20261121_154734", "queen", "d5", "a2"),
    "20261121_160131": ("relocate_20261121_160120", "queen", "d5", "a2"), "20261121_160426": ("relocate_20261121_160410", "queen", "d5", "a2"),
    "20261121_160613": ("relocate_20261121_160602", "queen", "d5", "a2"), "20261121_161132": ("relocate_20261121_161122", "queen", "d5", "a2"),
    "20261121_161249": ("relocate_20261121_161239", "queen", "d5", "g7"), "20261121_161454": ("relocate_20261121_161444", "queen", "d5", "b8"),
    "20261121_161733": ("relocate_20261121_161726", "queen", "d5", "d3"), "20261121_162057": ("relocate_20261121_162039", "pawn", "d5", "d4"),
    "20261121_181755": (None, "pawn", "d5", "d4"),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--runs", default="")
    a = ap.parse_args()
    from real.config import Config
    from real.twin import Twin
    from board_geometry import load_board_model
    cfg = Config.load(None)
    tw = Twin(cfg, load_board_model(cfg.board_model))
    out = []
    for run, (grab, typ, src, dst) in RUNS.items():
        if a.runs and run not in a.runs.split():
            continue
        rows = [json.loads(x) for x in open(ROOT / "runs" / run / "joints.jsonl")] if (ROOT / "runs" / run / "joints.jsonl").exists() else []
        piece = chess.Piece(chess.PIECE_NAMES.index(typ), chess.WHITE)
        b = chess.Board(None)
        b.set_piece_at(chess.parse_square(src), piece)
        b.set_piece_at(chess.parse_square("e1"), chess.Piece(chess.KING, chess.WHITE))
        b.set_piece_at(chess.parse_square("e8"), chess.Piece(chess.KING, chess.BLACK))
        b.turn = chess.WHITE
        off = None
        if grab and (ROOT / "runs" / grab / "pieces.json").exists():
            p = json.load(open(ROOT / "runs" / grab / "pieces.json"))
            p = [x for x in p if x["square"] == src]
            if p:
                off = {src: np.array(p[0]["centre_mm"], float) / 1000.0}
        q0 = np.array(rows[0]["cmd"], float) if rows else tw.ready_q()
        rec = dict(run=run, piece=typ, move=src + dst, measured_offset_used=off is not None)
        try:
            pl = tw.plan_move(b, chess.Move.from_uci(src + dst), q0, off)
        except Exception as e:
            rec.update(plan_ok=False, why=f"{type(e).__name__}: {e}")
            out.append(rec)
            print(rec, flush=True)
            continue
        rec.update(plan_ok=bool(pl.ok), why=pl.why, plan_ticks=len(pl.traj), plan_s=round(pl.duration_s, 1), planning_wall_s=round(pl.plan_s, 1))
        if pl.ok and rows:
            P = np.asarray(pl.traj, float)[:, :5]
            C = np.array([r["cmd"][:5] for r in rows], float)
            M = np.array([r["meas"][:5] for r in rows], float)
            d = np.degrees(np.min(np.linalg.norm(C[:, None, :] - P[None, :, :], axis=2), axis=1))
            rec.update(real_cmd_ticks=len(rows), real_s=round(rows[-1]["t"] - rows[0]["t"], 1), path_dev_max_deg=round(float(d.max()), 2), path_dev_median_deg=round(float(np.median(d)), 2),
                       end_pose_dev_deg=round(float(np.degrees(np.linalg.norm(C[-1] - P[-1]))), 2),
                       track_err_max_deg=round(float(np.degrees(np.abs(M - C).max())), 2), track_err_median_deg=round(float(np.degrees(np.median(np.abs(M - C)))), 2))
            res = pl.result
            if res is not None:
                rec.update(sim_err_mm=None if res.err_mm != res.err_mm else round(float(res.err_mm), 2), sim_knocked=list(res.knocked))
        out.append(rec)
        print(rec, flush=True)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    json.dump(out, open(Path(a.out) / "replay.json", "w"), indent=1, default=float)


main()
