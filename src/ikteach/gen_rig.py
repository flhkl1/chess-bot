"""IK demonstrations on the team's REAL rig layout (branch nov21 / nov21-int): STOCK SO-101 (the robot plays Black), 27.25 mm folding board with the
2.1 mm hinge gap, measured pieces (absolute sizes, never scaled with the board), arm raised on its book, jaw friction from calib/ik_real.json
(rubber bands over the pads: setup.jaw_mu). It plays a PGN: for every Black move it plans and executes the move in the twin (the same planner the real runner
uses, in dry-run) from the parking pose with the board in the position after White's move, and records the executed frames in the exporter's trace format.
White's moves are applied to the board by hand (a human does that on the real rig). One episode per Black move.

  python gen_rig.py --rig <pin_rig dir> --pgn game.pgn --out-prefix out/r000 --mode refined --seed 1 --max-moves 5

Modes (see nov21_validate.py): clean = pieces at the square centres; refined = pieces 4.5 mm off, the wrist look returns the truth plus 1 mm noise
(the real calibration error); raw = 4.5 mm off and no wrist correction.
Writes <prefix>.trace.npz, <prefix>_log.json (play_game format) and <prefix>_perturb.json (provenance, no perturbations here).
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import chess
import chess.pgn
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--rig", type=Path, required=True)
ap.add_argument("--pgn", type=Path, required=True)
ap.add_argument("--out-prefix", type=Path, required=True)
ap.add_argument("--mode", default="refined", choices=["clean", "refined", "raw"])
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--max-moves", type=int, default=999, help="stop after this many Black moves")
ap.add_argument("--jaw-mu", type=float, default=None, help="override setup.jaw_mu of calib/ik_real.json")
a = ap.parse_args()

for p in (a.rig / "ik_chess", a.rig / "src", a.rig / "ik_chess" / "scripts"):
    sys.path.insert(0, str(p))
import nov21_validate as V  # noqa: E402  (builds the Session / Twin exactly as the team's sim validation does)

cfg_path = a.rig / "calib" / "ik_real.json"
if a.jaw_mu is not None:
    d = json.load(open(cfg_path))
    d["setup"]["jaw_mu"] = a.jaw_mu
    tmp = a.out_prefix.parent / f".{a.out_prefix.name}_ik_real.json"
    tmp.parent.mkdir(parents=True, exist_ok=True)
    json.dump(d, open(tmp, "w"))
    cfg_path = tmp
cfg, bm, s, rng = V.build(a.mode, a.seed, str(cfg_path))
tw = s.twin
from ik_chess.player import move_kind  # noqa: E402
from ik_chess.record import Trace  # noqa: E402

tr = Trace(tw.w, every=4)
tw.mo.trace = tr
tr.attach_skills([tw.mo])
g = chess.pgn.read_game(open(a.pgn))
board, log, n, t0 = g.board(), [], 0, time.time()
a.out_prefix.parent.mkdir(parents=True, exist_ok=True)
for mv in g.mainline_moves():
    if board.turn == chess.BLACK:                     # the robot plays Black
        san, kind = board.san(mv), move_kind(board, mv)
        tr.ply = board.ply() + 1
        tr.caption = f"Move {board.ply() // 2 + 1}... {san}"
        tr.special = kind != "normal"
        plan = tw.plan_move(board, mv, s._sim_q.copy(), V.offsets_for(a.mode, board, tw, rng))
        r = plan.result
        ok = bool(plan.ok)
        print(tr.ply, san, kind, "OK" if ok else f"FAIL {plan.why}", f"err={getattr(r, 'err_mm', float('nan')):.1f}mm", f"wall={time.time() - t0:.0f}s", flush=True)
        log.append(dict(ply=tr.ply, san=san, kind=kind, ok=ok, retries=0, first_try_ok=ok, phase=getattr(r, "phase", ""), why=plan.why, err_mm=getattr(r, "err_mm", float("nan")),
                        sim_s=getattr(r, "sim_s", 0.0), knocked=getattr(r, "knocked", []), max_tilt=getattr(r, "max_tilt", 0.0), adjusts=getattr(r, "adjusts", []),
                        timeline=getattr(r, "timeline", []), failed_attempts=list(tw.player.attempt_log), events=getattr(r, "events", []), min_clear_mm=getattr(r, "min_clear_mm", float("nan")),
                        grasps=getattr(r, "grasps", []), place=getattr(r, "place", []), touches=getattr(r, "touches", {}), drag=getattr(r, "drag", {}),
                        nontarget_max_disp_mm=getattr(r, "nontarget_max_disp_mm", 0.0), tray_tilted=getattr(r, "tray_tilted", [])))
        n += 1
        if n >= a.max_moves:
            break
    board.push(mv)
tr.special = False
tr.save(str(a.out_prefix) + ".trace.npz")
pin = (a.rig / "PIN_COMMIT.txt").read_text().strip() if (a.rig / "PIN_COMMIT.txt").exists() else None
json.dump(dict(args=dict(pgn=str(a.pgn), mode=a.mode, seed=a.seed, rig=str(a.rig), hold_oracle=False, boardscan=False), plies=log), open(str(a.out_prefix) + "_log.json", "w"), indent=1, default=float)
prof = cfg.setup.get("piece_profiles")
json.dump(dict(frac=0.0, seed=a.seed, plies={}, pin_commit=pin, jaw_mu=float((cfg.setup or {}).get("jaw_mu", 0.3)), noslip_iterations=int(os.environ.get("IK_NOSLIP", "0")),
               wrist_mount=dict(pose=getattr(sys.modules.get("ik_chess.wristcam"), "MOUNT", None), ik_wrist_hw=os.environ.get("IK_WRIST_HW", "0")),
               rig=dict(name="nov21 stock SO-101, folding 27.25 mm board, measured pieces", piece_profiles=str(prof), arm=cfg.arm, hinge_gap=cfg.setup.get("hinge_gap"),
                        arm_raise=cfg.setup.get("arm_raise"), piece_scale=1.0, mode=a.mode, robot_color=cfg.robot_color)), open(str(a.out_prefix) + "_perturb.json", "w"), indent=1, default=str)
print("wrote", a.out_prefix, "episodes", len(log), "ok", sum(x["ok"] for x in log))
