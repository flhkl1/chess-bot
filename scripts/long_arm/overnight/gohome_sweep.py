#!/usr/bin/env python3
"""Item 2 of #542: go home from a low hover over every square, the new go_home (IK_HOME_FLOOR on) against the old one, on the rig's twin.

Start pose: the runner's own hover at --height (default 70 mm TCP over the board: the wrist loop's post-release look stands at 70-90 mm),
with a pawn standing on that square (the piece just placed). Per square and per version:
  lowest   the lowest point of the arm over the board on the EXECUTED trajectory, real height (FK minus the expected sag), the start column left out
  T_arm    the plan's duration on the real arm (safety.retime: the whole plan slowed until no joint is over its cap)
  plan_s   planning time (the arm stands still meanwhile)
  how      the chosen candidate / WARNING (no candidate holds the floor) / FAIL
Run from the rig's checkout:  cd ~/Desktop/chess/chess-bot-long-arm && .../ik_py.sh .../gohome_sweep.py --out DIR [--squares a1,b2]
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.twin import Twin  # noqa: E402
from ik_chess import motion as MO  # noqa: E402
import chess  # noqa: E402


def real_T(traj, dt, cfg):
    """Duration on the real arm: safety.retime's rule (max_speed_rad_s overall, joint_speed_dps per joint)."""
    traj = np.asarray(traj, float)
    v = np.abs(np.diff(traj[:, :5], axis=0)) / dt
    cap = np.radians(np.asarray(cfg.joint_speed_dps, float)) if cfg.joint_speed_dps else None
    sc = min(1.0, cfg.max_speed_rad_s / max(v.max(), 1e-9))
    if cap is not None:
        sc = min(sc, *(cap[j] / v[:, j].max() for j in range(5) if v[:, j].max() > 0))
    return len(traj) * dt / sc


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--squares", default=None)
    ap.add_argument("--height", type=float, default=0.070)
    ap.add_argument("--config", default="calib/ik_real_long.json")
    ap.add_argument("--from-runs", default=None, help="JSON [{square, run}]: start each go home from the joints the real arm had when that recording planned its go home")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    cfg = Config.load(a.config)
    tw = Twin(cfg, load_model(cfg.board_model))
    kin, cl, L = tw.kin, tw.mo.cl, tw.L
    msgs = []
    log0 = tw.mo.log
    tw.mo.log = lambda s, *x, **k: (msgs.append(str(s)), log0(s, *x, **k))[1]
    q_home = np.array(tw.w.home_q[0], float)
    lh = tw.plan_leave_home(q_home, chess.Board(None))             # the runner leaves home to the ready pose before any hover (Session.go_ready)
    q_ready = np.asarray(lh.traj[-1], float) if lh.ok else q_home
    print('leave home:', lh.ok, getattr(lh, 'why', ''), flush=True)
    squares = a.squares.split(",") if a.squares else [f + r for r in "12345678" for f in "abcdefgh"]
    starts = {}
    if a.from_runs:
        for e in json.loads(Path(a.from_runs).read_text()):
            ev = [json.loads(l) for l in open(Path(e["run"]) / "events.jsonl")]
            th = max(x["t"] for x in ev if x.get("event") == "plan" and x.get("name") == "go home")
            J = [json.loads(l) for l in open(Path(e["run"]) / "joints.jsonl")]
            starts[e["square"] + "@" + Path(e["run"]).name] = (e["square"], np.array([r for r in J if r["t"] < th][-1]["meas"], float))
        squares = list(starts)
    rows = []
    for key in squares:
        sq, q_start = starts.get(key, (key, None))
        board = chess.Board(None)
        board.set_piece_at(chess.parse_square(sq), chess.Piece(chess.PAWN, chess.BLACK))
        row = {"square": key}
        if q_start is not None:
            q0 = q_start
        try:
            if q_start is not None:
                raise StopIteration
            ph = tw.plan_hover(chess.Board(None), [sq], q_ready, a.height, empty=True)      # the start pose (the planner will not hover this low over a piece); go home then plans WITH the pawn
        except StopIteration:
            ph = None
        except Exception as e:  # noqa: BLE001
            ph = None
            row["hover"] = f"{type(e).__name__}: {e}"[:120]
        if q_start is None and (ph is None or not ph.ok):
            row.setdefault("hover", getattr(ph, "why", "no hover"))
            rows.append(row)
            print(sq, "no hover:", row["hover"], flush=True)
            continue
        if q_start is None:
            q0 = np.asarray(ph.traj[-1], float)
        col = np.asarray(kin.fk(q0[:5])[0][:2], float)
        for name, on in (("new", True), ("old", False)):
            MO.HOME_FLOOR = on
            msgs.clear()
            t = time.time()
            try:
                p = tw.plan_go_home(q0, board)
            except Exception as e:  # noqa: BLE001
                row[name] = {"how": f"FAIL {type(e).__name__}: {e}"[:140]}
                continue
            plan_s = time.time() - t
            if not p.ok:
                row[name] = {"how": f"FAIL {p.why}"[:140], "plan_s": round(plan_s, 2)}
                continue
            tr = np.asarray(p.traj, float)
            low = cl.lowest_over_board(list(tr), col, L.top_max, getattr(tw.mo, "home_floor_sag", MO.HOME_FLOOR_SAG), MO.HOME_FLOOR_SAG_R, kin.pan_xy,
                                       getattr(tw.mo, "home_floor_sag0", MO.HOME_FLOOR_SAG0))     # the same real height the planner's floor uses (the rig's setup.home_floor)
            chosen = next((m for m in msgs if "go_home: candidate" in m or "go_home: chain" in m), "")
            m = re.search(r"candidate (\d+)/(\d+)|chain (\d+)/(\d+)", chosen)
            how = ("WARNING floor not met; " if any("WARNING" in s for s in msgs) else "") + (m.group(0) if m else "?")
            row[name] = {"lowest_mm": round(low * 1000, 1), "T_arm_s": round(real_T(tr, p.dt, cfg), 2), "plan_s": round(plan_s, 2), "how": how}
        MO.HOME_FLOOR = True
        rows.append(row)
        n, o = row.get("new", {}), row.get("old", {})
        print(f"{sq}: new {n.get('lowest_mm')} mm {n.get('T_arm_s')} s plan {n.get('plan_s')} s [{n.get('how')}] | old {o.get('lowest_mm')} mm {o.get('T_arm_s')} s plan {o.get('plan_s')} s", flush=True)
        (out / "gohome_sweep.json").write_text(json.dumps(rows, indent=1))
    floor_mm = (tw.mo.tall + MO.HOME_FLOOR_MARGIN) * 1000
    ok = [r for r in rows if "lowest_mm" in r.get("new", {}) and "lowest_mm" in r.get("old", {})]
    if not ok:
        print(json.dumps(rows, indent=1)); return
    worse_low = [r["square"] for r in ok if r["new"]["lowest_mm"] < r["old"]["lowest_mm"] - 0.5]
    slower = [r["square"] for r in ok if r["new"]["T_arm_s"] > r["old"]["T_arm_s"] + 0.05]
    summ = dict(squares=len(rows), compared=len(ok), floor_mm=round(floor_mm, 1),
                new_below_floor=[r["square"] for r in ok if r["new"]["lowest_mm"] < floor_mm],
                old_below_floor=[r["square"] for r in ok if r["old"]["lowest_mm"] < floor_mm],
                new_lower_than_old=worse_low, new_slower_than_old=slower,
                lowest_mm={"new_min": min(r["new"]["lowest_mm"] for r in ok), "old_min": min(r["old"]["lowest_mm"] for r in ok),
                           "new_median": float(np.median([r["new"]["lowest_mm"] for r in ok])), "old_median": float(np.median([r["old"]["lowest_mm"] for r in ok]))},
                T_arm_s={"new_mean": float(np.mean([r["new"]["T_arm_s"] for r in ok])), "old_mean": float(np.mean([r["old"]["T_arm_s"] for r in ok]))},
                plan_s={"new_mean": float(np.mean([r["new"]["plan_s"] for r in ok])), "old_mean": float(np.mean([r["old"]["plan_s"] for r in ok]))},
                warnings=[r["square"] for r in ok if "WARNING" in r["new"]["how"]],
                fails={k: [r["square"] for r in rows if "FAIL" in str(r.get(k, {}).get("how", ""))] for k in ("new", "old")},
                no_hover=[r["square"] for r in rows if "hover" in r])
    (out / "gohome_sweep_summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
