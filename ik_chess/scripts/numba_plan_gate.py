"""Gate for IK_SOLVER=numba on the real runner's twin (#367): plan the same moves with both solvers and compare what matters.
    (GATE_CONFIG=calib/ik_real_long.json GATE_BOARD=calib/board_model_long.json selects the long arm; the default is the stock rig)
    IK_SOLVER=fd     python ik_chess/scripts/numba_plan_gate.py record OUT_FD
    IK_SOLVER=numba  python ik_chess/scripts/numba_plan_gate.py record OUT_NB
                     python ik_chess/scripts/numba_plan_gate.py compare OUT_FD OUT_NB
record: per case, wall seconds of Twin.plan_move, ok, the executed joint stream (npz), the discrete choices (grasp heading / tilt, put-down heading / tilt / height, the plan's kinds sequence), and the
planner-independent clearance of the stream (real.clr_measure.measure: closest approach, per phase). compare: same discrete choices, joint paths within a tolerance, clearance not worse."""
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess")]
import numpy as np  # noqa: E402

CASES = [("e4", "e5", "e7e5"), ("e4 e5 Nf3", "Nc6", "b8c6"), ("e4 e5 Nf3 Nc6 Bc4", "Bc5", "f8c5"),
         ("Nf3 g6 d4 Bg7 c4 Nf6 Nc3", "O-O", "castle"), ("e4 d5 exd5", "Qxd5", "capture")]


def record(out):
    import chess
    from real.boardlayout import load_model
    from real.clr_measure import measure
    from real.config import Config
    from real.session import DRY, Session
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    cfg = Config.load(str(ROOT / os.environ.get("GATE_CONFIG", "calib/ik_real.json")))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    s = Session(cfg, load_model(str(ROOT / os.environ.get("GATE_BOARD", "calib/board_model.json"))), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
    tw = s.twin
    k = tw.mo.kin
    q0 = np.asarray(s._sim_q[:5], float)
    k.solve(k.fk(q0)[0] + np.array([0.01, 0.0, 0.0]), 0.0, 0.0, q0)          # warm-up (numba compiles on the first call; the compiled code is cached on disk afterwards)
    for line, san, name in CASES:
        b = chess.Board()
        for t in line.split():
            b.push(b.parse_san(t))
        mv = b.parse_san(san)
        tw.mo.grasp_log.clear(); tw.mo.place_log.clear()
        t0 = time.time()
        plan = tw.plan_move(b, mv, s._sim_q.copy(), None)
        secs = time.time() - t0
        rec = dict(name=name, ok=bool(plan.ok), why=plan.why, plan_s=round(secs, 1), n=len(plan.traj),
                   grasps=[dict(piece=g["piece"], yaw=g["yaw"], tilt=g["tilt"], target_margin_mm=g["target_margin_mm"], neighbour_mm=g["neighbour_mm"]) for g in tw.mo.grasp_log],
                   places=[dict(piece=p["piece"], yaw_deg=p["yaw_deg"], tilt=p["tilt"], height_mm=p["height_mm"]) for p in tw.mo.place_log],
                   kinds_runs=[k for i, k in enumerate(getattr(plan, "kinds", []) or []) if i == 0 or plan.kinds[i - 1] != k],
                   verified=(plan.clearance or {}).get("verified", {}).get("kept"), tries=(plan.clearance or {}).get("placement_tries"))
        if plan.ok:
            t0 = time.time(); m, _ = measure(tw, plan, b, mv); rec["measure_s"] = round(time.time() - t0, 1)
            rec["non_min_mm"] = m["non_min_mm"]; rec["non_by_phase"] = m["non_by_phase"]; rec["roll"] = [m["roll_min_deg"], m["roll_max_deg"]]
            np.savez(out / f"{name}.npz", traj=np.asarray(plan.traj))
        (out / f"{name}.json").write_text(json.dumps(rec, indent=1))
        print(f"CASE {name}: ok={plan.ok} plan {secs:.1f} s, {len(plan.traj)} ticks, grasps {[g['yaw'] for g in rec['grasps']]} places {[p['yaw_deg'] for p in rec['places']]} non_min {rec.get('non_min_mm')}", flush=True)


def compare(a, b, tol_rad=0.02):
    a, b = Path(a), Path(b); bad = 0
    print(f"{'case':8} {'plan s fd':>9} {'plan s nb':>9} {'ticks fd/nb':>12} {'max|dq| rad (mean)':>20} {'non_min fd/nb mm':>18}  discrete choices")
    for ja in sorted(a.glob("*.json")):
        ra = json.loads(ja.read_text()); rb = json.loads((b / ja.name).read_text())
        # the headings and tilts are the choices; the margins, the piece height in the jaws (height_mm) and the clearances are measurements
        ch = lambda r: ([(g["piece"], g["yaw"], g["tilt"]) for g in r["grasps"]], [(p["piece"], p["yaw_deg"], p["tilt"]) for p in r["places"]], r["kinds_runs"], r["ok"], r["verified"])
        same = ch(ra) == ch(rb)
        d = mean = float("nan")
        if ra["ok"] and rb["ok"]:
            ta, tb = np.load(a / f"{ra['name']}.npz")["traj"], np.load(b / f"{ra['name']}.npz")["traj"]
            if ta.shape == tb.shape:
                d = float(np.abs(ta[:, :5] - tb[:, :5]).max()); mean = float(np.abs(ta[:, :5] - tb[:, :5]).mean())
        clr_ok = (not ra["ok"]) or (rb["non_min_mm"] >= ra["non_min_mm"] - 0.05 and all(rb["non_by_phase"].get(k, 50) >= v - 0.05 for k, v in ra["non_by_phase"].items()))
        both_fail = (not ra["ok"]) and (not rb["ok"]) and ra["why"] == rb["why"]          # the same refusal with both solvers is the same outcome
        ok = same and clr_ok and (both_fail or d <= tol_rad)
        bad += not ok
        print(f"{ra['name']:8} {ra['plan_s']:9.1f} {rb['plan_s']:9.1f} {ra['n']:>5}/{rb['n']:<6} {d:12.2e} ({mean:.1e}) {ra.get('non_min_mm')}/{rb.get('non_min_mm')}  {'SAME' if same else 'DIFFERENT'} {'' if clr_ok else 'CLEARANCE WORSE'} {'OK' if ok else 'FAIL'}")
    print("RESULT", "all cases within tolerance" if not bad else f"{bad} case(s) outside the gate")
    return bad


if __name__ == "__main__":
    if sys.argv[1] == "record":
        record(sys.argv[2])
    else:
        sys.exit(1 if compare(sys.argv[2], sys.argv[3]) else 0)
