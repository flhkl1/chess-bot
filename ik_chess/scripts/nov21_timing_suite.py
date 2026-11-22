"""#147: the real-limits timing (real/timing.py) against the session's uniform slowdown and the IK agent's per-segment law, on the stock rig's planned moves and on the team's logged runs.
Every durations is a PLAN duration (what the replayer streams at x1); the guard numbers are PREDICTED by the servo model (direction-dependent droop + lag, real/servo_model.py), NOT measured: a hypothesis check
that the faster schedule would not trip the replayer's stall guard (40 mm high-passed, 1 s) or its near-piece guard (max(5 mm, half the planned clearance), kinds other than move / park).
  python nov21_timing_suite.py moves  [--game]      # RUNG0 + the game-1 robot moves, planned on the twin
  python nov21_timing_suite.py logged RUNS_DIR      # each runs/*/joints.jsonl: the logged command path, re-timed, guards predicted"""
import argparse, json, sys, os
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(Path(__file__).resolve().parent))
os.environ.setdefault("MUJOCO_GL", "osmesa")
from nov21_validate import RUNG0, build  # noqa: E402
from real.safety import retime, validate_trajectory  # noqa: E402
from real.servo_model import predicted_measured  # noqa: E402


def slowed(plan, scale):
    """The uniform slowdown the session applies: the same path, ticks 1/scale longer (resampled to the plan's dt)."""
    traj = np.asarray(plan.traj, float)
    n = len(traj)
    us = np.arange(0, n - 1 + 1e-9, scale)
    from dataclasses import replace
    idx = np.minimum(np.round(us).astype(int), n - 1)
    new = np.stack([np.interp(us, np.arange(n), traj[:, j]) for j in range(6)], 1)
    return replace(plan, traj=new, clear_m=None if plan.clear_m is None else np.asarray(plan.clear_m)[idx], kinds=None if plan.kinds is None else [plan.kinds[j] for j in idx])


def guards(plan, tw, near_floor=5.0, stall_mm=40.0, T=1.0):
    """Predicted stall-guard and near-piece-guard numbers for a plan streamed at its own dt."""
    traj = np.asarray(plan.traj, float)
    dt = plan.dt
    pm = predicted_measured(traj, dt, tw.sag.gravity_torque)
    base = traj[0, :5] - pm[0, :5]
    ref = traj[:, :5] - base
    e = pm[:, :5] - ref
    a = dt / (T + dt)
    ema = e[0].copy()
    hp, lim = [], []
    kinds = plan.kinds
    clear = None if plan.clear_m is None else np.asarray(plan.clear_m, float)
    for i in range(len(traj)):
        ema = ema + a * (e[i] - ema)
        if i % 2:
            continue
        h = 1000.0 * float(np.linalg.norm(tw.points_of(ref[i] + (e[i] - ema)) - tw.points_of(ref[i]), axis=1).max())
        l_ = stall_mm
        if kinds is not None and kinds[i] not in ("move", "park"):
            c = 1000.0 * clear[i] if clear is not None and np.isfinite(clear[i]) else 1e3
            l_ = min(stall_mm, max(near_floor, 0.5 * c))
        hp.append(h); lim.append(l_)
    hp, lim = np.array(hp), np.array(lim)
    margin = lim - hp
    return dict(max_hp_mm=round(float(hp.max()), 1), min_margin_mm=round(float(margin.min()), 1), n_over=int((margin < 0).sum()), n_ticks=len(hp),
                max_lag_deg=round(float(np.degrees(np.abs(e).max())), 1))


def run_moves(a):
    cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json"))
    tw = s.twin
    cases = list(RUNG0)
    if a.game:
        b = chess.Board()
        for u in ["g1f3", "g7g6", "d2d4", "f8g7", "c2c4", "g8f6"]:
            if len(b.move_stack) % 2 == 1:
                cases.append((f"game1 {u}", b.fen(), u))
            b.push(chess.Move.from_uci(u))
    rows = []
    for label, fen, uci in cases:
        board = chess.Board(fen)
        plan = tw.plan_move(board, chess.Move.from_uci(uci), s._sim_q.copy(), None)
        if not plan.ok:
            rows.append(dict(case=label, ok=False, why=plan.why)); print(label, "PLAN FAILED", plan.why[:80], flush=True); continue
        p_u, sc = retime(plan, s.base_lim, 1.0)
        uni = slowed(plan, sc)
        mine, rep = s.timed(plan)
        r = dict(case=label, ok=True, planner_s=round(plan.duration_s, 1), uniform_scale=round(float(sc), 3), T_uniform=round(len(uni.traj) * uni.dt, 1), T_topp=round(len(mine.traj) * mine.dt, 1))
        r["safety_topp"] = validate_trajectory(mine.traj, mine.dt, s.base_lim, tw.tcp_of, 1.0, start_q=s._sim_q) or "pass"
        _, sc2 = retime(mine, s.base_lim, 1.0)
        r["cap_scale_after_topp"] = round(float(sc2), 3)
        for nm, p in (("uniform", uni), ("topp", mine)):
            r["guards_" + nm] = guards(p, tw)
        r["binding"] = [dict(kind=x["kind"], T_old=round(x["T_old"], 2), T_new=round(x["T_new"], 2), b={k: round(v, 2) for k, v in (x.get("binding") or {}).items() if k != "_peak_util"}) for x in rep]
        if a.diag and a.diag == label:
            from real.timing import TimingParams, guard_trace
            P_ = TimingParams(vmax=np.zeros(5))
            for nm, p_ in (("uniform", uni), ("topp", mine)):
                gi, hp, lim = guard_trace(p_.traj, p_.dt, p_.kinds, p_.clear_m, tw, P_)
                v = np.abs(np.gradient(p_.traj[:, :5], p_.dt, axis=0))
                print(f"  DIAG {nm}: {int((hp > lim).sum())} ticks over of {len(gi)}", flush=True)
                for k in np.flatnonzero(hp > lim)[:40]:
                    i = int(gi[k])
                    print(f"    t={i * p_.dt:6.2f}s kind={p_.kinds[i]:8s} clear={1000 * p_.clear_m[i] if np.isfinite(p_.clear_m[i]) else float('nan'):6.1f}mm hp={hp[k]:5.1f} lim={lim[k]:5.1f} speed_deg_s={np.degrees(v[i]).round(1).tolist()}", flush=True)
        rows.append(r)
        g = r["guards_topp"]
        print(f"{label:24s} planner {r['planner_s']:5.1f}s | uniform x{sc:.2f} {r['T_uniform']:5.1f}s | topp {r['T_topp']:5.1f}s | safety {r['safety_topp'] if r['safety_topp']=='pass' else 'REJECT'} | "
              f"topp guards: max hp {g['max_hp_mm']} mm, min margin {g['min_margin_mm']} mm, over {g['n_over']}/{g['n_ticks']} | uniform min margin {r['guards_uniform']['min_margin_mm']}", flush=True)
    ok = [r for r in rows if r.get("ok")]
    if ok:
        tu, tt = (sum(r[k] for r in ok) for k in ("T_uniform", "T_topp"))
        print(f"TOTAL over {len(ok)} moves: uniform {tu:.0f} s, topp {tt:.0f} s (x{tu / tt:.2f} vs uniform); topp guard trips: {sum(r['guards_topp']['n_over'] > 0 for r in ok)} moves, safety rejects: {sum(r['safety_topp'] != 'pass' for r in ok)}")
    return rows


def run_logged(a):
    from dataclasses import replace
    from real.twin import Plan
    from real.timing import TimingParams, retime_plan
    cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json"))
    tw = s.twin
    lim = s.base_lim
    rows = []
    for d in sorted(Path(a.dir).glob("*/joints.jsonl")):
        recs = [json.loads(l) for l in open(d)]
        if len(recs) < 40:
            continue
        t = np.array([r["t"] for r in recs]); cmd = np.array([r["cmd"] for r in recs], float)
        dt_log = float(np.median(np.diff(t)))
        # the logged command path (already slowed by the session) -> a plan at 0.02 s per row, near-piece phases flagged as the replay check does (jaw moving +-1.5 s, or TCP < 55 mm)
        n = len(cmd)
        us = np.arange(0, n - 1 + 1e-9, 0.02 / dt_log)
        traj = np.stack([np.interp(us, np.arange(n), cmd[:, j]) for j in range(6)], 1)
        jaw = traj[:, 5]
        act = np.zeros(len(traj), bool)
        k5 = max(1, int(0.5 / 0.02))
        act[k5:] = np.abs(jaw[k5:] - jaw[:-k5]) > 0.02
        near = np.zeros(len(traj), bool)
        for i0 in np.flatnonzero(act):
            near[max(0, i0 - 75):i0 + 76] = True
        near |= np.array([tw.tcp_of(q[:5])[2] < 0.055 for q in traj])
        kinds = ["approach" if x else "move" for x in near]
        clear = np.where(near, 0.010, 0.2)                       # the old logs carry no planned clearance: 10 mm near pieces (guard 5 mm = the floor), free elsewhere
        plan = Plan(name=d.parent.name, traj=traj, dt=0.02, kinds=kinds, clear_m=clear)
        try:
            vm = np.zeros(5) if lim.joint_speed is None else np.asarray(lim.joint_speed, float)
            prm = TimingParams(vmax=vm, max_speed=lim.max_speed)
            mine, rep = retime_plan(plan, tw, prm)
        except Exception as e:
            rows.append(dict(run=d.parent.name, error=str(e)[:120])); print(d.parent.name, "ERROR", str(e)[:100], flush=True); continue
        g_new, g_log = guards(mine, tw), guards(plan, tw)
        T_log = (t[-1] - t[0])
        rows.append(dict(run=d.parent.name, T_logged=round(float(T_log), 1), T_path_plan=round(len(plan.traj) * 0.02, 1), T_topp=round(len(mine.traj) * 0.02, 1), guards_topp=g_new, guards_logged_path=g_log))
        print(f"{d.parent.name}: logged {T_log:6.1f} s | topp {len(mine.traj) * 0.02:6.1f} s (x{T_log / (len(mine.traj) * 0.02):.1f}) | predicted hp max {g_new['max_hp_mm']:5.1f} mm, min margin {g_new['min_margin_mm']:+5.1f} mm, over {g_new['n_over']}/{g_new['n_ticks']} | at the logged speed: max hp {g_log['max_hp_mm']:5.1f}, margin {g_log['min_margin_mm']:+5.1f}", flush=True)
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("suite")
    ap.add_argument("dir", nargs="?", default=None)
    ap.add_argument("--game", action="store_true")
    ap.add_argument("--out", default=None)
    ap.add_argument("--diag", default=None, help="case label: print every tick over its guard limit (kind, planned clearance, hp, limit, joint speeds)")
    a = ap.parse_args()
    rows = run_moves(a) if a.suite == "moves" else run_logged(a)
    if a.out:
        json.dump(rows, open(a.out, "w"), indent=1, default=float)
