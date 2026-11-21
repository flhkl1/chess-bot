"""Load test for weak joints: move the arm through a few waypoints, HOLD at each, and log how well every joint follows
together with each servo's own load, current, temperature, error status and live torque limit. Next to each waypoint
it prints the gravity torque the twin predicts, so a joint that stops following (weakness) or trips its protection
(status flags, torque limit dropping to Protective_Torque) shows where and at what load.

Waypoints, one of:
  --path leave_home [--fractions 0.1,0.2,...]   stages along the planner's own path out of the parking pose (the move
                                                that failed on 2026-11-21), all joints moving together
  --joint elbow_flex --steps -5,-10,...         one joint stepped relative to the start pose, the others holding

  python ik_chess/real/joint_test.py --path leave_home                # DRY RUN: checks + predicted torques
  python ik_chess/real/joint_test.py --path leave_home --execute      # real arm (typed confirmation)

The arm goes back to the start pose at the end (the same waypoints in reverse). Aborts (arm HOLDS its present pose,
torque stays on): tracking error > --track_tol on any joint for 0.5 s, a servo error status 3 ticks in a row,
(only with --max_temp) a temperature above it, e-stop (space / Esc / q, Ctrl-C, or a file named ESTOP). Log: runs/test_<time>/log.jsonl + summary.json.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.config import Config  # noqa: E402
from real.safety import EStop, Limits  # noqa: E402
from real.twin import MIN_CLEAR, Twin  # noqa: E402
from ik_chess import arm as A  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
SHORT = ["pan", "lift", "elbow", "wflex", "wroll"]
TELEMETRY = ["Present_Load", "Present_Current", "Present_Temperature", "Present_Voltage", "Status", "Torque_Limit"]
CONFIRM = "MOVE THE ARM"


def gravity_torque(tw, q5):
    """Static joint torques (N.m) from the twin at pose q5; None if the pose is outside the model's joint range
    (MuJoCo's limit constraint then dominates the inverse dynamics)."""
    import mujoco
    m = tw.w.m
    d = mujoco.MjData(m)
    d.qpos[:] = tw.w.d.qpos
    for a, v in zip(tw.kin.qa[:5], q5):
        d.qpos[a] = v
    jid = [m.joint(f"r0_{j}").id for j in JOINTS]
    lo, hi = m.jnt_range[jid].T
    if np.any(q5 < lo - 1e-3) or np.any(q5 > hi + 1e-3):
        return None
    mujoco.mj_inverse(m, d)
    return np.array([d.qfrc_inverse[m.jnt_dofadr[j]] for j in jid])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--path", choices=["leave_home", "home", "pose"], default=None,
                    help="leave_home: stages of the planner's path out of the parking pose (and back); home: straight back to "
                         "the parking pose from wherever the arm is; pose: straight to --target_deg and stay there")
    ap.add_argument("--target_deg", default=None, help="with --path pose: the target (6 model deg)")
    ap.add_argument("--fractions", default="0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8,0.9,1.0")
    ap.add_argument("--joint", choices=JOINTS, default=None)
    ap.add_argument("--steps", default="-5,-10,-15,-20", help="deg relative to the start pose (with --joint)")
    ap.add_argument("--speed", type=float, default=5.0, help="deg/s of the fastest joint while moving")
    ap.add_argument("--hold", type=float, default=2.0, help="s to hold at each waypoint")
    ap.add_argument("--track_tol", type=float, default=8.0, help="deg; abort if any joint exceeds it for 0.5 s")
    ap.add_argument("--max_temp", type=float, default=None,
                    help="deg C; abort if the median of 5 readings is above. Default OFF: the temperature reads on this "
                         "bus glitch (single-tick 44 / 103 C on a 34 C servo); temperatures are still logged")
    ap.add_argument("--start_deg", default=None, help="dry run only: start pose (6 model deg) instead of the parking pose")
    ap.add_argument("--config", default=None)
    ap.add_argument("--execute", action="store_true", help="REAL ARM. Asks for a typed confirmation.")
    a = ap.parse_args()
    if (a.path is None) == (a.joint is None):
        sys.exit("give exactly one of --path or --joint")

    cfg = Config.load(a.config)
    from real.driver import Units
    units = Units.from_config(cfg)
    from board_geometry import load_board_model
    tw = Twin(cfg, load_board_model(cfg.board_model), hw_limits=units.joint_limits_rad())
    lim = Limits.from_config(cfg, tw.jlo, tw.jhi, keep_inside=A.HOME_Q)

    drv = None
    if a.execute:
        from real.driver import LeRobotDriver
        drv = LeRobotDriver(cfg, units)
        drv.connect()                                    # torque on, goal = present: no jump
        q0 = drv.read_q()
    else:
        q0 = np.radians([float(v) for v in a.start_deg.split(",")]) if a.start_deg else A.HOME_Q.copy()
        print(f"DRY RUN from {'the given pose' if a.start_deg else 'the parking pose'} (pass --execute to run on the arm)")
    # the load on lift/elbow/wrist flex is what this test is about: those must start at the parking pose; pan and
    # wrist roll may differ (the planner plans the path out from the actual pose and it is checked below)
    if a.path == "leave_home" and np.abs(q0[1:4] - A.HOME_Q[1:4]).max() > 0.06:
        if drv:
            drv.close()
        sys.exit(f"lift/elbow/wrist flex are {np.degrees(np.abs(q0[1:4] - A.HOME_Q[1:4]).max()):.1f} deg from the "
                 "parking pose; --path leave_home must start there. Nothing was moved.")

    # waypoints (full 6-joint poses)
    if a.path == "home":
        out_wp, out_lab = [A.HOME_Q.copy()], ["parking pose"]
    elif a.path == "pose":
        out_wp, out_lab = [np.radians([float(v) for v in a.target_deg.split(",")])], ["target"]
    elif a.path == "leave_home":
        plan = tw.plan_leave_home(q0)
        if not plan.ok:
            sys.exit(f"leave-home plan failed: {plan.why}")
        tr = np.asarray(plan.traj)
        labels = [float(f) for f in a.fractions.split(",") if f.strip()]
        out_wp = [tr[min(len(tr) - 1, int(round(f * (len(tr) - 1))))] for f in labels]
        out_lab = [f"{int(round(f * 100))}%" for f in labels]
    else:
        j = JOINTS.index(a.joint)
        out_wp, out_lab = [], []
        for s in (float(x) for x in a.steps.split(",") if x.strip()):
            q = q0.copy(); q[j] += np.radians(s); out_wp.append(q); out_lab.append(f"{s:+.0f}deg")
    if a.path in ("home", "pose"):
        waypoints, labels = out_wp, out_lab
    else:
        # back to the start pose, nudged inside the limits: the arm rests ON its stops, a hair beyond the limits, and a
        # trajectory may start outside them but must end inside
        q_end = np.clip(q0, lim.lo, lim.hi)
        waypoints = out_wp + out_wp[-2::-1] + [q_end]
        labels = out_lab + [lb + " (back)" for lb in out_lab[-2::-1]] + ["start"]
        if np.abs(q_end - q0).max() > 1e-6:
            print(f"return pose nudged inside the limits by up to {np.degrees(np.abs(q_end - q0).max()):.2f} deg")
    for w in waypoints:
        w[5] = q0[5]                                     # the gripper never moves

    # checks in the twin: joint limits (start rule as in the safety layer), collisions and the TCP box per segment
    import chess
    tw._begin(q0, chess.Board())
    print(f"\n{'waypoint':>14s} {'TCP mm (x, y, z)':>22s} {'clear mm':>8s}   gravity N.m: " + " ".join(f"{s:>6s}" for s in SHORT[1:4]))
    ok, prev = True, q0
    for lb, w in zip(labels, waypoints):
        n = max(2, int(np.degrees(np.abs(w[:5] - prev[:5]).max()) / 0.5) + 1)
        seg = [prev + (w - prev) * k / (n - 1) for k in range(n)]
        clear = tw.mo.check(seg)
        p = tw.tcp_of(w[:5])
        inside = bool(np.all(w >= lim.lo - 1e-6) and np.all(w <= lim.hi + 1e-6))
        box = (lim.ws_xy[0] <= p[0] <= lim.ws_xy[1] and lim.ws_xy[2] <= p[1] <= lim.ws_xy[3] and lim.ws_z[0] <= p[2] <= lim.ws_z[1])
        bad = [m for m, c in (("collision", clear < MIN_CLEAR), ("joint limit", not inside), ("TCP box", not box)) if c]
        ok &= not bad
        g = gravity_torque(tw, w[:5])
        gs = " ".join(f"{v:+6.2f}" for v in g[1:4]) if g is not None else "   n/a (outside model range)"
        print(f"{lb:>14s} {str(np.round(p * 1000).astype(int).tolist()):>22s} {min(clear, 9.999) * 1000:8.1f}   {gs}  {', '.join(bad)}")
        prev = w
    if not ok:
        if drv:
            drv.close()
        sys.exit("\nTEST REJECTED, nothing was moved")
    if not a.execute:
        print("\nchecks PASS (dry run; nothing moved)")
        return

    print("=" * 70 + "\n REAL ARM: load test, fastest joint {:.0f} deg/s, {:.0f} s hold per waypoint\n".format(a.speed, a.hold)
          + " * Hand on the power switch. Space / Esc / q or Ctrl-C = e-stop (the arm HOLDS its pose).\n"
          " * Cutting power makes the arm FALL: support it with the other hand.\n" + "=" * 70)
    if input(f"Type '{CONFIRM}' to continue: ").strip() != CONFIRM:
        drv.close()
        sys.exit("not confirmed; nothing was moved")
    out = Path("runs") / f"test_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    log = open(out / "log.jsonl", "w")
    bus = drv.robot.bus
    est = EStop()
    est.arm()
    dt, t_start = 0.05, time.time()
    summary = []

    def tick(q_cmd, label):
        drv.send_q(q_cmd)
        q = drv.read_q()
        tel = {}
        for reg in TELEMETRY:
            try:
                tel[reg] = {k: int(v) for k, v in bus.sync_read(reg, normalize=False).items()}
            except Exception as e:      # noqa: BLE001
                tel[reg] = str(e)
        err = np.degrees(q[:5] - q_cmd[:5])
        rec = dict(t=round(time.time() - t_start, 3), wp=label, cmd_deg=np.round(np.degrees(q_cmd), 2).tolist(),
                   q_deg=np.round(np.degrees(q), 2).tolist(), err_deg=np.round(err, 2).tolist(), **tel)
        log.write(json.dumps(rec) + "\n")
        return rec, err

    from collections import deque
    temp_hist = {jn: deque(maxlen=5) for jn in JOINTS + ["gripper"]}
    status_run = {jn: 0 for jn in JOINTS + ["gripper"]}
    try:
        bad_since, prev = None, q0.copy()
        for lb, w in zip(labels, waypoints):
            span = np.degrees(np.abs(w[:5] - prev[:5]).max())
            n_move = max(1, int(span / a.speed / dt))
            seq = [prev + (w - prev) * k / n_move for k in range(1, n_move + 1)] + [w] * int(a.hold / dt)
            prev = w
            held = []
            for k, qc in enumerate(seq):
                t0 = time.time()
                est.check()
                rec, err = tick(qc, lb)
                if k >= n_move:
                    held.append(rec)
                # single-sample register glitches happen on this bus (a 34 C servo once read 103 C for one tick):
                # act on a status that repeats 3 ticks in a row and on the median of the last 5 temperatures
                for jn in JOINTS + ["gripper"]:
                    st = rec["Status"].get(jn) if isinstance(rec["Status"], dict) else None
                    status_run[jn] = status_run[jn] + 1 if st else 0
                    if status_run[jn] >= 3:
                        raise RuntimeError(f"servo error status {st} on {jn} for 3 ticks")
                    tp = rec["Present_Temperature"].get(jn) if isinstance(rec["Present_Temperature"], dict) else None
                    if tp is not None:
                        temp_hist[jn].append(tp)
                    if a.max_temp is not None and len(temp_hist[jn]) == 5 and float(np.median(temp_hist[jn])) > a.max_temp:
                        raise RuntimeError(f"{jn} temperature {np.median(temp_hist[jn]):.0f} C (median of 5) > {a.max_temp}")
                worst = int(np.argmax(np.abs(err)))
                if abs(err[worst]) > a.track_tol:
                    bad_since = bad_since or time.time()
                    if time.time() - bad_since > 0.5:
                        raise RuntimeError(f"tracking error {err[worst]:+.1f} deg on {JOINTS[worst]} for 0.5 s at {lb}")
                else:
                    bad_since = None
                time.sleep(max(0.0, dt - (time.time() - t0)))
            g = gravity_torque(tw, np.radians(held[-1]["q_deg"][:5]))
            row = dict(wp=lb, err_end=held[-1]["err_deg"],
                       load_max={jn: max(abs(r["Present_Load"][jn]) for r in held) for jn in JOINTS},
                       current_max={jn: max(r["Present_Current"][jn] for r in held) for jn in JOINTS},
                       temp={jn: held[-1]["Present_Temperature"][jn] for jn in JOINTS},
                       torque_limit={jn: held[-1]["Torque_Limit"][jn] for jn in JOINTS},
                       gravity_Nm=None if g is None else np.round(g, 2).tolist())
            summary.append(row)
            print(f"  {lb:>12s}: err end " + " ".join(f"{s}{e:+.1f}" for s, e in zip(SHORT, row["err_end"]))
                  + f" | load lift/elbow/wflex {row['load_max']['shoulder_lift']}/{row['load_max']['elbow_flex']}/"
                  f"{row['load_max']['wrist_flex']} | elbow current {row['current_max']['elbow_flex']}"
                  f" temp {row['temp']['elbow_flex']} C limit {row['torque_limit']['elbow_flex']}"
                  f" | twin gravity lift/elbow/wflex {row['gravity_Nm'][1:4] if row['gravity_Nm'] else 'n/a'}")
    except Exception as e:      # noqa: BLE001  (SafetyAbort, RuntimeError, ...)
        drv.hold()
        print(f"\nABORTED: {e}  (the arm holds its present pose; torque is still ON)")
    finally:
        est.close()
        log.close()
        (out / "summary.json").write_text(json.dumps(summary, indent=1))
        print(f"log: {out}/log.jsonl, summary: {out}/summary.json")
        try:
            if input("Release torque? SUPPORT THE ARM first. [y/N] ").strip().lower().startswith("y"):
                drv.torque_off()
        finally:
            drv.close()


if __name__ == "__main__":
    main()
