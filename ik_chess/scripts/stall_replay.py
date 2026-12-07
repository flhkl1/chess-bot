"""#538 offline replay of the real long arm's stall aborts (and every other plan of the same runs) from the runner logs.

For every plan in the given run folders (events.jsonl + joints.jsonl), on the long-arm twin with the 42 mm rig board:
  measured  the replayer's own stall metric recomputed from the logged cmd / meas (replay.py: 1 s high-passed deviation at the TCP and every distal geom, mm)
  model     the same metric predicted from the logged COMMAND alone with the fitted servo model (servo_model.FIT_LONG_538)
  capped    the replay scale timing.stall_scale chooses (predicted peak under stall_margin x 40 mm), the re-timed predicted peak, and the time the plan takes then

The command stream of a plan is resampled to 60 Hz from the log (the rig sends at control_hz 60). A plan that aborted only has the rows up to the abort: its re-timing is judged on that prefix.
Run (heavy: MuJoCo twin, put it through dibs):  python scripts/stall_replay.py --board-pre B1.json --board-post B2.json --post-from 20261207 RUN_DIR...   (from ik_chess/)
Rig data: ~/.cache/claude-scratch/main/rig_20261206/<run>, .../rig42_save/rig_20261207/runs/<run>; board models .../rig_20261207/board_model_long.{pre_ruler,ruler}.json"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np  # noqa: E402

from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.servo_model import stall_servo_params  # noqa: E402
from real.session import DRY, Session  # noqa: E402
from real.timing import predicted_stall_peak, stall_scale  # noqa: E402

HZ = 60.0
RIG = dict(arm="long", stall_guard_mm=40.0, pace_mm=0.0, cross_track_mm=0.0, joint_speed_dps=(60.0, 50.0, 50.0, 60.0, 50.0), max_speed_rad_s=1.6, workspace_xy_m=(-0.4, 0.4, -0.03, 0.7), workspace_z_m=(0.002, 0.45), shoulder_lift_max_deg=75.0, joint_margin_deg=0.5, planner_margin_deg=2.5)     # Jack's calib/ik_real_long.json, the settings that matter here


def load_plans(run):
    """-> [dict(name, t, cmd (n, 6), meas (n, 6), aborted)] of one run folder."""
    run = Path(run)
    J = [json.loads(ln) for ln in open(run / "joints.jsonl")]
    E = [json.loads(ln) for ln in open(run / "events.jsonl")]
    t = np.array([j["t"] for j in J])
    cmd = np.array([j["cmd"] for j in J])
    meas = np.array([j["meas"] for j in J])
    pe = [e for e in E if e["event"] == "plan"]
    aborted = any(e["event"] == "abort" for e in E)
    out = []
    for k, e in enumerate(pe):
        t1 = pe[k + 1]["t"] if k + 1 < len(pe) else t[-1] + 1
        s = (t >= e["t"] - 1e-3) & (t < t1)
        if s.sum() >= 5:
            out.append(dict(run=run.name, name=e["name"], t=t[s] - t[s][0], cmd=cmd[s], meas=meas[s], aborted=aborted and k + 1 == len(pe)))
    return out


def moving_part(p, pad=0.15):
    """Rows up to `pad` s after the command stopped changing (the hold at the end of a plan is not part of the speed question)."""
    d = np.abs(np.diff(p["cmd"][:, :5], axis=0)).max(1)
    idx = np.flatnonzero(d > 1e-6)
    return len(p["t"]) if not len(idx) else min(len(p["t"]), int(np.searchsorted(p["t"], p["t"][idx[-1] + 1] + pad)) + 1)


def resample(p, n):
    tt = np.arange(0.0, p["t"][n - 1], 1.0 / HZ)
    return np.stack([np.interp(tt, p["t"][:n], p["cmd"][:n, j]) for j in range(6)], 1)


def measured_peak(tw, p, n):
    t, c, m = p["t"][:n], p["cmd"][:n, :5], p["meas"][:n, :5]
    ref = c - (c[0] - m[0])
    e = m - ref
    ema = e[0].copy()
    pk = 0.0
    for i in range(n):
        if i:
            ema = ema + (1 - math.exp(-(t[i] - t[i - 1]) / 1.0)) * (e[i] - ema)
        pk = max(pk, 1000.0 * float(np.linalg.norm(tw.points_of(ref[i] + (e[i] - ema)) - tw.points_of(ref[i]), axis=1).max()))
    return pk


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--board-pre", required=True)
    ap.add_argument("--board-post", required=True)
    ap.add_argument("--post-from", default="20261207", help="runs whose folder name starts with this or later use --board-post")
    ap.add_argument("--margin", type=float, default=None)
    a = ap.parse_args()
    twins = {}
    for tag, path in (("pre", a.board_pre), ("post", a.board_post)):
        cfg = Config(**RIG)
        if a.margin is not None:
            cfg.stall_margin = a.margin
        twins[tag] = (cfg, Session(cfg, load_model(path), DRY, out=lambda *x, **k: None).twin)
    print(f"{'run':16s} {'plan':14s} {'T s':>5s} {'meas mm':>8s} {'model':>6s} {'scale':>6s} {'capped':>7s} {'T new':>6s}  {'x':>5s}")
    rows = []
    for r in a.runs:
        cfg, tw = twins["post" if Path(r).name >= a.post_from else "pre"]
        servo = stall_servo_params(cfg.arm)
        for p in load_plans(r):
            n = moving_part(p)
            if n < 8 or float(np.degrees(np.abs(np.diff(p["cmd"][:n, :5], axis=0)).sum(0)).max()) < 3.0:
                continue
            traj = resample(p, n)
            T = len(traj) / HZ
            f, info = stall_scale(traj, 1.0 / HZ, tw, servo, stall_mm=cfg.stall_guard_mm, margin=cfg.stall_margin)
            mk = measured_peak(tw, p, n)
            rows.append(dict(run=p["run"], name=p["name"], T=T, meas=mk, model=info["peak_1"], f=f, capped=info["peak"], T_new=T / f, aborted=p["aborted"]))
            print(f"{p['run']:16s} {p['name'][:14]:14s} {T:5.2f} {mk:8.1f} {info['peak_1']:6.1f} {f:6.2f} {info['peak']:7.1f} {T / f:6.2f}  {'ABORT' if p['aborted'] else ''}", flush=True)
    err = np.array([r["model"] - r["meas"] for r in rows])
    print(f"\nmodel vs measured peak over {len(rows)} plans: rms {np.sqrt((err ** 2).mean()):.2f} mm, bias {err.mean():+.2f}, max |err| {np.abs(err).max():.2f}")
    hov = [r for r in rows if r["name"].startswith("hover")]
    for lab, rs in (("hover plans", hov), ("all plans", rows)):
        slow = [r for r in rs if r["f"] < 1.0]
        print(f"{lab}: {len(rs)} plans, {len(slow)} slowed; total time {sum(r['T'] for r in rs):.1f} s -> {sum(r['T_new'] for r in rs):.1f} s (x{sum(r['T_new'] for r in rs) / sum(r['T'] for r in rs):.3f}); slowed plans only: "
              f"{sum(r['T'] for r in slow):.1f} -> {sum(r['T_new'] for r in slow):.1f} s; worst plan x{max([r['T_new'] / r['T'] for r in rs]):.2f}")
    json.dump(rows, open(Path(os.environ.get("STALL_REPLAY_OUT", "stall_replay.json")), "w"), indent=1)


if __name__ == "__main__":
    main()
