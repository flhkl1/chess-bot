"""Check a recorded grasp dataset (pilot or act_grasp_v1) against docs/act_teleop/PROTOCOL.md, and compare the demo
start poses with where IK hovers.

  python src/policy/act_grasp/check_dataset.py local/act_grasp_pilot --no-schedule      # the 5-episode pilot
  python src/policy/act_grasp/check_dataset.py local/act_grasp_v1                       # per-episode flags + start poses
  python src/policy/act_grasp/check_dataset.py local/act_grasp_v1 --ik-hover ik_hover.csv   # PROTOCOL.md section 2 check

Reads the dataset's parquet files directly (no video decoding), from $HF_LEROBOT_HOME/<repo id> unless --root is given.
Per episode it reports the length, whether the arm was still at the end, how far the gripper closed, and flags anything
that breaks the protocol. Videos are not checked here: open one episode with
  lerobot-dataset-viz --repo-id local/act_grasp_pilot --episode-index 0

--ik-hover CSV: one row per square with the follower's joint readings at the IK hover, in the SAME units as
observation.state (LeRobot follower degrees, gripper 0..100), columns: square,shoulder_pan.pos,shoulder_lift.pos,...
"""

import argparse
import csv
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import schedule as S  # noqa: E402

STILL_S, STILL_DEG = 0.7, 1.5        # the protocol's ~1 s hold: every arm joint within 1.5 deg over the last 0.7 s
MIN_S, CAP_S = 3.0, 20.0              # shorter than 3 s is suspicious; at the 20 s cap means Right was never pressed
MIN_CLOSE = 5.0                       # gripper must close at least this much (0..100 units) from its widest (pawn ~9)
START_GRIP_TOL = 15.0                 # start gripper width must match the dataset's usual width within this
START_POSE_TOL = 15.0                 # deg from the median start pose of the same square
SHORT = {"shoulder_pan.pos": "pan", "shoulder_lift.pos": "lift", "elbow_flex.pos": "elbow", "wrist_flex.pos": "wflex",
         "wrist_roll.pos": "roll", "gripper.pos": "grip"}


def joint_names(info, key="observation.state"):
    names = info["features"][key]["names"]
    if isinstance(names, dict):  # older layouts: {"motors": [...]}
        names = next(iter(names.values()))
    return list(names)


def gripper_index(names):
    return next(i for i, n in enumerate(names) if "gripper" in n)


def analyse_episode(state, fps, names, still_s=STILL_S, still_deg=STILL_DEG):
    """state: (T, J) observation.state for one episode. -> dict of numbers (no flags)."""
    state = np.asarray(state, float)
    g = gripper_index(names)
    arm = [i for i in range(len(names)) if i != g]
    n_still = max(2, int(round(still_s * fps)))
    tail = state[-n_still:, arm]
    grip = state[:, g]
    i_open = int(np.argmax(np.abs(grip - grip[-1])))   # the jaw's widest during the grasp (demos start closed)
    return {
        "frames": len(state),
        "seconds": len(state) / fps,
        "start": state[0].tolist(),
        "end": state[-1].tolist(),
        "grip_start": float(state[0, g]),
        "grip_open": float(grip[i_open]),
        "grip_end": float(state[-1, g]),
        "grip_delta": float(state[-1, g] - grip[i_open]),
        "end_motion_deg": float((tail.max(0) - tail.min(0)).max()),
        "still_end": bool((tail.max(0) - tail.min(0)).max() <= still_deg),
    }


def flag_episodes(results, cap_s=CAP_S):
    """results: list of analyse_episode dicts (with 'square' if known). Adds a 'flags' list to each."""
    grip0 = float(np.median([r["grip_start"] for r in results]))
    by_sq = {}
    for r in results:
        by_sq.setdefault(r.get("square"), []).append(np.asarray(r["start"]))
    med_sq = {k: np.median(np.stack(v), 0) for k, v in by_sq.items()}
    for r in results:
        f = []
        if r["seconds"] < MIN_S:
            f.append(f"short ({r['seconds']:.1f} s)")
        if r["seconds"] >= cap_s - 0.5:
            f.append("hit the time cap (Enter never pressed?)")
        if not r["still_end"]:
            f.append(f"not still at the end (moved {r['end_motion_deg']:.1f} deg in the last {STILL_S} s)")
        if abs(r["grip_delta"]) < MIN_CLOSE:
            f.append(f"gripper barely moved ({r['grip_delta']:+.1f})")
        if abs(r["grip_start"] - grip0) > START_GRIP_TOL:
            f.append(f"start gripper {r['grip_start']:.0f} vs usual {grip0:.0f}")
        if len(by_sq[r.get("square")]) >= 3:
            dev = np.abs(np.asarray(r["start"]) - med_sq[r.get("square")])
            if dev.max() > START_POSE_TOL:
                f.append(f"start pose {dev.max():.0f} deg from this square's usual start")
        r["flags"] = f
    return results


def start_pose_stats(results, names):
    """{square: (mean (J,), std (J,), n)} of the first frame."""
    out = {}
    for sq in sorted({r.get("square") for r in results}, key=str):
        s = np.stack([r["start"] for r in results if r.get("square") == sq])
        out[sq] = (s.mean(0), s.std(0), len(s))
    return out


def compare_ik(stats, ik_rows, names, min_tol=5.0):
    """ik_rows: {square: (J,) IK hover readings}. -> [(square, joint, ik, demo mean, demo std, ok)].
    ok = the IK hover sits within max(2 std, min_tol deg) of the demo starts on that square."""
    out = []
    for sq, ik in ik_rows.items():
        if sq not in stats:
            out.append((sq, None, None, None, None, False))
            continue
        mean, std, _ = stats[sq]
        for j, name in enumerate(names):
            tol = max(2 * std[j], min_tol)
            out.append((sq, name, float(ik[j]), float(mean[j]), float(std[j]), abs(ik[j] - mean[j]) <= tol))
    return out


def load_dataset(root):
    import pandas as pd

    root = Path(root)
    info = json.loads((root / "meta" / "info.json").read_text())
    files = sorted((root / "data").rglob("*.parquet"))
    if not files:
        raise SystemExit(f"no parquet files under {root / 'data'}")
    df = pd.concat([pd.read_parquet(f, columns=["episode_index", "frame_index", "observation.state"]) for f in files])
    df = df.sort_values(["episode_index", "frame_index"])
    eps = {int(e): np.stack(g["observation.state"].to_numpy()) for e, g in df.groupby("episode_index")}
    return info, eps


def read_ik_csv(path, names):
    rows = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows[r["square"]] = np.array([float(r[n]) for n in names])
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("repo_id")
    ap.add_argument("--root", help="dataset folder (default: $HF_LEROBOT_HOME/<repo_id>)")
    ap.add_argument("--no-schedule", action="store_true", help="pilot or other data not recorded from the CSV")
    ap.add_argument("--ik-hover", help="CSV of IK hover joint readings per square (see the docstring)")
    ap.add_argument("--cap-s", type=float, default=CAP_S, help="the --dataset.episode_time_s used")
    ap.add_argument("--out", help="write per-episode results + start-pose stats here (JSON)")
    a = ap.parse_args(argv)

    root = Path(a.root) if a.root else Path(os.environ.get("HF_LEROBOT_HOME", "data/lerobot")) / a.repo_id
    info, eps = load_dataset(root)
    fps = float(info["fps"])
    names = joint_names(info)
    labels = S.recorded(root / "meta" / "episode_labels.csv")     # recorded order may not be CSV order
    by_csv = {r["episode"]: r for r in S.load()}
    rows = None if a.no_schedule else ({i: by_csv[e] for e, i in labels.items()} if labels
                                       else {S.dataset_index(r): r for r in by_csv.values()})
    print(f"{root}: {len(eps)} episodes at {fps:g} fps, state = {names}")
    if rows is not None:
        done = sum(1 for i in eps if i in rows)
        print(f"schedule: {done} episodes match CSV rows 1-{len(eps)}; next to record is CSV episode {len(eps) + 1}")
        if max(eps) + 1 != len(eps):
            print("  WARNING: episode indices are not 0..N-1: the CSV-to-dataset mapping may be off")

    results = []
    for i, st in sorted(eps.items()):
        r = analyse_episode(st, fps, names)
        r["episode"] = i
        if rows is not None and i in rows:
            r.update({k: rows[i][k] for k in ("piece", "color", "square", "offset_5mm", "neighbors")})
        results.append(r)
    flag_episodes(results, a.cap_s)

    g = gripper_index(names)
    g0 = np.median([r["grip_open"] for r in results])
    g1 = np.median([r["grip_end"] for r in results])
    print(f"gripper: median widest {g0:.1f}, median end {g1:.1f} -> closing makes the reading go "
          f"{'DOWN' if g1 < g0 else 'UP'} (grasp_rollout.py --closed-is {'low' if g1 < g0 else 'high'})")
    print(f"length: median {np.median([r['seconds'] for r in results]):.1f} s")

    bad = [r for r in results if r["flags"]]
    print(f"\n{len(bad)} of {len(results)} episodes flagged")
    for r in bad:
        what = f"{r.get('color', '')} {r.get('piece', '')} {r.get('square', '')}".strip()
        print(f"  episode {r['episode']:3d} {what}: " + "; ".join(r["flags"]))

    stats = start_pose_stats(results, names)
    print("\nstart pose per square (mean +- std, deg; gripper 0..100):")
    for sq, (m, s, n) in stats.items():
        print(f"  {sq!s:>4} n={n:3d}  " + "  ".join(f"{SHORT.get(nm, nm)} {mv:6.1f}+-{sv:4.1f}"
                                                  for nm, mv, sv in zip(names, m, s, strict=True)))
    if a.ik_hover:
        print("\nIK hover vs demo starts (PROTOCOL.md section 2):")
        misses = 0
        for sq, name, ik, mean, std, ok in compare_ik(stats, read_ik_csv(a.ik_hover, names), names):
            if name is None:
                print(f"  {sq}: no demos on this square")
                continue
            if name.startswith(names[g].split(".")[0]):
                continue  # gripper width at the hover is set by the policy's first actions, not IK
            if not ok:
                misses += 1
                print(f"  {sq} {name}: IK {ik:.1f} vs demos {mean:.1f}+-{std:.1f}  OUTSIDE")
        print("  all IK hovers sit inside the demo start spread" if not misses else
              f"  {misses} joint(s) outside: redo a few demos from the IK pose, or change H (PROTOCOL.md section 2)")
    if a.out:
        Path(a.out).write_text(json.dumps({"episodes": results, "start_pose": {
            str(k): {"mean": m.tolist(), "std": s.tolist(), "n": n} for k, (m, s, n) in stats.items()}}, indent=1))
        print(f"\nwrote {a.out}")


if __name__ == "__main__":
    main()
