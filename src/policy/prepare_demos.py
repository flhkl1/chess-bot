"""Get demos recorded with src/policy/record_demos.py ready for Kripner's trainer (chess.train.finetune_real).

  python src/policy/prepare_demos.py local/my_king_moves [--follower-id follower]

1. Joints: lerobot-record writes them in YOUR arm's calibration; the checkpoint speaks Kripner's. Both
   columns (observation.state, action) are converted once with JointBridge (marked in meta/chess_bot.json).
2. meta/stats.json for those two columns is recomputed (the trainer normalizes with it).
3. Stage marks (approach, pick, transport, place, home): Kripner's simulator finds them from where the
   piece is (chess/sim/truth.subtask_bounds); a real recording has no piece tracking, so the same rules
   run on the fingertip (forward kinematics) and the gripper command. Episodes where they do not apply
   get no marks and the trainer skips them.
4. Grades (from record_demos) -> meta/outcomes.json, the move of each episode -> meta/moves.json.
"""

import argparse
import glob
import json
import os
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src" / "robot"), os.environ.get("VLA_CHESS", str(ROOT / "third_party" / "vla-chess"))]

OVER_M, APPROACH_R, DESCEND_M, LATERAL_M, RETURN_M = 0.040, 0.090, 0.005, 0.010, 0.020  # his truth.py
TASK = re.compile(r"Move the king from ([a-h][1-8]) to ([a-h][1-8])")
STAGES = ("approach", "pick", "transport", "place", "home")


def _signals(state_wire, action_wire):
    """FK and gripper events of one episode -> dict, or None if there is no clean grip and release."""
    from arm import mapping as J
    from arm import so101_kin as K
    from chess import task as T

    s, g = np.asarray(state_wire, float), np.asarray(action_wire, float)[:, 5]
    n = len(s)
    deg = np.c_[s[:, :5], J.grip_0_100_to_deg(s[:, 5])]
    q_urdf = J.urdf_from_deg(deg)[0]
    tcp, approach = (np.stack(v) for v in zip(*[K.tcp(q)[:2] for q in q_urdf], strict=True))
    # a held piece's base: grasp_z below the TCP along the approach axis (5.5 mm mean error on
    # Kripner's simulated demos, where the true king position is recorded)
    held_base = tcp + T.grasp_z("king") * approach
    ready_g = float(g[0])
    open_thr, close_thr = ready_g + 5.0, ready_g + 1.0
    frames = np.arange(n)
    opened = np.flatnonzero(g > open_thr)
    if not len(opened):
        return None
    closed = np.flatnonzero((frames > opened[0]) & (g < close_thr))
    if not len(closed):
        return None
    first_grip = int(closed[0])
    reopened = np.flatnonzero((frames > first_grip) & (g > open_thr))
    if not len(reopened):
        return None
    rel = int(reopened[0]) - 1                       # last frame the jaw was shut on the piece
    return {"n": n, "tcp": tcp, "held_base": held_base, "first_grip": first_grip, "rel": rel}


def fit_board_pose(episodes):
    """Where the board is in the arm's FK frame, from the demos themselves: the piece is on the source square
    when the jaw closes and on the target square when it opens. A least-squares rigid fit (x, y, yaw) of
    those points to the squares absorbs the arm's kinematic error, like Kripner's touch calibration of the
    real board (his 5.6 deg yaw). episodes: [(state_wire, action_wire, src, dst)] -> (x, y, yaw_deg) or None."""
    from chess import task as T

    world, local = [], []
    for st, ac, src, dst in episodes:
        sig = _signals(st, ac)
        if sig is None:
            continue
        for frame, sq in ((sig["first_grip"], src), (sig["rel"], dst)):
            world.append(sig["held_base"][frame, :2])
            local.append(np.asarray(T.cell_center(*T.cell_from_name(sq))) - np.asarray(T.BOARD_CENTER))
    if len(world) < 6:
        return None
    w, b = np.asarray(world), np.asarray(local)
    keep = np.ones(len(w), bool)
    for _ in range(3):                               # fit, drop points > 2.5x the median residual, refit
        mw, mb = w[keep].mean(0), b[keep].mean(0)
        u, _, vt = np.linalg.svd((b[keep] - mb).T @ (w[keep] - mw))
        r = (u @ vt).T
        if np.linalg.det(r) < 0:
            r = (u @ np.diag([1, -1]) @ vt).T
        c = mw - r @ mb                              # board centre (local origin) in the world
        res = np.linalg.norm(w - (b @ r.T + c), axis=1)
        keep = res <= max(2.5 * np.median(res), 0.005)
    return float(c[0]), float(c[1]), float(np.degrees(np.arctan2(r[1, 0], r[0, 0])))


def auto_marks(state_wire, action_wire, src, dst, board_pose=None):
    """Start frame of each stage, or None if the episode does not decompose cleanly.

    state_wire/action_wire: (N, 6) in Kripner's units (5 arm degrees + gripper 0..100).
    board_pose: (x, y, yaw_deg) in the FK frame; fit it with fit_board_pose for real recordings."""
    from chess import task as T
    from chess.sim import scene
    from chess.sim.truth import _final_run_start, _first

    sig = _signals(state_wire, action_wire)
    if sig is None:
        return None
    n, tcp, held_base, first_grip, rel = (sig[k] for k in ("n", "tcp", "held_base", "first_grip", "rel"))
    z = tcp[:, 2]
    frames = np.arange(n)
    bp = board_pose or scene.board_pose_xy_yaw()
    c_src = np.asarray(scene.cell_world(T.cell_from_name(src), bp))
    c_dst = np.asarray(scene.cell_world(T.cell_from_name(dst), bp))
    holding = (frames >= first_grip) & (frames <= rel)
    # Kripner's going_for_piece: TCP over the piece's axis AND within reach of its grasp point (3D)
    grip_pt = np.array([c_src[0], c_src[1], T.BOARD_TOP + T.grasp_z("king")])
    going = (np.linalg.norm(tcp[:, :2] - c_src, axis=1) < OVER_M) & \
            (np.linalg.norm(tcp - grip_pt, axis=1) < APPROACH_R)
    # Kripner's OverTarget: the piece's centre inside the square, left once its base clears it
    r_base = float(T.piece_info()["king"]["base_radius"])
    yaw = np.radians(bp[2])
    to_board = np.array([[np.cos(yaw), np.sin(yaw)], [-np.sin(yaw), np.cos(yaw)]])   # world -> board axes
    over_dst, on = np.zeros(n, bool), False
    for i in range(n):
        d = np.abs(to_board @ (held_base[i, :2] - c_dst)).max()
        on = d < T.CELL / 2 if not on else d < T.CELL / 2 + r_base
        over_dst[i] = on
    pick_arr = _final_run_start(going | holding, first_grip)
    place_arr = _final_run_start(over_dst, rel, lo=first_grip)
    if pick_arr is None or place_arr is None:
        return None
    pick = _first(pick_arr, first_grip + 1, z <= z[pick_arr] - DESCEND_M)
    moved = np.linalg.norm(tcp[:, :2] - tcp[first_grip, :2], axis=1) >= LATERAL_M
    transport = _first(first_grip, place_arr, holding & moved)
    place = _first(place_arr, rel + 1, z <= z[place_arr] - DESCEND_M)
    home = _first(rel + 1, n, z >= z[place_arr] - RETURN_M)
    b = {"approach": 0, "pick": pick, "transport": transport, "place": place, "home": home}
    fr = [b[k] for k in STAGES]
    if None in fr or any(y <= x for x, y in zip(fr, fr[1:], strict=False)):
        return None
    return b


def _shards(root):
    return sorted(glob.glob(str(root / "data" / "**" / "*.parquet"), recursive=True))


def _stack(t, col):
    return np.stack(t.column(col).to_numpy(zero_copy_only=False)).astype(np.float64)


def convert_joints(root, bridge):
    """observation.state and action: your calibration -> Kripner's, once."""
    import pyarrow as pa
    import pyarrow.parquet as pq
    from lerobot.datasets.io_utils import write_table_one_row_group_per_episode

    flag = root / "meta" / "chess_bot.json"
    done = json.loads(flag.read_text()) if flag.exists() else {}
    if done.get("joints") == "kripner":
        print("joints already in Kripner's units")
        return
    for shard in _shards(root):
        t = pq.read_table(shard)
        for col in ("observation.state", "action"):
            x = _stack(t, col)
            y = np.stack([bridge.to_kripner(r) for r in x]).astype(np.float32)
            t = t.set_column(t.column_names.index(col), col, pa.array(list(y), type=t.schema.field(col).type))
        tmp = Path(shard).with_suffix(".parquet.tmp")
        write_table_one_row_group_per_episode(t, tmp)
        tmp.replace(shard)
    flag.write_text(json.dumps({**done, "joints": "kripner"}, indent=1))
    print(f"converted joints in {len(_shards(root))} file(s) to Kripner's units")


def recompute_stats(root):
    import pyarrow.parquet as pq

    p = root / "meta" / "stats.json"
    stats = json.loads(p.read_text())
    for col in ("observation.state", "action"):
        x = np.concatenate([_stack(pq.read_table(s), col) for s in _shards(root)])
        stats[col] = {"min": x.min(0).tolist(), "max": x.max(0).tolist(), "mean": x.mean(0).tolist(),
                      "std": x.std(0).tolist(), "count": [int(len(x))],
                      **{f"q{q:02d}": np.quantile(x, q / 100, axis=0).tolist() for q in (1, 10, 50, 90, 99)}}
    p.write_text(json.dumps(stats, indent=1))


def episode_tasks(root):
    import pyarrow.parquet as pq

    tasks = pq.read_table(root / "meta" / "tasks.parquet").to_pandas()
    by_index = {int(r.task_index): task for task, r in tasks.iterrows()}
    out = {}
    for shard in _shards(root):
        t = pq.read_table(shard, columns=["episode_index", "task_index"])
        for e, ti in zip(t.column("episode_index").to_numpy(), t.column("task_index").to_numpy(), strict=True):
            out.setdefault(int(e), by_index[int(ti)])
    return out


def mark_all(root, fps, board_pose=None):
    import pyarrow.parquet as pq
    from chess import task as T
    from chess.real import segments

    info = json.loads((root / "meta" / "info.json").read_text())
    if "language_persistent" not in info["features"]:
        info["features"]["language_persistent"] = {"dtype": "language", "shape": [1], "names": None}
        (root / "meta" / "info.json").write_text(json.dumps(info, indent=4))
    tasks = episode_tasks(root)
    episodes = {}
    for shard in _shards(root):
        t = pq.read_table(shard, columns=["episode_index", "observation.state", "action"])
        eps = t.column("episode_index").to_numpy()
        st, ac = _stack(t, "observation.state"), _stack(t, "action")
        for e in np.unique(eps):
            m = TASK.fullmatch(tasks[int(e)])
            episodes[int(e)] = (st[eps == e], ac[eps == e], *m.groups()) if m else None
    board = fit_board_pose([v for v in episodes.values() if v is not None]) if board_pose is None else board_pose
    if board is not None:
        print(f"board pose fitted from the demos: x {board[0] * 1000:.1f} mm, y {board[1] * 1000:.1f} mm, "
              f"yaw {board[2]:.2f} deg (nominal 0, 238, 0)")
    marked, skipped = [], []
    for e, ep in sorted(episodes.items()):
        b = auto_marks(*ep, board) if ep is not None else None
        if b is None:
            skipped.append(e)
            continue
        src, dst = ep[2], ep[3]
        rows = [segments.row(k, T.cell_from_name(src), T.cell_from_name(dst), b[k] / fps) for k in STAGES]
        segments.journal_append(root, e, rows)
        marked.append(e)
    done, left = segments.flush(root)
    print(f"stage marks: {len(marked)} episodes marked, {len(skipped)} without marks {skipped or ''}")
    return tasks


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", help="e.g. local/my_king_moves (under $HF_LEROBOT_HOME)")
    ap.add_argument("--follower-id", default="follower")
    ap.add_argument("--already-kripner", action="store_true",
                    help="the joints are already in Kripner's units (e.g. a simulated dataset)")
    a = ap.parse_args()

    from chess.real import movelog, outcomes
    from joint_bridge import JointBridge
    from lerobot.utils.constants import HF_LEROBOT_HOME
    from robots import VLA, lerobot_calibration_file

    root = Path(HF_LEROBOT_HOME) / a.dataset
    fps = float(json.loads((root / "meta" / "info.json").read_text())["fps"])
    if not a.already_kripner:
        bridge = JointBridge.from_files(lerobot_calibration_file(a.follower_id), VLA / "arm" / "so101_follower_calib.json",
                                        ROOT / "calib" / "joint_residual_deg.json"
                                        if (ROOT / "calib" / "joint_residual_deg.json").exists() else None)
        convert_joints(root, bridge)
    recompute_stats(root)
    tasks = mark_all(root, fps)
    grades_path = root / "meta" / "chess_bot_grades.json"
    grades = json.loads(grades_path.read_text()) if grades_path.exists() else {}
    for g in ("good", "mid", "bad", "drop"):
        eps = [int(e) for e, v in grades.items() if v == g]
        if eps:
            outcomes.mark(root, eps, g)
    for e, task in tasks.items():
        m = TASK.fullmatch(task)
        if m:
            movelog.record(root, e, {"task": task, "piece": "king", "source": m.group(1), "target": m.group(2),
                                     "phase": None, "board": None, "board_source": None, "san": None, "ply": None})
    print(f"ready: {root}\nnext: train with it (README, 'Fine-tune on your own demos')")


if __name__ == "__main__":
    main()
