"""Arm occlusion of the platform cameras on layout_10ft_D.json (#593, geom10). Kinematic poses of the long arm (ext:140,150 as every rail script), the platform bodies attached
(Layout.carriage_boxes), rays from the row's two cameras (option C's positions, models UNKNOWN) to every playing square (board top) and every piece-top point (+37 mm).

For each board, at its station, the arm is put in the working poses: the grasp pose over each of the 64 squares (0.65 x king height, the reach scans' king grasp, tilt <= 15 deg) and the carry hover
pose (board top + 120 mm) over each. A ray is BLOCKED when the first thing it hits before the target is the arm or a carriage body (body name r0_*; the board, pieces and tables are ignored).

    python occlusion_10ft_D.py LAYOUT.json OUT.jsonl --boards 0,1 [--squares a1,h8]     one JSON line per board; --boards uses the file's order (row 1 boards 0..3, row 2 boards 4..7)
Output per board: rev, n_poses, squares/piece tops seen by BOTH cameras and by at least ONE, mean and minimum over poses, squares never seen by both in any pose ("always_blocked"),
squares hidden by the pose that works on them ("self_blocked"), and the squares whose IK failed (no pose). Camera pinhole only (no field of view limits here: see check_layout_10ft_D_cameras.py)."""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import mujoco  # noqa: E402
import rail_bwood  # noqa: E402
import simul_layout_10ft as sl  # noqa: E402
from ik_chess import scene  # noqa: E402
from ik_chess.arm import Kin  # noqa: E402
from ik_chess.reach import SEEDS  # noqa: E402

SQS = [f + r for f in "abcdefgh" for r in "12345678"]
PIECE_TOP_MM = 37.0


def solve_pose(kin, L, xy, z):
    for t in (0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0):
        for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
            for sd in SEEDS:
                q, e, te, he = kin.solve([xy[0], xy[1], z], yaw, t, sd, iters=60)
                if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                    return q
    return None


def blocked(model, data, cam, target, arm_bodies, head_geom=-2):
    v = np.asarray(target, float) - cam
    dist = float(np.linalg.norm(v))
    v /= dist
    t0 = (cam[2] - 0.6755) / -v[2] if v[2] < 0 and cam[2] > 0.6755 else 0.0       # the cameras sit inside the camera head box (z 697..703): start just below the camera bodies (z 676..697 in rev 11) and the head plate, then dist counts from there
    cam = cam + v * t0
    dist -= t0
    gid = np.zeros(1, dtype=np.int32)
    d = mujoco.mj_ray(model, data, cam, v, None, 1, -1, gid)
    if d < 0 or d > dist - 0.002:
        return False
    return int(model.geom_bodyid[gid[0]]) in arm_bodies


def run_board(J, bi, squares):
    Jb = sl.compat_bwood(J)
    L, bd = rail_bwood.build(Jb, bi)
    L = L.with_(carriage_boxes=sl.carriage_boxes(J), extra_statics=L.extra_statics + sl.static_boxes(J))
    model, meta = scene.build(L, with_pieces=False, arm="ext:140,150")
    kin = Kin(model, meta, 0)
    board = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))[bi]
    sx = board["centre_x"] * 0.001
    station = board["station_pan_x"] * 0.001
    kin.set_rail(station - sx)
    d = kin.d
    mujoco.mj_forward(model, d)
    arm_bodies = {i for i in range(model.nbody) if (model.body(i).name or "").startswith("r0_")}
    head_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "r0_cb3")      # carriage_boxes order: plank, cradle, mast, head, pi, towers
    off = J["world_y_offset_mm"]
    cams = []
    for c in J["cameras"]:
        if c["row"] != board["row"]:
            continue
        x = station - J["platform"]["pan_axis_offset"] * 0.001 + c["platform_x"] * 0.001
        cams.append(np.array([x, (c["platform_y"] + off) * 0.001, c["z_above_table"] * 0.001]))
    top = L.board_top
    centres = {s: np.asarray(L.square_xy(s), float) for s in SQS}
    king = L.piece_height("king")
    poses = []
    no_ik = []
    for s in squares:
        for tag, z in (("grasp", top + 0.65 * king), ("hover", top + 0.12)):
            q = solve_pose(kin, L, centres[s], z)
            if q is None:
                if tag == "grasp":
                    no_ik.append(s)
                continue
            poses.append((s, tag, q))
    both_sq, any_sq, both_pt, any_pt = [], [], [], []
    seen_both = {s: 0 for s in SQS}
    seen_both_pt = {s: 0 for s in SQS}
    self_blocked = []
    for s, tag, q in poses:
        kin.fk(q)                                          # sets the arm's qpos and kinematics on kin.d
        db = kin.d
        nb = na = pb = pa = 0
        for t in SQS:
            c = centres[t]
            sq_pt = np.array([c[0], c[1], top + 0.0005])
            tp_pt = np.array([c[0], c[1], top + PIECE_TOP_MM * 0.001])
            b_sq = [blocked(model, db, cm, sq_pt, arm_bodies, head_geom) for cm in cams]
            b_tp = [blocked(model, db, cm, tp_pt, arm_bodies, head_geom) for cm in cams]
            nb += (not any(b_sq)); na += (not all(b_sq)); pb += (not any(b_tp)); pa += (not all(b_tp))
            if not any(b_sq):
                seen_both[t] += 1
            if not any(b_tp):
                seen_both_pt[t] += 1
            if t == s and tag == "grasp" and any(b_sq):
                self_blocked.append(s)
        both_sq.append(nb / 64.0); any_sq.append(na / 64.0); both_pt.append(pb / 64.0); any_pt.append(pa / 64.0)
    f = lambda a: dict(mean=round(float(np.mean(a)), 3), min=round(float(np.min(a)), 3)) if a else None
    return {"rev": J["rev"], "board": board["id"], "station_pan_x": board["station_pan_x"], "n_poses": len(poses), "poses_per_square": ["grasp", "hover"],
            "squares_seen_by_both_cameras": f(both_sq), "squares_seen_by_one_camera": f(any_sq), "piece_tops_seen_by_both": f(both_pt), "piece_tops_seen_by_one": f(any_pt),
            "always_blocked_for_both_squares": sorted(s for s in squares if seen_both[s] == 0), "always_blocked_for_both_piece_tops": sorted(s for s in squares if seen_both_pt[s] == 0),
            "self_blocked_at_own_grasp": sorted(set(self_blocked)), "no_ik_at_station": sorted(set(no_ik))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout"); ap.add_argument("out"); ap.add_argument("--boards", default="0,1,2,3,4,5,6,7"); ap.add_argument("--squares", default=None)
    a = ap.parse_args()
    J = sl.load(a.layout)
    squares = a.squares.split(",") if a.squares else SQS
    for bi in [int(b) for b in a.boards.split(",")]:
        t0 = time.time()
        rec = run_board(J, bi, squares)
        rec["wall_s"] = round(time.time() - t0)
        print(json.dumps(rec), flush=True)
        with open(a.out, "a") as fh:
            fh.write(json.dumps(rec) + "\n")


if __name__ == "__main__":
    main()
