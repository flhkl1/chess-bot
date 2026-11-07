"""Moved-board test in Kripner's MuJoCo twin: does finding the board with the camera fix the arm's aim?

The board is placed at a new pose (shift + yaw). Each king move runs twice with the same scripted
IK expert (a stand-in for pi0.5's reaching):
  FIXED     the planner uses the nominal board pose (where the board was during training)
  DETECTED  the planner uses the pose our detector recovers from the simulated overhead camera
Both are graded by Kripner's ground-truth checker against the TRUE board.

How DETECTED is computed (no ground truth used):
  overhead render -> src/board/detect.py -> 81 grid corners in pixels -> back-project each pixel
  through the (known) overhead camera onto the board-top plane -> rigid fit (x, y, yaw).

Watch it (macOS needs mjpython):
  .venv-sim/bin/mjpython src/sim/moved_board.py --dx 0.03 --dy -0.02 --yaw 12 --moves 3
  markers: red = where FIXED aims, green = where DETECTED aims (source and target squares)
Score it headless over random poses:
  .venv-sim/bin/python src/sim/moved_board.py --trials 30 --out results/sim_moved_board
"""

import argparse
import json
import os
import sys
import tempfile
import time

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
REPO = os.path.join(ROOT, "third_party", "vla-chess")
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(ROOT, "src", "board"))
os.chdir(REPO)

import mujoco  # noqa: E402
from arm import mapping as J  # noqa: E402
from chess import task as T  # noqa: E402
from chess.real import phases  # noqa: E402
from chess.sim import expert as X  # noqa: E402
from chess.sim import scene, truth  # noqa: E402
from detect import detect  # noqa: E402
from geometry import apply_h, h_from_corners, rotate_corner_order  # noqa: E402

FILES = "abcdefgh"
RENDER_W, RENDER_H = 1280, 720
GRID = np.array([[i, j] for j in range(9) for i in range(9)], np.float64)  # detector board coords


# ---------------------------------------------------------------- board poses
def pose_json(x, y, yaw_deg, path):
    """Board pose file in the format both scene.build() and phases.Planner read."""
    r = np.deg2rad(yaw_deg)
    Tm = np.eye(4)
    Tm[:2, :2] = [[np.cos(r), -np.sin(r)], [np.sin(r), np.cos(r)]]
    Tm[:3, 3] = [x, y, T.BOARD_TOP]
    with open(path, "w") as f:
        json.dump(
            {
                "T_base_board": Tm.tolist(),
                "center_m": [x, y, T.BOARD_TOP],
                "yaw_deg": yaw_deg,
                "tilt_deg": 0.0,
            },
            f,
        )
    return path


def detector_to_local(uv):
    """Detector board coords (u along files a->h, v along ranks 1->8, 0..8) -> Kripner's board frame
    (metres from the centre, +X = col+, +Y = row+; col 0 = file h, row 0 = rank 8)."""
    u, v = uv[:, 0], uv[:, 1]
    return np.stack([(4.0 - u) * T.CELL, (4.0 - v) * T.CELL], 1)


# ---------------------------------------------------------------- camera
def render_overhead(model, d, renderer):
    renderer.update_scene(d, camera=scene.OVERHEAD_CAM)
    return cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)


def pixel_to_table(model, d, px, z=T.BOARD_TOP):
    """Back-project pixels through the overhead pinhole camera onto the plane at height z."""
    cid = model.camera(scene.OVERHEAD_CAM).id
    pos, R = d.cam_xpos[cid], d.cam_xmat[cid].reshape(3, 3)  # columns: cam x, y, z(backward)
    f = 0.5 * RENDER_H / np.tan(np.deg2rad(model.cam_fovy[cid]) / 2)
    x = (px[:, 0] + 0.5 - RENDER_W / 2) / f
    y = -(px[:, 1] + 0.5 - RENDER_H / 2) / f
    rays = (R @ np.stack([x, y, -np.ones_like(x)])).T
    t = (z - pos[2]) / rays[:, 2]
    return pos[None, :2] + t[:, None] * rays[:, :2]


def table_to_pixel(model, d, xy, z=T.BOARD_TOP):
    cid = model.camera(scene.OVERHEAD_CAM).id
    pos, R = d.cam_xpos[cid], d.cam_xmat[cid].reshape(3, 3)
    f = 0.5 * RENDER_H / np.tan(np.deg2rad(model.cam_fovy[cid]) / 2)
    p = np.c_[xy, np.full(len(xy), z)] - pos
    c = p @ R  # camera-frame coords
    return np.stack(
        [RENDER_W / 2 + f * c[:, 0] / -c[:, 2] - 0.5, RENDER_H / 2 - f * c[:, 1] / -c[:, 2] - 0.5], 1
    )


def rigid_fit(local, world):
    """world ~ R(yaw) @ local + t (2D Kabsch). Returns x, y, yaw_deg, rms_m."""
    ml, mw = local.mean(0), world.mean(0)
    U, _, Vt = np.linalg.svd((local - ml).T @ (world - mw))
    R = (U @ Vt).T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = (U @ Vt).T
    t = mw - R @ ml
    rms = float(np.sqrt(np.mean(np.sum((local @ R.T + t - world) ** 2, 1))))
    # local origin is the board centre, so t is the centre
    return float(t[0]), float(t[1]), float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))), rms


def find_board(model, d, renderer, nominal_pose):
    """Camera image -> board pose (x, y, yaw) in the arm frame, plus the image and detection."""
    img = render_overhead(model, d, renderer)
    # a1/h8 look alike; use where the board normally is as the reference (as on the robot)
    nx, ny, nyaw = nominal_pose
    ref_local = detector_to_local(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], float))
    r = np.deg2rad(nyaw)
    ref_world = ref_local @ np.array([[np.cos(r), np.sin(r)], [-np.sin(r), np.cos(r)]]) + [nx, ny]
    ref_px = table_to_pixel(model, d, ref_world)
    det = detect(img, ref_corners=ref_px)
    if det["H"] is None:
        return None, img, det
    # The chess pattern can leave the labelling turned by 90 degrees or mirrored (a1 in the wrong corner;
    # the board centre is right either way). A real board is never mirrored and stays within +/-45
    # degrees of where it normally sits: among the 8 labellings keep those that fit a rigid board on the
    # table, then take the one closest to the usual orientation.
    c = np.asarray(det["corners"], np.float64)
    best = None
    for corners in [rotate_corner_order(o, k) for o in (c, c[[0, 3, 2, 1]]) for k in range(4)]:
        H = h_from_corners(corners)
        rms = rigid_fit(detector_to_local(GRID), pixel_to_table(model, d, apply_h(H, GRID)))[3]
        key = (rms > 0.003, float(np.linalg.norm(corners - ref_px)))
        if best is None or key < best[0]:
            best = (key, corners, H)
    det["corners"], det["H"] = best[1], best[2]
    px = apply_h(det["H"], GRID)
    x, y, yaw, rms = rigid_fit(detector_to_local(GRID), pixel_to_table(model, d, px))
    return (x, y, yaw, rms), img, det


def draw_detection(img, det, model, d, true_pose):
    out = img.copy()
    if det["H"] is not None:
        px = apply_h(det["H"], GRID).reshape(9, 9, 2)
        for k in range(9):
            cv2.polylines(out, [px[k].astype(np.int32)], False, (0, 220, 0), 1, cv2.LINE_AA)
            cv2.polylines(out, [px[:, k].astype(np.int32)], False, (0, 220, 0), 1, cv2.LINE_AA)
        a1 = apply_h(det["H"], np.array([[0.5, 0.5]]))[0]
        cv2.putText(out, "a1", tuple(int(v) for v in a1 - [10, -5]), 0, 0.6, (0, 220, 0), 2)
    # true outer corners in red for comparison
    bx, by, yaw = true_pose
    r = np.deg2rad(yaw)
    loc = detector_to_local(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], float))
    w = loc @ np.array([[np.cos(r), np.sin(r)], [-np.sin(r), np.cos(r)]]) + [bx, by]
    cv2.polylines(out, [table_to_pixel(model, d, w).astype(np.int32)], True, (0, 0, 255), 1, cv2.LINE_AA)
    return out


# ---------------------------------------------------------------- running a move
def place_king(model, d, meta, sq, true_pose):
    k = meta["king_qposadr"]
    d.qpos[:] = meta["qpos_ready"]
    x, y = scene.cell_world(T.cell_from_name(sq), true_pose)
    d.qpos[k : k + 7] = [x, y, T.BOARD_TOP + 0.001, 1, 0, 0, 0]
    d.qvel[:] = 0
    for i, adr in zip(meta["arm_ctrladr"], meta["arm_qposadr"], strict=True):
        d.ctrl[i] = d.qpos[adr]
    mujoco.mj_forward(model, d)


def run_move(model, d, meta, planner, s, t, viewer=None, speed=1.0):
    k, arm_c = meta["king_qposadr"], meta["arm_ctrladr"]
    substeps = max(1, int(round((1.0 / X.TICK_HZ) / model.opt.timestep)))
    src, tgt = T.cell_from_name(s), T.cell_from_name(t)
    drv = X.ExpertDriver(
        planner,
        src,
        tgt,
        0.0,
        0.0,
        meta,
        "king",
        piece_xy=lambda: (float(d.qpos[k]), float(d.qpos[k + 1])),
        home_tail=True,
    )
    trace, end = [], "done"
    try:
        for _ in range(int(40 * X.TICK_HZ)):
            t0 = time.time()
            wire = drv.next_wire(d.qpos)
            if wire is None:
                break
            d.ctrl[arm_c] = J.wire_to_qpos(wire)
            for _ in range(substeps):
                mujoco.mj_step(model, d)
            trace.append(d.qpos.copy())
            if viewer is not None:
                viewer.sync()
                if not viewer.is_running():
                    break
                time.sleep(max(0.0, 1.0 / (X.TICK_HZ * speed) - (time.time() - t0)))
    except RuntimeError:
        end = "error"
    res = truth.outcome(truth.Signals(np.asarray(trace or [d.qpos.copy()]), meta, "king"), src, tgt, end)
    return truth.label(res)


def random_moves(rng, n):
    out = []
    while len(out) < n:
        a = f"{FILES[rng.integers(8)]}{rng.integers(1, 9)}"
        b = f"{FILES[rng.integers(8)]}{rng.integers(1, 9)}"
        if a != b:
            out.append((a, b))
    return out


def board_hits_robot(model, meta):
    """True if the board overlaps the arm at READY (a pose that cannot exist on a real table: shifted
    ~12 mm or more toward the base, the slab intersects the shoulder link and jams the arm)."""
    d = mujoco.MjData(model)
    d.qpos[:] = meta["qpos_ready"]
    mujoco.mj_forward(model, d)
    for c in d.contact[: d.ncon]:
        bodies = {
            model.body(int(model.geom(c.geom1).bodyid[0])).name,
            model.body(int(model.geom(c.geom2).bodyid[0])).name,
        }
        if "board" in bodies and scene.KING_BODY not in bodies:
            return True
    return False


def setup(true_pose, tmp):
    model, meta = scene.build(board_pose=pose_json(*true_pose, os.path.join(tmp, "true.json")))
    model.vis.global_.offwidth, model.vis.global_.offheight = RENDER_W, RENDER_H
    return model, meta


# ---------------------------------------------------------------- modes
def watch(a, tmp):
    import mujoco.viewer

    nominal = scene.board_pose_xy_yaw()
    true_pose = (nominal[0] + a.dx, nominal[1] + a.dy, nominal[2] + a.yaw)
    model, meta = setup(true_pose, tmp)
    d = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, RENDER_H, RENDER_W)
    place_king(model, d, meta, "e4", true_pose)
    found, img, det = find_board(model, d, renderer, nominal)
    os.makedirs(a.out, exist_ok=True)
    cv2.imwrite(os.path.join(a.out, "watch_detection.jpg"), draw_detection(img, det, model, d, true_pose))
    if found is None:
        print("detector found no board")
        return
    err = np.hypot(found[0] - true_pose[0], found[1] - true_pose[1]) * 1000
    print(f"board moved by dx={a.dx * 100:+.1f} cm dy={a.dy * 100:+.1f} cm yaw={a.yaw:+.1f} deg")
    print(
        f"detector: centre error {err:.1f} mm, yaw error {found[2] - true_pose[2]:+.2f} deg "
        f"(grid fit rms {found[3] * 1000:.1f} mm); image -> {a.out}/watch_detection.jpg"
    )
    planners = {
        "FIXED (old positions)": phases.Planner(scene.BOARD_POSE_JSON, pose_ok=X.self_clearance(model, meta)),
        "DETECTED (camera)": phases.Planner(
            pose_json(*found[:3], os.path.join(tmp, "det.json")), pose_ok=X.self_clearance(model, meta)
        ),
    }
    moves = random_moves(np.random.default_rng(a.seed), a.moves)
    results = {n: [] for n in planners}
    with mujoco.viewer.launch_passive(model, d) as v:
        v.cam.lookat[:] = [true_pose[0], true_pose[1] - 0.02, 0.03]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 0.7, 90, -50
        for s, t in moves:
            for name, pl in planners.items():
                if not v.is_running():
                    return
                place_king(model, d, meta, s, true_pose)
                # markers: where this planner thinks the two squares are
                v.user_scn.ngeom = 0
                color = [0.9, 0.1, 0.1, 0.8] if name.startswith("FIXED") else [0.1, 0.85, 0.2, 0.8]
                for sq in (s, t):
                    p = pl.square_xyz(T.cell_from_name(sq), 0.002)
                    mujoco.mjv_initGeom(
                        v.user_scn.geoms[v.user_scn.ngeom],
                        mujoco.mjtGeom.mjGEOM_CYLINDER,
                        [0.006, 0.006, 0.001],
                        p,
                        np.eye(3).ravel(),
                        np.array(color, np.float32),
                    )
                    v.user_scn.ngeom += 1
                v.sync()
                print(f"{name:22s} king {s} -> {t} ...", end=" ", flush=True)
                time.sleep(1.0)
                lab = run_move(model, d, meta, pl, s, t, viewer=v, speed=a.speed)
                results[name].append(lab)
                print(lab, flush=True)
                time.sleep(1.0)
        print()
        for n, r in results.items():
            print(f"{n:22s} {sum(x == 'success' for x in r)}/{len(r)} success  {r}")
        print("Close the viewer window to exit.")
        while v.is_running():
            time.sleep(0.1)


def score(a, tmp):
    rng = np.random.default_rng(a.seed)
    nominal = scene.board_pose_xy_yaw()
    os.makedirs(os.path.join(a.out, "detections"), exist_ok=True)
    rows = []
    rejected = 0
    for i in range(a.trials):
        while True:  # resample poses that put the board inside the robot
            dx, dy = rng.uniform(-a.max_shift, a.max_shift, 2)
            yaw = rng.uniform(-a.max_yaw, a.max_yaw)
            true_pose = (nominal[0] + dx, nominal[1] + dy, nominal[2] + yaw)
            model, meta = setup(true_pose, tmp)
            if not board_hits_robot(model, meta):
                break
            rejected += 1
        d = mujoco.MjData(model)
        renderer = mujoco.Renderer(model, RENDER_H, RENDER_W)
        s, t = random_moves(rng, 1)[0]
        place_king(model, d, meta, s, true_pose)
        found, img, det = find_board(model, d, renderer, nominal)
        if i < 12:
            cv2.imwrite(
                os.path.join(a.out, "detections", f"{i:02d}.jpg"),
                draw_detection(img, det, model, d, true_pose),
            )
        row = {
            "i": i,
            "dx_mm": dx * 1000,
            "dy_mm": dy * 1000,
            "yaw_deg": yaw,
            "move": f"{s}-{t}",
            "det_ok": bool(det["ok"]),
            "det_score": int(det["score"]),
        }
        clear = X.self_clearance(model, meta)
        place_king(model, d, meta, s, true_pose)
        row["fixed"] = run_move(model, d, meta, phases.Planner(scene.BOARD_POSE_JSON, pose_ok=clear), s, t)
        if found is not None:
            row["det_center_err_mm"] = float(
                np.hypot(found[0] - true_pose[0], found[1] - true_pose[1]) * 1000
            )
            row["det_yaw_err_deg"] = found[2] - true_pose[2]
            place_king(model, d, meta, s, true_pose)
            pl = phases.Planner(pose_json(*found[:3], os.path.join(tmp, "det.json")), pose_ok=clear)
            row["detected"] = run_move(model, d, meta, pl, s, t)
        else:
            row["detected"] = "no_board"
        # oracle: the true pose (upper bound for the detected condition)
        place_king(model, d, meta, s, true_pose)
        pl = phases.Planner(pose_json(*true_pose, os.path.join(tmp, "true.json")), pose_ok=clear)
        row["oracle"] = run_move(model, d, meta, pl, s, t)
        rows.append(row)
        print(
            f"[{i + 1}/{a.trials}] shift ({dx * 1000:+.0f},{dy * 1000:+.0f}) mm yaw {yaw:+.1f}  {s}-{t}  "
            f"fixed={row['fixed']}  detected={row['detected']} "
            f"(err {row.get('det_center_err_mm', float('nan')):.1f} mm)  oracle={row['oracle']}",
            flush=True,
        )
    with open(os.path.join(a.out, "rows.json"), "w") as f:
        json.dump(rows, f, indent=1)

    def rate(key):
        return np.mean([r[key] == "success" for r in rows])

    errs = [r["det_center_err_mm"] for r in rows if "det_center_err_mm" in r]
    md = [
        "# Moved-board test in simulation",
        "",
        f"{a.trials} trials; board shifted uniformly within +/-{a.max_shift * 1000:.0f} mm in x and y and "
        f"rotated within +/-{a.max_yaw:.0f} deg; one random king move per trial; scripted IK expert; "
        f"graded by Kripner's ground-truth checker. {rejected} sampled poses were redrawn because the "
        "board would overlap the robot's shoulder (physically impossible).",
        "",
        "| Aim from | Move success |",
        "|---|---|",
        f"| Fixed (nominal) board pose | {100 * rate('fixed'):.0f}% |",
        f"| Board detected from the overhead camera | {100 * rate('detected'):.0f}% |",
        f"| True board pose (upper bound) | {100 * rate('oracle'):.0f}% |",
        "",
        f"Detector centre error: median {np.median(errs):.1f} mm, max {np.max(errs):.1f} mm "
        f"({len(errs)}/{a.trials} boards found).",
    ]
    with open(os.path.join(a.out, "summary.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    print("\n".join(md))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dx", type=float, default=0.03, help="board shift in metres (watch mode)")
    ap.add_argument("--dy", type=float, default=-0.02)
    ap.add_argument("--yaw", type=float, default=12.0, help="board rotation in degrees (watch mode)")
    ap.add_argument("--moves", type=int, default=3)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--trials", type=int, default=0, help=">0: headless scoring over random poses")
    ap.add_argument("--max_shift", type=float, default=0.04)
    ap.add_argument("--max_yaw", type=float, default=15.0)
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "sim_moved_board"))
    a = ap.parse_args()
    a.out = os.path.abspath(os.path.join(ROOT, a.out)) if not os.path.isabs(a.out) else a.out
    with tempfile.TemporaryDirectory() as tmp:
        score(a, tmp) if a.trials else watch(a, tmp)


if __name__ == "__main__":
    main()
