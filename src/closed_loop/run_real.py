"""The wrist closed loop on the real long arm, staged like the team's other real-arm tools. Run from a checkout of the long-arm runner
(jack/long-arm-bringup, which provides ik_chess/real) with this folder (src/closed_loop) and src/board/corners present:

  python src/closed_loop/run_real.py dry   --config calib/ik_real_long.json --frame some_wrist_frame.jpg [--square e4]
      no hardware: a DRY session (the runner's twin, no driver) and one still frame for every look. Checks the plumbing: imports,
      the models, the board model, the hand-eye, the camera-to-TCP transform, the planner's jogs, the safety limits. A still frame
      cannot follow the twin, so the loop soon refuses a step (that is the expected end: "loop stopped: step ... mm sideways").
  python src/closed_loop/run_real.py dry   --config calib/ik_real_long.json --ideal --radius-mm 4.5 [--square e2 --to e4]
      no hardware, no models, no frame: every look agrees with forward kinematics, so the WHOLE pick and place runs on the twin
      (both descents, the carry, the look after the release, the park). Checks the flow and every jog the planner is asked for.
  python src/closed_loop/run_real.py check --config calib/ik_real_long.json --hover [--go-hover --i-am-at-the-robot --square e4]
      With the arm, no descent. One wrist frame: the camera pose from the board against forward kinematics, the TCP both ways, and
      the difference (what the loop would correct). Without --go-hover it is READ-ONLY: the runner connects (its banner and e-stop;
      the torque comes on and holds the arm where it is), nothing moves, so the arm must already be over the board. With --go-hover
      the runner first hovers over --square (its own hover, as hover-test does) and parks the arm afterwards.
      Without --hover and with --frame FILE the same read runs on the twin (no hardware).
  python src/closed_loop/run_real.py pick  --config calib/ik_real_long.json --execute --i-am-at-the-robot \\
        --fen FEN --square e2 --to e4 --open-deg D --close-deg C
      LIVE: the planner hovers over the piece, the jaw opens, the loop brings it down onto the piece, the jaw closes, the arm lifts,
      the planner carries it over the destination, the loop brings it down, the jaw opens, the arm backs up and reads where the
      piece stands, then the runner parks the arm. Any loop refusal (real_world.LoopAbort) stops the loop where the arm is and the
      runner parks it.

`check` with the arm and `pick` need a person at the robot with the power switch in reach, whoever types the command:
--i-am-at-the-robot says that someone is there.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = Path.cwd()
for p in (HERE, ROOT / "ik_chess", ROOT / "src" / "robot"):
    sys.path.insert(0, str(p))

from controller import LoopConfig, RobotState, WristServo  # noqa: E402
from perceive import Perception, inv  # noqa: E402
from real_world import LoopAbort, RealWorld, gap_deg  # noqa: E402


def runner_model_name():
    """`model` is the corner net's module here (src/board/corners/model.py) AND a module of vla-chess that the runner's hardware path
    imports (arm/so101_kin.py: `import model`, first reached by Units.from_config, i.e. only with the real arm: the first real run
    died there, before anything connected). Our modules are imported by now and keep their own references: the name goes to the
    runner's module."""
    ours = sys.modules.get("model")
    if ours is None or not hasattr(ours, "CornerNet"):
        return
    for d in sys.path:
        f = os.path.join(d, "model.py")
        if os.path.isfile(f) and os.path.isdir(os.path.join(d, "arm")):
            import importlib.util
            spec = importlib.util.spec_from_file_location("model", f)
            m = importlib.util.module_from_spec(spec)
            sys.modules["model"] = m
            try:
                spec.loader.exec_module(m)
            except Exception:
                sys.modules["model"] = ours
                raise
            return


class StillCamera:
    """A camera that always returns the same RGB frame (dry runs): the given file, or a grey 1280 x 720 frame."""

    def __init__(self, path=None):
        import cv2
        self.img = np.full((720, 1280, 3), 96, np.uint8) if path is None else cv2.cvtColor(cv2.imread(str(path)), cv2.COLOR_BGR2RGB)

    def latest(self, raw=False, max_age=1.0):
        return self.img.copy()

    def close(self):
        pass


class IdealPerception:
    """dry --ideal: every look agrees with forward kinematics and sees the piece where the loop expects it (no models, no frame).
    The loop then has nothing to correct and the whole flow runs on the runner's twin: both descents, the carry, the look after the
    release, the park. It checks the plumbing and the planner's jogs, not the vision."""

    def __init__(self, K, square_m, hinge_m=0.0, piece_h=0.03):
        self.K, self.s, self.hinge, self.h, self.last_det = np.asarray(K, float), square_m, hinge_m, piece_h, None

    board_xyz = Perception.board_xyz

    def board_pose(self, img, T_B_cam_pred, min_pts=6, trusted=False):
        return {"ok": True, "T": np.asarray(T_B_cam_pred, float).copy(), "n": 0, "rms_px": 0.0, "mode": "ideal", "pts": np.zeros((0, 2))}

    def piece(self, img, T_B_cam, xy_pred, letter, **kw):
        from perceive import project
        xy = np.asarray(xy_pred, float)
        uv, _ = project(T_B_cam, self.K, np.array([[xy[0], xy[1], 0.0], [xy[0], xy[1], self.h]]))
        return {"ok": True, "xy": xy.copy(), "cls": letter, "conf": 1.0, "base_px": uv[0], "top_px": uv[1], "d_pred_sq": 0.0, "n": 1}


def perception(args, K, hinge):
    # the corner model takes only its layer layout from the YOLO file (its own checkpoint holds every weight): without the file the
    # layout comes from ultralytics' yolo11s-pose.yaml (same outputs, checked bit for bit)
    base = args.yolo_base if os.path.exists(args.yolo_base) else "yolo11s-pose.yaml"
    if args.device == "auto":
        import torch
        args.device = "cuda" if torch.cuda.is_available() else "cpu"
    print(f"perception on {args.device}")
    per = Perception(args.corner_ckpt, args.pose_weights, K, args.square_m, dev=args.device, yolo_base=base, hinge_m=hinge,
                     colour_sign={"dark": 1.0, "light": -1.0}.get(args.a1), half=args.half)
    t0 = time.time()
    per.warmup()
    print(f"models warmed up in {time.time() - t0:.1f} s")
    few = int(getattr(args, "few_corners", 0) or 0)
    per.few, per.few_min = few > 0, max(2, few)
    per.prior = int(getattr(args, "prior_corners", 0) or 0)
    # the real rig's limits (perceive.Perception keeps the simulation's as its defaults)
    per.rms_max = float(getattr(args, "rms_max_px", 3.0))
    per.fk_gate = float(getattr(args, "fk_gate_mm", 45.0)) / 1000
    per.any_class_sq = float(getattr(args, "any_class_sq", 0.5))
    return per


def square_xy(sq, s, hinge=0.0):
    """Square centre in the board frame B; a folding board's hinge gap (between ranks 4 and 5) moves each half outward by half of it."""
    r = int(sq[1]) - 4.5
    return np.array([("abcdefgh".index(sq[0]) - 3.5) * s, r * s + np.sign(r) * hinge / 2])


def grasp_height(ses, typ, override_mm=None):
    """TCP height above the board top for the grasp: --grasp-mm, else the runner's chooser (grasp_report), else its override table."""
    if override_mm is not None:
        return override_mm / 1000.0
    tw = ses.twin
    if tw.grasp_report and typ in tw.grasp_report:
        return float(tw.grasp_report[typ]["height_m"])
    if typ in (getattr(tw, "_gh_override", None) or {}):
        return float(tw._gh_override[typ])
    sys.exit(f"the runner has no grasp height for the {typ} on this rig: give --grasp-mm")


def rot_deg(A, B):
    return float(np.degrees(np.arccos(np.clip((np.trace(np.asarray(A)[:3, :3] @ np.asarray(B)[:3, :3].T) - 1) / 2, -1, 1))))


def look_candidates(per, img, pred, w):
    """The board poses (robot frame) one look admits when the board model is not trusted: the look is read with the model shifted by
    up to 2 squares (half-square steps) and turned by up to 8 deg; each reading that passes the usual gates gives one pose. Readings
    one square apart are told apart later, across looks (board_consensus)."""
    det = per.corners(img)
    per.corners = lambda im: det                 # one run of the corner model for all the hypotheses
    out = []
    try:
        for th in (0.0, -4.0, 4.0, -8.0, 8.0):
            c, sn = np.cos(np.radians(th)), np.sin(np.radians(th))
            for dx in np.arange(-2.0, 2.01, 0.5):
                for dy in np.arange(-2.0, 2.01, 0.5):
                    S = np.eye(4)
                    S[:2, :2], S[:2, 3] = [[c, -sn], [sn, c]], (dx * w.s, dy * w.s)
                    b = per.board_pose(img, inv(S) @ pred, trusted=False)
                    if not b["ok"]:
                        continue
                    T = w.T_RB @ pred @ inv(b["T"])
                    if any(np.linalg.norm(T[:3, 3] - np.array(o["T"])[:3, 3]) < 0.004 and rot_deg(T, o["T"]) < 0.5 for o in out):
                        continue
                    out.append({"T": np.round(T, 6).tolist(), "n": int(b["n"]), "rms_px": round(float(b["rms_px"]), 3), "hyp": [float(dx), float(dy), th]})
    finally:
        del per.corners
    return out


def board_consensus(rows, tol_m=0.012, tol_deg=2.5):
    """The board pose most looks agree on: clusters of candidates (one per look) within tol; most looks, then most corners, then the
    tightest. -> (score, {row index: (distance, candidate)}) list, best first (the runner-up shows how clear the answer is)."""
    C = [(i, c) for i, r in enumerate(rows) for c in r.get("cands", [])]
    found = []
    for i, c in C:
        mem = {}
        for j, d in C:
            e = float(np.linalg.norm(np.array(d["T"])[:3, 3] - np.array(c["T"])[:3, 3]))
            if e < tol_m and rot_deg(d["T"], c["T"]) < tol_deg and (j not in mem or e < mem[j][0]):
                mem[j] = (e, d)
        found.append(((len(mem), sum(m[1]["n"] for m in mem.values()), -sum(m[0] for m in mem.values())), mem))
    found.sort(key=lambda f: f[0], reverse=True)
    out = []
    for f in found:                              # distinct clusters only
        T = np.array(next(iter(f[1].values()))[1]["T"])
        if all(np.linalg.norm(T[:3, 3] - np.array(next(iter(o[1].values()))[1]["T"])[:3, 3]) > tol_m for o in out):
            out.append(f)
    return out


def check(a, ses, w, per, board, hinge, scene_xy, out):
    """Forward kinematics against vision at the pose the arm holds, or at a hover over each of --squares (with --go-hover; the
    runner's own hover, which never descends). One line per square. check.json keeps the joints, both camera poses and the frame's
    name for each: the data for a calibration fit (joint offsets, hand-eye, board pose)."""
    import chess
    from real.session import PlanFailed
    squares = a.squares.split(",") if a.squares else [a.square]
    heights = [float(v) / 1000 for v in a.heights_mm.split(",")] if a.heights_mm and a.go_hover else [None]
    ph = lambda p: ses._piece_h(chess.piece_name(p.piece_type)) if a.piece_mm is None else a.piece_mm / 1000      # noqa: E731
    tall = max((ph(p) for p in board.piece_map().values()), default=0.0)
    if heights[0] is not None and min(heights) < max(0.05, tall + 0.035):         # asked before anything moves
        sys.exit(f"--heights-mm: the lowest hover must be {max(0.05, tall + 0.035) * 1000:.0f} mm or more (50 mm, and 35 mm over "
                 "the tallest piece of --fen)")
    rows, moved = [], False
    jobs = [(sq, z, None) for sq in squares for z in heights]
    if a.looks:                                  # saved looks of the runner's wrist-board: its frames and the joints it measured
        if ses.driver is not None:
            sys.exit("--looks reads saved frames: not with --hover")
        jobs = [(k["square"], float(k["height_m"]), k) for k in json.load(open(os.path.join(a.looks, "wrist_board_looks.json")))]
    try:
        if a.go_hover and not a.looks:
            ses.go_ready(board)
        for sq, z, look in jobs:
            pc = board.piece_at(chess.parse_square(sq))
            h = ph(pc) if pc else 0.0
            zh = max(0.092, h + 0.035) if z is None else z
            name = sq if z is None else f"{sq}@{zh * 1000:.0f}"
            row = {"square": sq, "ok": False}
            rows.append(row)
            if look is not None:
                ses._sim_q[:5] = np.asarray(look["q"], float)[:5]
                w.cam = ses.rig["wrist"] = StillCamera(os.path.join(a.looks, look["image"]))
                row.update(hover_mm=round(zh * 1000, 1), source=look["image"])
            if a.go_hover and look is None:
                row["hover_mm"] = round(zh * 1000, 1)
                try:
                    ses.hover_squares(board, [sq], zh, xy={sq: scene_xy(square_xy(sq, w.s, hinge))}, from_here=moved)
                except PlanFailed as e:          # no hover for this square: the others still count (an e-stop is not caught here)
                    row["why"] = f"no hover: {e}"
                    print(f"{name}: no hover ({e})")
                    continue
                moved = True
                time.sleep(a.settle_s)
            tag = f"check_{sq}" if z is None else f"check_{sq}_{zh * 1000:.0f}"
            img = w.frame(tag)
            q = np.asarray(ses.q_now(), float)
            pred = w.cam_prior()
            T_fk = inv(w.T_RB) @ w.T_R_tcp(q[:5])
            row.update(frame=f"loop_{w.n:03d}_{tag}.jpg", q=np.round(q, 5).tolist(), T_B_cam_fk=np.round(pred, 6).tolist(),
                       tcp_fk_mm=np.round(T_fk[:3, 3] * 1000, 2).tolist())
            row["cam_fk"] = {"height_mm": round(float(pred[2, 3]) * 1000, 1), "tilt_deg": round(float(np.degrees(np.arccos(np.clip(-pred[2, 2], -1, 1)))), 2)}
            if not a.ideal:                      # the camera's height and tilt over the board from the lattice alone: no labelling, no model
                import cv2
                _, det, lat = per.corners(img)
                row["corners"] = int(len(det))
                if lat.get("ok") and len(lat["ij"]) >= 6:
                    obj = np.c_[np.asarray(lat["ij"], float) * w.s, np.zeros(len(lat["ij"]))]
                    _, rvs, tvs, errs = cv2.solvePnPGeneric(obj, np.asarray(lat["pts"], float) * 2, np.asarray(w.K, float), None, flags=cv2.SOLVEPNP_IPPE)
                    sol = []
                    for rv, tv, e in zip(rvs, tvs, np.ravel(errs)):
                        Rm = cv2.Rodrigues(rv)[0]
                        sol.append({"rms_px": round(float(e), 2), "height_mm": round(float(abs((-Rm.T @ tv.ravel())[2])) * 1000, 1),
                                    "tilt_deg": round(float(np.degrees(np.arccos(np.clip(abs(Rm[2, 2]), -1, 1)))), 2)})
                    row["cam_lattice"] = {"n": int(len(obj)), "solutions": sol}
                    print(f"{name}: camera over the board: FK {row['cam_fk']['height_mm']:.0f} mm at {row['cam_fk']['tilt_deg']:.1f} deg from straight down; "
                          f"the lattice alone ({len(obj)} of {len(det)} corners): " + " or ".join(f"{k['height_mm']:.0f} mm at {k['tilt_deg']:.1f} deg "
                          f"({k['rms_px']:.2f} px)" for k in sol))
                else:
                    print(f"{name}: {len(det)} corners, no lattice ({lat.get('why', 'too few')}); FK: camera {row['cam_fk']['height_mm']:.0f} mm over the board")
            if a.register:
                row["cands"] = look_candidates(per, img, pred, w)
            bp = per.board_pose(img, pred, trusted=False)
            if not bp["ok"]:
                row["why"] = str(bp.get("why"))
                print(f"{name}: no board pose: {bp.get('why')}" + (f" ({len(row['cands'])} candidate poses)" if a.register else ""))
                continue
            T_v = bp["T"] @ w.T_cam_tcp
            d = (T_v[:3, 3] - T_fk[:3, 3]) * 1000
            T_RB_v = w.T_RB @ pred @ inv(bp["T"])            # the board in the robot frame as this look sees it (FK and hand-eye taken as true)
            Rd = T_RB_v[:3, :3] @ w.T_RB[:3, :3].T
            row.update(board_shift_mm=np.round((T_RB_v[:3, 3] - w.T_RB[:3, 3]) * 1000, 2).tolist(),
                       board_yaw_deg=round(float(np.degrees(np.arctan2(Rd[1, 0], Rd[0, 0]))), 3),
                       board_tilt_deg=round(float(np.degrees(np.arccos(np.clip(Rd[2, 2], -1, 1)))), 3), T_RB_vision=np.round(T_RB_v, 6).tolist())
            row.update(ok=True, n=int(bp["n"]), rms_px=round(float(bp["rms_px"]), 3), T_B_cam_vision=np.round(bp["T"], 6).tolist(),
                       tcp_vision_mm=np.round(T_v[:3, 3] * 1000, 2).tolist(), d_mm=np.round(d, 2).tolist(),
                       side_mm=round(float(np.linalg.norm(d[:2])), 2))
            print(f"{name}: {bp['n']} corners, {bp['rms_px']:.2f} px rms; TCP in the board frame (mm) FK {np.round(T_fk[:3, 3] * 1000, 1).tolist()}, "
                  f"vision {np.round(T_v[:3, 3] * 1000, 1).tolist()}; vision - FK {np.round(d, 1).tolist()} = {np.linalg.norm(d[:2]):.1f} mm sideways")
    finally:
        os.makedirs(out, exist_ok=True)
        reg = None
        if a.register and any(r.get("cands") for r in rows):
            cl = board_consensus(rows)
            (sc, mem), names = cl[0], [f"{r['square']}@{r.get('hover_mm', 0):.0f}" for r in rows]
            wt = np.array([m[1]["n"] for m in mem.values()], float)
            Ts = np.array([m[1]["T"] for m in mem.values()])
            U, _, Vt = np.linalg.svd(np.einsum("k,kij->ij", wt, Ts[:, :3, :3]))
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt, (wt[:, None] * Ts[:, :3, 3]).sum(0) / wt.sum()
            Rd = T[:3, :3] @ w.T_RB[:3, :3].T
            corners = {k: np.round((T @ np.r_[x * 4 * w.s, y * 4 * w.s, 0.0, 1.0])[:3] * 1000, 2).tolist()
                       for k, (x, y) in {"a1": (-1, -1), "h1": (1, -1), "h8": (1, 1), "a8": (-1, 1)}.items()}
            reg = {"T_RB": np.round(T, 6).tolist(), "corners_mm": corners, "looks": {names[j]: {"off_mm": round(m[0] * 1000, 2), "n": m[1]["n"],
                   "rms_px": m[1]["rms_px"], "hyp": m[1]["hyp"]} for j, m in mem.items()}, "of_looks": len(rows), "corners_total": int(sc[1]),
                   "shift_mm": np.round((T[:3, 3] - w.T_RB[:3, 3]) * 1000, 2).tolist(),
                   "yaw_deg": round(float(np.degrees(np.arctan2(Rd[1, 0], Rd[0, 0]))), 3),
                   "tilt_deg": round(float(np.degrees(np.arccos(np.clip(Rd[2, 2], -1, 1)))), 3),
                   "runner_up": None if len(cl) < 2 else {"looks": cl[1][0][0], "corners": int(cl[1][0][1]), "centre_off_mm": round(float(
                       np.linalg.norm(np.array(next(iter(cl[1][1].values()))[1]["T"])[:3, 3] - T[:3, 3]) * 1000), 1)}}
            print(f"REGISTER: the board from {sc[0]} of {len(rows)} looks ({int(sc[1])} corners): against the model its centre is "
                  f"{reg['shift_mm']} mm (robot x, y, z), yaw {reg['yaw_deg']:+.2f} deg, tilt {reg['tilt_deg']:.2f} deg")
            print("  each look against the consensus: " + ", ".join(f"{k} {v['off_mm']:.1f} mm ({v['n']} corners)" for k, v in reg["looks"].items()))
            print(f"  playing-area corners (robot frame, mm): {corners}")
            print(f"  runner-up: {reg['runner_up']}")
        json.dump({"fen": a.fen, "square_m": w.s, "hinge_m": hinge, "K": np.asarray(w.K, float).tolist(),
                   "T_cam_tcp": np.round(w.T_cam_tcp, 6).tolist(), "T_RB": np.round(w.T_RB, 6).tolist(), "board_from_looks": reg, "rows": rows},
                  open(os.path.join(out, "check.json"), "w"), indent=1)
        ok = [r for r in rows if r["ok"]]
        print(f"{len(ok)} of {len(rows)} hovers with a board pose; frames and check.json in {out}")
        if ok:
            D = np.array([r["d_mm"] for r in ok])
            side = np.linalg.norm(D[:, :2], axis=1)
            res = np.linalg.norm((D - D.mean(0))[:, :2], axis=1)
            B = np.array([r["board_shift_mm"] + [r["board_yaw_deg"], r["board_tilt_deg"]] for r in ok])
            print(f"the board against its model, robot frame (centre x, y, z mm; yaw, tilt deg): median {np.round(np.median(B, 0), 2).tolist()}, "
                  f"per look {[np.round(b, 1).tolist() for b in B]}")
            print(f"vision - FK sideways: median {np.median(side):.1f} mm, max {side.max():.1f} mm (pick refuses a first step over "
                  f"{a.max_step_mm:.0f} mm: --max-step-mm); mean offset {np.round(D.mean(0), 1).tolist()} mm, and without it "
                  f"max {res.max():.1f} mm")
    if a.go_hover:
        ses.finish(board)


def loop_args(p):
    """The loop's own options, after the runner's common ones: for this file's commands and for play_loop.py."""
    p.add_argument("--corner_ckpt", default="weights/board-corners-v1/board_corners_v1.pt")
    p.add_argument("--pose_weights", default="weights/piecepose-v1/pose_v1_mix.pt")
    p.add_argument("--yolo_base", default="weights/yolo11s-pose.pt", help="the corner model's layer layout (a local YOLO11s-pose "
                   "file; without it ultralytics' yolo11s-pose.yaml is used, nothing to download)")
    p.add_argument("--device", default="auto", help="cuda, cpu, or auto: cuda when torch sees one (the models also run on a CPU)")
    p.add_argument("--half", action="store_true", help="PiecePose in fp16 on a GPU")
    p.add_argument("--out", default=None, help="folder for the loop's frames (default: the run's recording folder)")
    p.add_argument("--fen", default="rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1")
    p.add_argument("--square", default="e2")
    p.add_argument("--to", default="e4")
    p.add_argument("--xy-mm", default=None, help="the piece's position in the board frame, mm 'x,y' (default: the square centre)")
    p.add_argument("--open-deg", type=float, default=None)
    p.add_argument("--close-deg", type=float, default=None)
    p.add_argument("--max-step-mm", type=float, default=8.0)
    p.add_argument("--max-total-mm", type=float, default=15.0)
    p.add_argument("--frame", default=None, help="dry: the still wrist frame every look gets")
    p.add_argument("--ideal", action="store_true", help="dry: no models and no frame, every look agrees with forward kinematics "
                   "and sees the piece on its square: the whole pick and place on the twin")
    p.add_argument("--grasp-mm", type=float, default=None, help="TCP height above the board for the grasp (default: the runner's)")
    p.add_argument("--radius-mm", type=float, default=None, help="the piece's radius at the grasp height (calipers): the grasp point "
                   "is radius + 9 mm from the TCP toward the moving jaw")
    p.add_argument("--pad-radius-mm", type=float, default=None, help="the piece's widest radius between 8 mm below and 6 mm above "
                   "the grasp height (what the fixed pad meets first; default: --radius-mm)")
    p.add_argument("--close-margin-mm", type=float, default=1.0, help="before closing, the loop brings the fixed pad this close to "
                   "the piece (9 = keep the runner's 9 mm push grasp: tall pieces then tip in the jaw)")
    p.add_argument("--a1", choices=["dark", "light", "learn"], default="learn",
                   help="the board's a1 square colour, for the one-square-slip check (learn: from the first unambiguous look)")
    p.add_argument("--jaw-gap-cal", default=None, help='EXPERIMENTAL "DEG:MM,DEG:MM": the jaw angle read (q_now) with the jaw closed '
                   "on two gauges of known width. With it the held piece's place across the jaw for the put-down is half the "
                   "jaw's reading after the close instead of the caliper radius (sim: 0.2 mm against 0.3-2 mm)")
    p.add_argument("--place-upright", type=int, default=0, choices=[0, 1, 2, 3], help="EXPERIMENTAL: aim the place with the held "
                   "piece upright (as it stood at the close) instead of along the (sagging) gripper's axis: 2 mm for a king at "
                   "3 deg (sim). 1 across the jaw only, 2 both ways, 3 both ways but along the pads not for queens and kings")
    p.add_argument("--read-gate-mm", type=float, default=0.0, help="EXPERIMENTAL: leave out a piece read this far from the estimate "
                   "of two or more earlier reads (sim: 5; a king read 6.7 mm off from above pulled the estimate 5 mm). 0: off")
    p.add_argument("--close-twice", action="store_true", help="EXPERIMENTAL, needs --jaw-gap-cal: after the first close open again, "
                   "step the fixed pad to 0.3 mm from where the piece stood (known from the jaw's reading) and close again: "
                   "tall pieces are then held upright instead of 3-8 deg tilted (sim)")
    p.add_argument("--view-bias-mm", type=float, default=0.0, help="PiecePose's bias toward the camera along the viewing direction "
                   "(sim renders: 1.0; not measured on the real camera: read one piece from two opposite sides, half the "
                   "difference along the view is the bias)")
    p.add_argument("--jaw-mesh", default=None, help="EXPERIMENTAL: correct the camera-to-jaw calibration from the jaw's outline in "
                   "the frames (file from `python jaw_cal.py export SO101_XML OUT.npz`); off without it")
    p.add_argument("--prior-corners", type=int, default=0, choices=[0, 1, 2], help="EXPERIMENTAL: a look that pairs 3 to 5 board "
                   "corners fits all six pose parameters to them, each held to the prediction by how well it is known "
                   "(perceive.prior_pose). 1: looks after a measured one, before --few-corners' slide. 2: also the first look "
                   "from FK, after the lattice failed (a crowded board; only on a rig whose FK is within about 10 mm, with --a1)")
    p.add_argument("--few-corners", type=int, default=0, choices=[0, 2, 3], help="EXPERIMENTAL: when a look after a measured one "
                   "pairs too few board corners for a pose (close to the board, a corner square, the far edge), slide the "
                   "predicted pose onto the corners it does see, from this many on (sim: 2; off: such a look is lost and the "
                   "arm goes on from the prediction)")
    p.add_argument("--seat-span-mm", type=float, default=0.0, help="EXPERIMENTAL, with --jaw-gap-cal: half the jaw's reading is "
                   "taken as the held piece's place across the jaw also when it lies within this of the range between "
                   "--radius-mm and --pad-radius-mm (sim: 1.5; 0: only within 4 mm of the model)")
    p.add_argument("--no-nadir-look", action="store_true", help="skip the look from nearly straight above the piece (a ~30 mm "
                   "sideways move at the hover and back; on by default: oblique reads of tall pieces are 3-5 mm off)")
    p.add_argument("--no-edge-look", action="store_true", help="skip the look from 40 mm toward the board centre when the hover "
                   "sees too few board corners (an edge square)")
    p.add_argument("--go-hover", action="store_true", help="check: first hover over --square with the runner's own hover (as "
                   "hover-test does: never descends), read, then let the runner park the arm. Without it check moves nothing")
    p.add_argument("--squares", default=None, help="check: several squares, e.g. a1,h1,a8,h8,d4,e5 (with --go-hover the arm hovers "
                   "over each in turn; they may be empty): one line per square, and check.json keeps the joints and both poses")
    p.add_argument("--heights-mm", default=None, help="check --go-hover: TCP heights above the board top to hover at, e.g. 80,120 "
                   "(every square at each; two heights separate the board's height and tilt from the lift and elbow offsets in a "
                   "calibration fit). Default: 92 mm, or the square's piece + 35 mm if that is more")
    p.add_argument("--piece-mm", type=float, default=None, help="the height of the piece on --square (a piece set the runner has "
                   "no profile of; default: the runner's piece set)")
    p.add_argument("--register", action="store_true", help="check: find the board WITHOUT trusting the board model (a new board, a "
                   "tape-measure model): every look is read under many shifted and turned models (+-2 squares, +-8 deg), and the "
                   "board pose that most looks agree on wins (one rigid board; needs --a1 and several looks)")
    p.add_argument("--looks", default=None, help="check without the arm: a folder of the runner's wrist-board (wrist_board_looks.json "
                   "and its raw frames): each saved look is read with the joints measured at that look")
    p.add_argument("--settle-s", type=float, default=0.6, help="check: seconds the arm rests at a hover before its frame is taken")
    p.add_argument("--look-frames", type=int, default=1, help="frames with a board pose taken per look, the median one is used "
                   "(the arm stands still: against a flickering detector). 3 on the real arm")
    p.add_argument("--look-retries", type=int, default=0, help="... and this many more frames when some gave no pose")
    p.add_argument("--grasp-retries", type=int, default=0, help="real arm: after the close and the lift, a grasp the check calls missed "
                   "(grasp_check) is opened and taken again over where the piece was just seen, this many times (2026-12-08)")
    p.add_argument("--held-deg", type=float, default=1.5, help="grasp_check: the jaw stopped this far or more above its command holds "
                   "the piece (12-08: held pawns 4 deg, knights 2.8-3.7; misses 0.2-0.4, and one thin knight grip 0.25 that still carried)")
    p.add_argument("--jaw-ease-deg", type=float, default=2.0, help="real arm: a jaw stopped by a piece is then held this far past where it stopped, not at the full close (the gripper's overload limit, 12-08); 0 = off")
    p.add_argument("--nadir-tall", default="", help="piece letters also read from above (nadir_look, the two views averaged) even with "
                   "--no-nadir-look, e.g. QKB (2026-12-08: a bishop read from the side was 5.8 mm off)")
    p.add_argument("--adjust-mm", type=float, default=0.0, help="play_loop: a piece the post-release look sees this far or more from its "
                   "square's centre is picked up again and placed aiming that far the other way (2026-12-08, Jack; 0 = off)")
    p.add_argument("--adjust-tries", type=int, default=2, help="... at most this many times per move")
    p.add_argument("--recenter-mm", type=float, default=0.0, help="decisive: a piece read this far from where the hover stood is read "
                   "once more from a hover over it before the descent (2026-12-08; 0 = off)")
    p.add_argument("--decisive", action="store_true", help="the real arm's way: the piece is read from the hover only, the gripper "
                   "turns once to level jaws at a tilt it can keep down to the grasp, one level above the piece, fewer looks, "
                   "looser tolerances, a short carry in the same orientation")
    p.add_argument("--fk-gate-mm", type=float, default=45.0, help="a first look's pose is refused farther than this from the FK prediction (simulation: 25)")
    p.add_argument("--rms-max-px", type=float, default=3.0, help="a board labelling is dropped above this reprojection error, half-size px (simulation: 2.5 / 2.0)")
    p.add_argument("--any-class-sq", type=float, default=0.5, help="a piece of another class is taken as the square's piece within this many squares (simulation: 0.35)")
    p.add_argument("--sag-mm", type=float, default=0.0, help="how far below its commanded height the gripper really hovers at e5's reach "
                   "(0.436 m), by vision; grows as the reach squared. The hover, the lift and the carry are commanded that much "
                   "higher and the loop starts from it (spring off, 2026-12-06: 38; at h2 that is 74)")
    p.add_argument("--seed-gain", type=float, default=0.0, help="> 0: the first look predicts the camera from FK plus the droop the "
                   "encoders do not see (controller.droop_prior; 1 = spring off as measured 2026-12-06, 0.35 = spring on)")
    p.add_argument("--seed-retry", action="store_true", help="with --seed-gain 0: the first look still starts from FK as it is, and the droop "
                   "gains are tried, nearest first, when FK alone finds no pose (a rig whose calibration already holds the sag, 2026-12-07)")
    p.add_argument("--tcp-bias-mm", default="0,0,0", help="x,y,z in the board frame: where the grasp point really ends minus where "
                   "vision puts it, as seen at the rig (2026-12-06, pawn on e5: 5 mm nearer the base and the tips on the board: 0,5,-8)")
    p.add_argument("--pp-imgsz", type=int, default=1280, help="input size of the piece model. 800 on the rig: at 1280 the piece of a close look "
                   "is larger than anything the model was trained on and it is not found (3 of 12 close looks at 1280, 12 of 12 at 800)")
    p.add_argument("--grasp-bias-mm", default="0,0,0", help="u,v,w in the GRIPPER frame (u toward the moving jaw, v along the pads, w): where "
                   "the grasp point really is minus where vision puts it. Unlike --tcp-bias-mm it turns with the gripper, as a camera-to-pads "
                   "error does. (0,5,-8) in the board frame at the e5 pick of 2026-12-06 is (-3.9,-1.4,-8.5) here.)")
    p.add_argument("--hinge-mm", type=float, default=None, help="a folding board's gap between ranks 4 and 5 (default: the runner's)")
    p.add_argument("--i-am-at-the-robot", action="store_true")


def rig(a, ses):
    """The loop on one session of the runner's: the wrist camera (a still frame without the arm), the world, the perception, the board
    frame. Writes run_meta.json. -> namespace(ses, w, per, hinge, scene_xy, out, ideal)."""
    from types import SimpleNamespace
    if ses.driver is None:                  # no hardware (dry, or check without --hover): a still frame is the wrist camera
        if not a.frame and not a.ideal and not getattr(a, "looks", None):
            sys.exit("without the arm give --frame (a wrist frame to look at)" + (" or --ideal (no vision: the whole flow on "
                     "the twin)" if a.cmd == "dry" else "; with the arm add --hover"))
        ses.rig = {"wrist": StillCamera(a.frame)}
        if ses.wrist_K is None:
            # the frames the runner saves are UNDISTORTED (CvCamera with Undistort): their matrix is the undistortion's newK, not
            # the file's K (fx 439 against 493 on the long arm's wrist camera: with K no labelling of a 42 mm board fitted)
            from real.cameras import Undistort
            ses.wrist_K = np.asarray(Undistort(ses.cfg.setup.get("wrist_intrinsics", "calib/camera_intrinsics_wrist.json")).newK, float)
    out = a.out or (str(ses.rec.dir / "closed_loop") if ses.rec is not None else "runs/closed_loop_dry")
    w = RealWorld(ses, a.board_model or ses.cfg.board_model, out, max_step_mm=a.max_step_mm, max_total_mm=a.max_total_mm,
                  settle_s=0.15 if a.decisive else 0.4, approach_mm=0.0 if a.decisive else 1.5, speed=float(os.environ.get("CL_JOG_SPEED", "0.15")))
    a.square_m = w.s
    # the run's fixed facts, for working on its frames offline later: the command line, the camera and board geometry in use,
    # the board model file as it was, the runner's own recording folder (joint log, camera streams)
    os.makedirs(out, exist_ok=True)
    import hashlib
    here = os.path.dirname(os.path.abspath(__file__))
    bm_path = a.board_model or ses.cfg.board_model
    json.dump({"argv": sys.argv, "args": {k: v for k, v in vars(a).items() if isinstance(v, (str, int, float, bool, type(None)))},
               "time": time.strftime("%Y-%m-%d %H:%M:%S"), "mode": "real" if ses.driver is not None else "twin",
               "K": w.K.tolist(), "square_m": w.s, "T_RB": w.T_RB.tolist(), "T_cam_tcp_nominal": w.T_cam_tcp.tolist(),
               "board_model_path": str(bm_path), "board_model": json.load(open(bm_path)),
               "runner_recording": None if ses.rec is None else str(ses.rec.dir), "config": str(a.config),
               "code_md5": {f: hashlib.md5(open(os.path.join(here, f), "rb").read()).hexdigest()
                            for f in ("run_real.py", "real_world.py", "controller.py", "perceive.py", "play_loop.py")
                            if os.path.exists(os.path.join(here, f))}},
              open(os.path.join(out, "run_meta.json"), "w"), indent=1)
    if a.jaw_mesh:
        w.use_jaw_mesh(a.jaw_mesh)
    hinge = float(getattr(ses.twin.L, "hinge_gap", 0.0) or 0.0) if a.hinge_mm is None else a.hinge_mm / 1000
    per = IdealPerception(w.K, w.s, hinge) if a.ideal else perception(a, w.K, hinge)
    scene_xy = lambda xy: ses.to_scene((w.T_RB @ np.r_[xy, 0.0, 1.0])[:3])[:2]       # noqa: E731  B -> the planner's scene frame
    return SimpleNamespace(ses=ses, w=w, per=per, hinge=hinge, scene_xy=scene_xy, out=out, ideal=a.ideal)


STEP_TOL_ALONG_MM = float(os.environ.get("CL_STEP_TOL_ALONG_MM", "1.5"))   # 2026-12-18: 1.5 (was 1.0; the arm ignores corrections of ~1.1 mm, game1217a); 2026-12-17: the step-in's tolerance along the jaw axis (the decisive loop's own is 6 mm), see WristServo.step_in
STEP_CLEAR_MM = 1.0           # 2026-12-17: no step-in when a neighbor is closer than the step's length + this (the jaw is not narrowed on the rig)


def close_margin_mm(a, P=None):
    """2026-12-17: the fixed pad's stand-off at the close, per piece type. The piece's row (play_loop.PIECES, or the --pieces JSON) may carry
    `close_mm`; it wins, and rows without it use the command line's --close_margin_mm. Under 9 mm the controller steps the pad in before it
    closes (WristServo.step_in); at 9 mm (the plunge's own stand-off) it does not, and the moving jaw pushes the piece all that way."""
    v = None if P is None else P.get("close_mm")
    return float(a.close_margin_mm if v is None else v)


def make_ctrl(a, R, P=None):
    ses, w = R.ses, R.w
    cm = close_margin_mm(a, P)
    return WristServo(w, R.per, w.K, LoopConfig(close_margin=cm / 1000, step_in=cm < 9.0,
                                              nadir_look=not a.no_nadir_look, edge_look=not a.no_edge_look,
                                              view_bias=a.view_bias_mm / 1000, place_upright=a.place_upright,
                                              release_back=0.0, read_gate=a.read_gate_mm / 1000, gentle_clear=0.0,
                                              seat_span=a.seat_span_mm / 1000, look_frames=a.look_frames, look_retries=a.look_retries, need_piece=ses.driver is not None,
                                              decisive=a.decisive, seed_gain=a.seed_gain, seed_retry=a.seed_retry, tcp_bias=tuple(float(v) / 1000 for v in a.tcp_bias_mm.split(",")), grasp_bias=tuple(float(v) / 1000 for v in a.grasp_bias_mm.split(",")), pp_imgsz=a.pp_imgsz, **(dict(tol_mm=3.0, final_tol_mm=3.0, tol_along_mm=6.0, deadband_mm=1.0, z_tol=0.004, gain=1.0) if a.decisive else {}),
                                              step_narrow=False, step_tol_along_mm=STEP_TOL_ALONG_MM, step_clear_mm=STEP_CLEAR_MM,
                                              step_stuck_frac=0.0 if os.environ.get("CL_STEP_STUCK") == "0" else 0.3, step_push=os.environ.get("CL_STEP_PUSH") != "0"), RobotState())


def near_squares(board, sq, reach=2.3, skip=()):
    """The occupied squares within `reach` squares of sq (centre to centre), sq itself and `skip` left out."""
    import chess
    f0, r0 = "abcdefgh".index(sq[0]), int(sq[1])
    out = []
    for s_ in board.piece_map():
        n = chess.square_name(s_)
        if n != sq and n not in skip and np.hypot("abcdefgh".index(n[0]) - f0, int(n[1]) - r0) <= reach:
            out.append(n)
    return out


def floor_margin(ses, plan, floor):
    """The plan's least TCP height over the hover floor the runner holds it to (m; under 0 Session.execute refuses it, nothing moves),
    measured as real.safety.validate_trajectory does: the flat floor + the board plane's slope + the measured surface under the TCP."""
    import copy
    from real.safety import floor_at
    lim = copy.copy(ses.base_lim)
    lim.z_floor, lim.plane, lim.floor_extra = floor, ses.twin.plane_slope(), ses.twin.floor_extra()
    tcp = ses.twin.tcp_of
    return min(float(tcp(q[:5])[2] - floor_at(lim, tcp(q[:5]))) for q in np.asarray(plan.traj, float))


def hover_checked(R, board, key, xy_scene, z, z_min=None):
    """The runner's hover from where the arm stands (Session.hover_squares with from_here: the same plan, floor and jaw lock), planned
    from the joints the arm was last COMMANDED to (RealWorld.q_plan, as every jog of the loop), not from the measured ones. With a
    piece in the jaw (z_min): the plan is refused BEFORE anything moves if its way over the board takes the TCP under z_min above the
    board top. The planner does not know of the held piece, and when it finds no way at the height asked it falls back to its lower
    transit heights (92 and 80 mm: a held pawn's base would then pass through a queen).
    2026-12-08 (stockfish13, 8...dxc4, the c4 pawn to the table): planned from the MEASURED joints, the carry started 12 mm under its
    112 mm (the elbow 2.2 deg short of its goal with the pawn at that reach), at a pose the planner's IK does not reproduce: its first
    ticks blended the arm into the IK's own pose for that point and the TCP dipped 7.5 mm more, 0.5 mm under the session's floor
    (top_max + 83 mm = 120 mm): "trajectory rejected, nothing was moved" with the pawn in the jaw. From the command the same plan
    starts at 112 mm and only rises (19 mm over that floor). A plan that still comes within 2 mm of the floor (an arm farther from its
    command than q_plan takes) is not sent: the arm first rises straight up by the shortfall + 5 mm and plans again, once."""
    ses, w = R.ses, R.w
    L = ses.twin.L
    king_clear = L.piece_height("king") + 0.006 + 0.004
    floor = L.top_max + min(z, king_clear + 0.015) - 0.015            # as Session.hover_squares: the transit may dip below z
    for again in (False, True):
        q = w.q_plan()
        plan = ses.twin.plan_hover(board, [key], q, z, False, xy={key: xy_scene})
        if again or not (getattr(plan, "ok", True) and len(getattr(plan, "traj", ()))):
            break
        m = floor_margin(ses, plan, floor)
        if m >= 0.002:
            break
        up = 0.002 - m + 0.005
        z_now = float((inv(w.T_RB) @ w.T_R_tcp(np.asarray(q, float)[:5]))[2, 3])
        getattr(ses, "out", print)(f"  the way to {key} comes {m * 1000:+.1f} mm over the runner's floor: {up * 1000:.0f} mm straight up first")
        w.lift_clear(z_now + up)
    if z_min is not None and getattr(plan, "ok", True) and len(getattr(plan, "traj", ())):
        low = None
        p0 = (inv(w.T_RB) @ w.T_R_tcp(np.asarray(q, float)[:5]))[:3, 3]
        for qq in np.asarray(plan.traj, float)[::3]:
            pB = (inv(w.T_RB) @ w.T_R_tcp(qq[:5]))[:3, 3]
            if abs(pB[0]) < 4.4 * w.s and abs(pB[1]) < 4.4 * w.s and np.linalg.norm(pB[:2] - p0[:2]) > 0.012:     # not over the square it left
                low = pB[2] if low is None else min(low, pB[2])
        if low is not None and low < z_min:
            raise LoopAbort(f"the planner's way to {key} dips to {low * 1000:.0f} mm over the board: the held piece needs {z_min * 1000:.0f}")
        say = getattr(ses, "out", print)
        say(f"  carry at {z * 1000:.0f} mm" + ("" if low is None else f": lowest over the board {low * 1000:.0f} mm (the held piece needs {z_min * 1000:.0f})"))
    ses.execute(plan, floor=floor, lock=q[5])


def turn_for_drop(R, yaw):
    """2026-12-20 (the capture box held 4 pieces, fix1220/slots/REPORT.md): at the carry height over a table slot, turn the gripper
    (TCP held, tilt 0) to the slot's own jaw heading `yaw` (scene, rad). The runner's hover ends at one of its six headings, the one
    nearest the arm's present heading, so the wrist camera's housing (49 mm off the jaw, its bottom a few mm over the finger tips) could
    point at a box wall or at a piece set down before: each slot's heading is the one its clearances were checked at. The turn goes the
    way whose every 10 deg step the arm reaches at this height (the wrist roll does not reach every heading), the shorter way first; a
    turn past 180 deg goes in two halves (turn_to turns the short way)."""
    ses, w = R.ses, R.w
    tw = ses.twin
    q = np.asarray(ses.q_now(), float)
    t0, y0 = (float(v) for v in tw.kin.tilt_yaw_deg(q[:5]))
    d = float((yaw - y0 + np.pi) % (2 * np.pi) - np.pi)
    if abs(d) < np.radians(1.0) and abs(t0) < 1.0:
        return
    p_s = np.asarray(tw.kin.tilt_yaw(q[:5])[0], float)
    lo, hi = tw.mo.srv._joint_limits()

    def way_ok(delta):
        n = int(max(1, np.ceil(abs(np.degrees(delta)) / 10.0)))
        qq = q[:5].copy()
        for k in range(1, n + 1):
            qq, e, te, he = tw.kin.solve(p_s, y0 + delta * k / n, 0.0, qq, iters=80)
            if e > 6e-4 or te > 2.0 or abs(he) > 0.07 or (qq < lo[:5] - 1e-6).any() or (qq > hi[:5] + 1e-6).any():
                return False
        return True
    alt = d - np.sign(d) * 2 * np.pi
    for delta in (d, alt):
        if way_ok(delta):
            break
    else:
        raise LoopAbort(f"the turn to the table slot's jaw heading {np.degrees(yaw) % 360:.0f} deg is out of reach both ways")
    xy = w.tcp_B(raw=True)[:2, 3]
    yk = y0
    for dd in ([delta] if abs(delta) < np.pi - 1e-3 else [delta / 2, delta / 2]):
        yk = yk + dd
        w.turn_to(xy, 0.0, yk, q[:5], q[:5], 20.0, why=f"the table slot's jaw heading {np.degrees(yaw) % 360:.0f} deg")


def grasp_check(a, ses, P):
    """After the close and the lift (2026-12-08, Jack: "detect if you have grasped it after you close the gripper and lift it"):
    -> (held, why). Held when the jaw stopped --held-deg or more above its command (12-08: held pawns 4-4.8 deg, knights 2.8-3.7;
    misses 0.2-0.6). The jaw alone decides: a wrist look from the lifted pose cannot see the square, the closed jaws hang between the
    camera and it (12-08: a bishop missed on d6 still stood there, the look saw nothing and called it held)."""
    gap = float(np.degrees(ses.q_now()[5])) - P["close_deg"]
    if gap >= a.held_deg:
        return True, f"the jaw stopped {gap:.1f} deg above its command"
    return False, f"the jaw stopped only {gap:.1f} deg above its command (a held piece stops it {a.held_deg:.1f} or more)"


def jaw_holds(a, R, close_deg=None):
    """After a safety stop (play_loop's retry, 2026-12-08): is a piece in the jaw? READ ONLY: nothing is commanded (after a stop the jaw
    stays where it is; RealWorld.jaw_here would also re-send the arm's goals). -> (held: True / False, why); (None, why) without the
    real jaw (the twin).
      close_deg  the jaw's hold command of the hop that closed it (run_real.hop's res["close_deg"]): grasp_check's rule, the jaw
                 stopped held_deg or more above it. (Every later plan locks the jaw at its reading, so a piece that slipped out
                 leaves the jaw where it was: this can say "held" for a jaw that lost its piece, never "empty" for one that holds it.)
      None       a stop of the runner's own move (Session.robot_move: its jaw commands are not known here): held when the reading lies
                 between a jaw closed on nothing and the runner's release opening (12-08 joint logs: pieces held at -2.6 to +2.4 deg,
                 the runner's releases and transits at 7.3 to 11.2, its misses at its close command).
    A jaw standing open (6 deg or less under --open-deg) holds nothing."""
    ses = R.ses
    if ses.driver is None:
        return None, "no jaw to read (twin)"
    deg = float(np.degrees(ses.q_now()[5]))
    if deg >= float(a.open_deg) - 6.0:
        return False, f"the jaw stands open ({deg:.1f} deg)"
    if close_deg is not None:
        held, why = grasp_check(a, ses, dict(close_deg=float(close_deg)))
        return held, f"{why} ({deg:.1f} against {float(close_deg):.1f} deg)"
    held = -6.0 < deg < 7.0
    return held, f"the jaw reads {deg:.1f} deg: {'a piece may be in it' if held else 'closed on nothing' if deg <= -6.0 else 'open'}"

def hop(a, R, board, square, to=None, *, P, prior=None, drop=None, from_here=False, live=False, log_name="loop_log.json", crowd=False, z_tall=0.0,
        place_shift=None, note=None, read_sq=None):
    """ONE piece with the wrist loop: from `square` (believed at `prior`, board frame, m; default the square's centre) to the square
    `to`; or, with drop = dict(xy: the planner's scene frame, z: the table there in the board frame), onto the table beside the
    board (a captured piece). The body of `pick` and `dry`, and play_loop.py's unit.
      board      the position before the hop (the planner's hovers avoid its pieces)
      P          the piece's numbers: h, z_g, r_g, r_pad (m), open_deg, close_deg
      from_here  the arm stands over the board after another hop: no trip by the ready pose
      live       the jaw is commanded (the real arm)
      crowd      a full board: the jaw's heading at the pick and its opening at the release are chosen against the neighbours in
                 the runner's twin (RealWorld.orient_clear, release_deg). A piece with nothing within 2.3 squares goes as before.
      z_tall     the tallest other piece on the board (m): the carry goes high enough for the held piece's base to pass 15 mm over it
      place_shift  board frame (m): the place aims this far from the centre of `to` (play_loop's adjustment: minus where the piece
                 landed off the centre the time before, 2026-12-08)
      read_sq    how far from `prior` the wrist reads the piece's own letter, in squares (default 0.5; play_loop's fix_misplaced: 0.75,
                 for a piece the board cameras read on a square it stands at the edge of, 2026-12-16)
    Never exits and never parks the arm: after a stop the arm stands lifted over the place of the stop.
    -> dict(ok, stage, why, board (after), post, error). stage, the last one begun: hover, pick (nothing touched yet), closed, lifted,
    carry, place (the piece is in the jaw), released, done."""
    import chess
    from real.session import PlanFailed
    ses, w, per, hinge, scene_xy = R.ses, R.w, R.per, R.hinge, R.scene_xy
    pc = board.piece_at(chess.parse_square(square))
    letter = pc.symbol().upper()
    prior = square_xy(square, w.s, hinge) if prior is None else np.asarray(prior, float)
    h, z_g = P["h"], P["z_g"]
    if R.ideal:
        per.h = h
    ctrl = make_ctrl(a, R, P)
    if read_sq is not None:
        ctrl.read_sq = float(read_sq)
    # 2026-12-16 (user at the rig, game1216l: "if the piece has been moved, it's not checking that position ... it needs to find the
    # rook"): the pick's looks search for the piece's own letter out to CL_FIND_SQ squares (default 1.5) around `prior`, taken only
    # nearer `prior` than every other piece's square (perceive.piece); and after a missed grasp of this move (a retry here, or
    # play_loop's a.missed_before on a later try) a piece seen nowhere stops the hop instead of a blind close on its old spot
    find_sq = float(os.environ.get("CL_FIND_SQ", "1.5"))
    ctrl.find_others = [square_xy(chess.square_name(s_), w.s, hinge) for s_ in board.piece_map() if chess.square_name(s_) != square]
    ctrl.after_miss = bool(getattr(a, "missed_before", False))
    board2 = board.copy()                   # the board as the planner should see it at the end
    res = {"square": square, "to": to, "ok": False, "stage": "hover", "why": None, "board": board, "post": None, "error": None}

    def tell(ev):
        """note= (play_loop.py, 2026-12-10: Mike's [robot] notes): 'held' / 'regrasp' / 'missed' at the grasp check, 'released'.
        Never stops the hop."""
        if note is not None:
            try:
                note(ev)
            except Exception:  # noqa: BLE001
                pass
    if not from_here and os.environ.get("CL_DIRECT_HOVER") != "1":
        ses.go_ready(board)              # CL_DIRECT_HOVER=1 (USER 2026-12-16): Session.hover_squares goes straight from the rest, or goes by the ready pose itself
    sag = lambda xy: a.sag_mm / 1000 * (float(np.linalg.norm(np.asarray(xy, float)[:2] - w.base_B[:2])) / 0.436) ** 2   # noqa: E731
    ctrl.dz0 = sag(prior)
    if a.sag_mm:
        print(f"expected sag: {sag(prior) * 1000:.0f} mm over {square}" + (f", {sag(square_xy(to, w.s, hinge)) * 1000:.0f} mm over {to}" if to else "")
              + "; the hover, the lift and the carry are commanded that much higher")
    try:
        if from_here:                       # after another hop: from where that hop's last jog was commanded (hover_checked, 12-08)
            hover_checked(R, board, square, scene_xy(prior), max(0.092, h + 0.035) + sag(prior))
        else:
            ses.hover_squares(board, [square], max(0.092, h + 0.035) + sag(prior), xy={square: scene_xy(prior)}, from_here=from_here)
    except PlanFailed as e:
        res["why"] = f"no hover over {square}: {e}"
        return res
    w.last_plan_end = None                  # the runner moved the arm: a command of an earlier hop is not this pose's (jaw_here would go back to it)
    if callable(drop):                      # asked now: the twin stands on `board` (its table slots as that position leaves them)
        drop = drop()
        if drop is None:
            res["why"] = "no free table slot the arm can reach"
            return res
    names = lambda sqs: [ses.twin.player.sq2name[s_] for s_ in sqs if s_ in ses.twin.player.sq2name]       # noqa: E731
    w.nb = None
    if crowd:
        nbs = names(near_squares(board, square))
        if nbs:
            # the openings: the full one, then the moving pad 9 and 6 mm from the piece (the fixed pad stands 9 mm from it)
            side = P["r_g"] + 0.009 + (P.get("r_pad") or P["r_g"])
            jaws = [float(P["open_deg"])] + [g for g in (gap_deg(side + 0.009), gap_deg(side + 0.006)) if g < P["open_deg"] - 1.0]
            w.nb = dict(names=nbs, jaws=jaws, min=getattr(a, "nb_min_mm", 2.5) / 1000, want=getattr(a, "nb_want_mm", 5.0) / 1000)
        if crowd and to is not None:
            # what the destination leaves for a grasp of a given tilt (RealWorld.orient_clear asks before it chooses): the release
            # clearance there; none where the arm cannot hold that tilt at the destination (the piece would be set down leaning)
            dest0, nb_to = square_xy(to, w.s, hinge) + (0.0 if place_shift is None else np.asarray(place_shift, float)), names(near_squares(board, to, skip=(square,)))
            wide = 2 * (P.get("r_pad") or P["r_g"])
            rel_jaws = [float(P["open_deg"])] + [g for g in (gap_deg(wide + 0.014), gap_deg(wide + 0.009)) if g < P["open_deg"] - 1.0]
            want = getattr(a, "nb_want_mm", 5.0) / 1000

            z_top = max(0.092, z_g + 0.07, (z_g + z_tall + getattr(a, "carry_over_mm", 15.0) / 1000) if z_tall else 0.0)

            def place_fn(tilt, rel):
                best, _ = w.place_options(dest0, z_g + 0.001, z_top, (tilt, rel), nb_to, rel_jaws, want)
                if best is None or abs(best[1] - tilt) > 4.5:      # the arm cannot hold this tilt there: the piece would be set down leaning
                    return -1.0
                return best[0]

            if w.nb is None:
                w.nb = dict(names=[], jaws=[float(P["open_deg"])], min=getattr(a, "nb_min_mm", 2.5) / 1000, want=want)
            w.nb["place"] = place_fn
    if live:
        jr = w.jaw_here(P["open_deg"], skip_within_deg=1.5)       # (CL_JAW_OPEN_SKIP=0: always ramp)
        w.record({"tag": "jaw_open", "t": round(time.time(), 3), "deg_cmd": P["open_deg"], "deg_read": round(float(np.degrees(ses.q_now()[5])), 2), **(jr or {})})
    w.start()
    ctrl.recenter_m = getattr(a, "recenter_mm", 0.0) / 1000
    if letter in str(getattr(a, "nadir_tall", "") or "").upper():
        # 2026-12-08: a tall piece read from the hover's side view lands off along the view (a bishop 5.8 mm on d6, missed): read it
        # from above as well (nadir_look) and take the mean of the two views; the gate is wide, the side view is the suspect one here
        ctrl.c.nadir_look, ctrl.c.fuse_views, ctrl.c.view_gate = True, True, 0.012
    pk = grasp = None

    def grasp_part():
        """The pick, the close and the lift (with the grasp check's retries), then finish()."""
        nonlocal prior, pk, grasp
        for attempt in range(1 + (getattr(a, "grasp_retries", 0) if live else 0)):
            if attempt:                     # a retry: the jaw opens over the square, the pick starts again from a hover over the piece
                w.jaw_here(P["open_deg"])
                w.record({"tag": "jaw_open", "t": round(time.time(), 3), "deg_cmd": P["open_deg"],
                          "deg_read": round(float(np.degrees(ses.q_now()[5])), 2), "retry": attempt})
            res["stage"] = "pick"
            ctrl.after_miss = ctrl.after_miss or attempt > 0
            ctrl.find_sq = find_sq          # the pick's looks only (the look after the release keeps its own search)
            n_log = len(ctrl.log)
            try:
                pk = ctrl.pick(prior, letter, h, z_g, mode="loop", r_g=P["r_g"], r_pad=P.get("r_pad"))
            finally:
                ctrl.find_sq = 0.0
            far = [r_ for r_ in ctrl.log[n_log:] if r_.get("piece_found_far_sq")]
            if far:
                print(f"pick: the {letter} was found {far[0]['piece_found_far_sq']:g} square from where it was expected "
                      f"(the wide search, CL_FIND_SQ {find_sq:g}): the hover went over it")
            print(f"pick: piece at {np.round(pk['piece_est'] * 1000, 1).tolist()} mm, v in the jaw {pk['v_est'] * 1000:+.1f} mm"
                  + (f"; aimed {ctrl.reach_now * 1000:.1f} mm farther out than seen (reach farther, CL_REACH_MM)" if getattr(ctrl, "reach_now", 0.0) else ""))
            res["piece_xy"] = np.asarray(pk["piece_est"], float).round(5).tolist()
            res["stage"] = "closed"
            if live:
                jr = w.jaw_here(P["close_deg"])
                w.record({"tag": "jaw_close", "t": round(time.time(), 3), "deg_cmd": P["close_deg"], "deg_read": round(float(np.degrees(ses.q_now()[5])), 2),
                          "q": np.round(np.asarray(ses.q_now(), float), 5).tolist(), **(jr or {})})
                res["jaw_deg"] = round(float(np.degrees(ses.q_now()[5])), 2)
                try:                    # 2026-12-17: the frame of the shut jaw, before the lift (never stops the pick)
                    w.closed_frame(piece_est_mm=(np.asarray(ctrl.piece_est, float) * 1000).round(2).tolist(), jaw_deg=res["jaw_deg"], letter=letter)
                except Exception:  # noqa: BLE001
                    pass
                print(f"jaw closed: commanded {P['close_deg']:.1f} deg, reads {np.degrees(ses.q_now()[5]):.1f} deg"
                      + ("" if jr is None else f"; the arm joints moved {np.abs(jr['arm_moved_deg']).max():.2f} deg while it closed"))
                held_at = float(np.degrees(ses.q_now()[5]))
                if a.jaw_ease_deg > 0 and held_at - P["close_deg"] >= a.held_deg + 1.0:
                    # 12-08 (the c7 pawn: the gripper's overload flag, Status 0x20, during the lift; LeRobot gives the gripper Overload_Torque
                    # 25 % for 2 s and the close held 4 deg of squeeze): hold the piece a few deg past where it stopped the jaw, as the runner does
                    w.jaw_here(held_at - a.jaw_ease_deg, seconds=0.3)
                    Pc = dict(P, close_deg=held_at - a.jaw_ease_deg)
                    print(f"jaw eased to {Pc['close_deg']:.1f} deg ({a.jaw_ease_deg:g} deg past the piece), reads {np.degrees(ses.q_now()[5]):.1f} deg")
                else:
                    Pc = P
                res["close_deg"] = float(Pc["close_deg"])  # the jaw's hold command (play_loop's jaw test after a stop, 12-08)
                if a.jaw_gap_cal:
                    (d0, g0), (d1, g1) = [tuple(float(v) for v in s.split(":")) for s in a.jaw_gap_cal.split(",")]
                    deg = float(np.degrees(ses.q_now()[5]))
                    ctrl.gap_held = (g0 + (g1 - g0) * (deg - d0) / (d1 - d0)) / 1000
                    print(f"jaw stopped at {deg:.1f} deg: gap {ctrl.gap_held * 1000:.1f} mm (the piece axis {ctrl.gap_held * 500:.1f} mm from the fixed pad)")
                    d = ctrl.reclose_shift(ctrl.gap_held) if a.close_twice else None
                    if d is not None:                       # close twice (controller.reclose_shift)
                        w.jaw_here(P["open_deg"])
                        ctrl.shift_gentle(d)
                        w.jaw_here(P["close_deg"])
                        deg = float(np.degrees(ses.q_now()[5]))
                        ctrl.gap_held = (g0 + (g1 - g0) * (deg - d0) / (d1 - d0)) / 1000
                        print(f"closed twice after a {np.linalg.norm(d) * 1000:.1f} mm step toward the piece: gap {ctrl.gap_held * 1000:.1f} mm")
            grasp = w.grasp_orientation()
            w.move_tcp(ctrl.cmd_xy, pk["z_hover"] + ctrl.cmd_dz)      # + the height correction the pick ended with: a true lift
            res["stage"] = "lifted"
            if not live or not getattr(a, "grasp_retries", 0):
                break
            held, why = grasp_check(a, ses, Pc if live else P)
            res.setdefault("grasp_checks", []).append(dict(held=held, why=why))
            # USER 2026-12-16 ("When the robot fails to grasp a piece, it should re-evaluate the global board positioning first"):
            # play_loop sets a.miss_home_first: the miss ends the hop at once; the arm goes home and the board cameras re-check the board
            home_first = getattr(a, "miss_home_first", False) and attempt < a.grasp_retries
            last = attempt >= a.grasp_retries or home_first
            print(f"grasp check: {'held' if held else 'MISSED'}: {why}"
                  + ("" if held else ("; home first: the board cameras re-check the board before it is taken again" if home_first else
                                      "; no retries left" if last else f"; opening and taking it again (retry {attempt + 1} of {a.grasp_retries})")))
            tell("held" if held else ("missed" if last else "regrasp"))
            if held:
                break
            if letter == "N":
                # back down to where the jaw closed before it opens: a knight held by its head after all (the jaw then closes almost to
                # the command) is set down where it stood, not dropped from the lift
                w.move_tcp(ctrl.cmd_xy, ctrl.z_g + ctrl.cmd_dz)
                w.jaw_here(P["open_deg"])
                w.move_tcp(ctrl.cmd_xy, pk["z_hover"] + ctrl.cmd_dz)
            else:
                # 12-08: any other piece the jaw says it missed is not in the jaw; opening it back down at the grasp height swung the
                # moving jaw into the pawn standing beside it (d7, d5 knocked over). Open where the arm is, lifted clear of the board
                w.jaw_here(P["open_deg"])
            if last:                            # nothing in the jaw: stop before the carry (play_loop hands the move to the planner)
                res["stage"] = "pick"
                raise LoopAbort(f"the grasp missed {attempt + 1} times ({why})")
            prior = np.asarray(pk["piece_est"], float)     # the next hover stands over where the piece was read, not the square's centre
        board2.remove_piece_at(chess.parse_square(square))
        finish()

    def finish():
        """From the lift on, the piece in the jaw: the carry, the place, the release (and the look after it). Every way here starts with
        a straight lift (lift_clear, RealWorld.carry, the runner's hover from where the arm stands), so it may begin wherever a stop
        left the held piece: it is also a stopped hop's continuation (res["resume"]: play_loop's retry, 2026-12-08)."""
        over = (z_g + z_tall + getattr(a, "carry_over_mm", 15.0) / 1000) if z_tall else 0.0     # the held piece's base over the tallest piece on the board
        if drop is not None:
            # a captured piece: the planner's hover over the table point, straight down, open, straight up. No vision there: the
            # height is the table's from the model plus what the pick's looks said the arm hangs low (0 to 15 mm), base 5 mm up.
            z_c = max(0.092, z_g + 0.07, over) + sag(prior)
            res["stage"] = "carry"
            w.lift_clear(z_c)                    # straight up first: the planner's way starts at the height the held piece needs
            hover_checked(R, board2, "table", drop["xy"], z_c, z_g + z_tall + 0.004)
            w.start()
            if drop.get("high"):
                # USER 2026-12-20: "Just drop them from a relatively high height anywhere in the box" (play_loop CL_BOX_DROP=1): the jaw
                # opens wide right here, at the carry height over the slot; no turn, no set-down
                res["stage"] = "place"
                if live:
                    w.jaw_here(float(P["open_deg"]))
                    w.record({"tag": "jaw_release", "t": round(time.time(), 3), "deg_cmd": float(P["open_deg"]), "deg_read": round(float(np.degrees(ses.q_now()[5])), 2)})
                res["stage"] = "released"
                tell("released")
                print(f"dropped into the box over {np.round(np.asarray(drop['xy'], float) * 1000).tolist()} mm (the planner's frame), slot {drop.get('idx')}: TCP "
                      f"{z_c * 1000:.0f} mm over the board top, the piece's base {(z_c - z_g - drop['z']) * 1000:.0f} mm over the box floor")
                res.update(ok=True, stage="done", board=board2)
                return res
            if drop.get("yaw") is not None:          # 2026-12-20: the slot's own jaw heading (fix1220/slots: its clearances were checked at it)
                turn_for_drop(R, float(drop["yaw"]))
            z_d = drop["z"] + z_g + 0.005 + float(np.clip(ctrl.cmd_dz, 0.0, 0.015))
            res["stage"] = "place"
            w.set_down(z_d)
            q_sd = np.asarray(ses.q_now(), float)    # the joints the piece is let go at (the log line below: for clearance checks)
            od = float(P["open_deg"])
            if drop.get("rel_extra") is not None:    # 2026-12-20: open the moving pad only rel_extra past the piece (the box's slots are packed for it)
                od = min(od, gap_deg(2 * (P.get("r_pad") or P["r_g"]) + float(drop["rel_extra"])))
            if live:
                w.jaw_here(od)
                w.record({"tag": "jaw_release", "t": round(time.time(), 3), "deg_cmd": od, "deg_read": round(float(np.degrees(ses.q_now()[5])), 2)})
            res["stage"] = "released"
            tell("released")
            w.set_down(z_c)
            hd_ = float(np.degrees(ses.twin.kin.tilt_yaw_deg(np.asarray(ses.q_now(), float)[:5])[1])) % 360
            print(f"set down on the table at {np.round(np.asarray(drop['xy'], float) * 1000).tolist()} mm (the planner's frame), TCP {z_d * 1000:.0f} mm over the board top"
                  f", slot {drop.get('idx')}, jaw heading {hd_:.0f} deg, release {od:.1f} deg, joints at the set-down {np.round(q_sd, 5).tolist()}")
            res.update(ok=True, stage="done", board=board2)
            return res
        dest = square_xy(to, w.s, hinge) + (0.0 if place_shift is None else np.asarray(place_shift, float))
        z_c = max(0.092, z_g + 0.07, over) + max(sag(prior), sag(dest))
        res["stage"] = "carry"
        # (the short carry measures from where the grasp point stands: the grasp bias and the loop's corrections put it up to 8 mm
        # from the square's centre, and a knight's move of 94 mm then read 101 against carry's 100 mm limit: twin, 2026-12-08)
        if a.decisive and max(np.linalg.norm(dest - prior), np.linalg.norm(dest - w.tcp_B()[:2, 3])) < 0.095:
            w.carry(dest, z_c)
        else:
            if z_tall:
                w.lift_clear(z_c)                # straight up first: the planner's way starts at the height the held piece needs
                hover_checked(R, board2, to, scene_xy(dest), z_c, z_g + z_tall + 0.004)
            else:
                ses.hover_squares(board2, [to], z_c, xy={to: scene_xy(dest)}, from_here=True)
            w.start()
            ctrl.reseed()
        # the runner's hover put ITS TCP over the square; the place's first move brings the grasp point there, one grasp offset
        # away (as the pick's first move does). Without this a piece wider than the old set's stopped the place: pad radius 10 mm
        # -> an 11 mm step against the 8 mm limit, with the piece in the jaw (twin, 2026-12-05).
        w.first_after_offset = True
        ctrl.dz0 = sag(dest)
        res["stage"] = "place"
        od = P["open_deg"]
        if crowd:
            # the orientation the piece stands upright in, and the release opening its neighbours leave room for
            wide = 2 * (P.get("r_pad") or P["r_g"])
            jaws = [float(od)] + [g for g in (gap_deg(wide + 0.014), gap_deg(wide + 0.009)) if g < od - 1.0]
            od, cl, turned = w.orient_place(dest, z_g + 0.001 + ctrl.dz0, z_c, grasp, names(near_squares(board2, to, skip=(square,))), jaws,
                                            getattr(a, "nb_min_mm", 2.5) / 1000, getattr(a, "nb_want_mm", 5.0) / 1000)
            res["release"] = dict(deg=round(od, 1), clear_mm=None if cl is None else round(cl * 1000, 1))
            if turned:
                ctrl.reseed()
        pl = ctrl.place(dest, z_g, pk["v_est"], mode="loop")
        if live:
            w.jaw_here(od)
            w.record({"tag": "jaw_release", "t": round(time.time(), 3), "deg_cmd": od, "deg_read": round(float(np.degrees(ses.q_now()[5])), 2)})
        res["stage"] = "released"
        tell("released")
        post = ctrl.post_look(dest, pl["z_carry"])
        print("post-release look:", post)
        board2.set_piece_at(chess.parse_square(to), pc)
        res.update(ok=True, stage="done", board=board2, post=post)

    def guarded(part):
        res.pop("resume", None)
        res["error"] = res["why"] = None    # a continuation starts clean (the stop before it is in play_loop's row)
        try:
            part()
        except LoopAbort as e:
            held = res["stage"] in ("closed", "lifted", "carry", "place")
            print(f"loop stopped: {e}; lifting straight up" + ("" if log_name != "loop_log.json" else ", then the runner parks the arm")
                  + (" (the jaw may hold the piece: support it)" if ctrl.held or held else ""))
            res["why"] = str(e)
            w.lift_clear(max(0.092, h + 0.035) + sag(prior))
            if pk is not None and held:
                # 2026-12-10 (play_loop: "auto retry" every failed move): the piece may be in the jaw; the retry carries it on from
                # here (the carry and the place again, from a straight lift), as after a safety stop
                res["resume"] = lambda: guarded(finish)
        except Exception as e:
            # anything else (a bug of the loop's own: the third real pick died in the frame annotation and left the arm in the air
            # over e4 with the torque on): lift and let the runner park the arm. NOT after a safety stop of the runner's: the arm holds.
            import traceback
            traceback.print_exc()
            res["error"], res["why"] = e, f"{type(e).__name__}: {e}"
            if type(e).__name__ in ("SafetyAbort", "EStopped", "EStop") or os.path.exists("ESTOP"):
                # 2026-12-08 (stockfish13: a refused carry with the c4 pawn in the jaw, then play_loop's retry started the move over and
                # hovered to pick that pawn again): the stop goes up with what the hop had done (e.hop_res = res: its stage, the jaw's
                # hold command) and, the piece in the jaw, how to go on from where the arm holds it (res["resume"]: the carry and the
                # place again, from a straight lift). Nothing here moves the arm; play_loop decides (never after an e-stop).
                if "nothing was moved" not in str(e):
                    w.last_plan_end = None       # the replayer stopped the arm on its way: the last plan's end is not its goal any more
                if pk is not None and res["stage"] in ("closed", "lifted", "carry", "place"):
                    res["resume"] = lambda: guarded(finish)
                e.hop_res = res
                raise
            print(f"loop failed ({type(e).__name__}); lifting straight up"
                  + (" (the jaw may hold the piece: support it)" if ctrl.held or res["stage"] in ("closed", "lifted", "carry", "place") else ""))
            try:
                w.lift_clear(max(0.092, h + 0.035) + sag(prior))
            except Exception:
                traceback.print_exc()
        finally:
            w.nb = None
            json.dump(ctrl.log, open(os.path.join(R.out, log_name), "w"), indent=1, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x))
            print(f"{len(ctrl.log)} looks, {ctrl.fails} without a board pose; frames and log in {R.out}")
        return res

    return guarded(grasp_part)


def main():
    from real.cli import build, common       # the runner's own session builder: config, board model, driver, cameras, recorder
    runner_model_name()
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("dry", "check", "pick"):
        p = sub.add_parser(name)
        common(p)
        loop_args(p)
    a = ap.parse_args()
    if a.cmd == "pick" and not (a.execute and a.i_am_at_the_robot):
        sys.exit("pick moves the real arm: add --execute --i-am-at-the-robot (and be there, hand on the power switch)")
    if a.cmd == "check" and a.execute:
        sys.exit("check is read-only: use --hover (connects, never descends; this command moves nothing at all)")
    if a.cmd == "dry" and (a.execute or a.hover):
        sys.exit("dry never touches the hardware")
    if a.cmd == "check" and a.hover and a.go_hover and not a.i_am_at_the_robot:
        sys.exit("check --go-hover moves the real arm (above the board only): add --i-am-at-the-robot (and be there)")
    if getattr(a, "register", False) and a.a1 not in ("dark", "light"):
        sys.exit("--register needs --a1 dark|light (the colour of square a1: it tells one-square slips apart)")
    if a.ideal and (a.cmd == "pick" or a.hover or a.execute):
        sys.exit("--ideal is for runs without the arm (dry, or check without --hover)")
    if a.cmd == "pick" and (a.open_deg is None or a.close_deg is None):     # asked before anything connects or moves
        sys.exit("pick needs --open-deg and --close-deg (the jaw angles of the push grasp for this piece)")
    if a.cmd != "check" and a.radius_mm is None:
        sys.exit("give --radius-mm: the piece's radius at the grasp height (calipers); the loop aims the grasp point "
                 "radius + 9 mm from the TCP, as the runner's planner does")
    import chess
    ses = build(a)
    try:
        R = rig(a, ses)
        w, hinge, out = R.w, R.hinge, R.out
        board = chess.Board(a.fen)
        if a.cmd == "check":
            print(f"board frame: square {w.s * 1000:.2f} mm, hinge gap {hinge * 1000:.1f} mm")
            print("camera -> TCP (mm):", np.round(w.T_cam_tcp[:3, 3] * 1000, 1).tolist())
            check(a, ses, w, R.per, board, hinge, R.scene_xy, out)
            return
        pc = board.piece_at(chess.parse_square(a.square))
        if pc is None:
            sys.exit(f"no piece on {a.square} in {a.fen}")
        typ = chess.piece_name(pc.piece_type)
        h = ses._piece_h(typ) if a.piece_mm is None else a.piece_mm / 1000
        z_g = grasp_height(ses, typ, a.grasp_mm)
        print(f"board frame: square {w.s * 1000:.2f} mm, hinge gap {hinge * 1000:.1f} mm; {typ} on {a.square}: height {h * 1000:.1f} mm, "
              f"grasp at {z_g * 1000:.1f} mm")
        print("camera -> TCP (mm):", np.round(w.T_cam_tcp[:3, 3] * 1000, 1).tolist())
        res = hop(a, R, board, a.square, a.to, live=a.cmd == "pick",
                  prior=None if a.xy_mm is None else np.array([float(v) for v in a.xy_mm.split(",")]) / 1000,
                  P=dict(h=h, z_g=z_g, r_g=a.radius_mm / 1000, r_pad=None if a.pad_radius_mm is None else a.pad_radius_mm / 1000,
                         open_deg=a.open_deg, close_deg=a.close_deg))
        if res["stage"] == "hover" and not res["ok"]:
            sys.exit(res["why"])
        ses.finish(res["board"])
        if res["error"] is not None:
            sys.exit(1)
    finally:
        ses.close()


if __name__ == "__main__":
    main()
