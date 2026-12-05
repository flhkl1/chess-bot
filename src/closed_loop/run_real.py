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
from real_world import LoopAbort, RealWorld  # noqa: E402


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


def main():
    from real.cli import build, common       # the runner's own session builder: config, board model, driver, cameras, recorder
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("dry", "check", "pick"):
        p = sub.add_parser(name)
        common(p)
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
        p.add_argument("--i-am-at-the-robot", action="store_true")
    a = ap.parse_args()
    if a.cmd == "pick" and not (a.execute and a.i_am_at_the_robot):
        sys.exit("pick moves the real arm: add --execute --i-am-at-the-robot (and be there, hand on the power switch)")
    if a.cmd == "check" and a.execute:
        sys.exit("check is read-only: use --hover (connects, never descends; this command moves nothing at all)")
    if a.cmd == "dry" and (a.execute or a.hover):
        sys.exit("dry never touches the hardware")
    if a.cmd == "check" and a.hover and a.go_hover and not a.i_am_at_the_robot:
        sys.exit("check --go-hover moves the real arm (above the board only): add --i-am-at-the-robot (and be there)")
    if a.ideal and a.cmd != "dry":
        sys.exit("--ideal is for dry only")
    if a.cmd == "pick" and (a.open_deg is None or a.close_deg is None):     # asked before anything connects or moves
        sys.exit("pick needs --open-deg and --close-deg (the jaw angles of the push grasp for this piece)")
    if a.cmd != "check" and a.radius_mm is None:
        sys.exit("give --radius-mm: the piece's radius at the grasp height (calipers); the loop aims the grasp point "
                 "radius + 9 mm from the TCP, as the runner's planner does")
    import chess
    ses = build(a)
    try:
        if ses.driver is None:                  # no hardware (dry, or check without --hover): a still frame is the wrist camera
            if not a.frame and not a.ideal:
                sys.exit("without the arm give --frame (a wrist frame to look at)" + (" or --ideal (no vision: the whole flow on "
                         "the twin)" if a.cmd == "dry" else "; with the arm add --hover"))
            ses.rig = {"wrist": StillCamera(a.frame)}
            if ses.wrist_K is None:
                d = json.load(open(ses.cfg.setup.get("wrist_intrinsics", "calib/camera_intrinsics_wrist.json")))
                ses.wrist_K = np.array(d["K"], float)
        out = a.out or (str(ses.rec.dir / "closed_loop") if ses.rec is not None else "runs/closed_loop_dry")
        w = RealWorld(ses, a.board_model or ses.cfg.board_model, out, max_step_mm=a.max_step_mm, max_total_mm=a.max_total_mm)
        a.square_m = w.s
        if a.jaw_mesh:
            w.use_jaw_mesh(a.jaw_mesh)
        hinge = float(getattr(ses.twin.L, "hinge_gap", 0.0) or 0.0)
        ideal = a.cmd == "dry" and a.ideal
        per = IdealPerception(w.K, w.s, hinge) if ideal else perception(a, w.K, hinge)
        board = chess.Board(a.fen)
        pc = board.piece_at(chess.parse_square(a.square))
        if pc is None:
            sys.exit(f"no piece on {a.square} in {a.fen}")
        typ, letter = chess.piece_name(pc.piece_type), pc.symbol().upper()
        prior = square_xy(a.square, w.s, hinge) if a.xy_mm is None else np.array([float(v) for v in a.xy_mm.split(",")]) / 1000
        h = ses._piece_h(typ)
        if ideal:
            per.h = h
        z_g = grasp_height(ses, typ, a.grasp_mm)
        print(f"board frame: square {w.s * 1000:.2f} mm, hinge gap {hinge * 1000:.1f} mm; {typ} on {a.square}: height {h * 1000:.1f} mm, "
              f"grasp at {z_g * 1000:.1f} mm")
        scene_xy = lambda xy: ses.to_scene((w.T_RB @ np.r_[xy, 0.0, 1.0])[:3])[:2]       # noqa: E731  B -> the planner's scene frame
        print("camera -> TCP (mm):", np.round(w.T_cam_tcp[:3, 3] * 1000, 1).tolist())
        if a.cmd == "check":
            if a.go_hover:                      # the runner's own hover, as hover-test and pick do it: never descends
                ses.go_ready(board)
                ses.hover_squares(board, [a.square], max(0.092, h + 0.035), xy={a.square: scene_xy(prior)})
                time.sleep(0.5)
            img = w.frame("check")
            pred = w.cam_prior()
            bp = per.board_pose(img, pred, trusted=False)
            if bp["ok"]:
                T_fk = inv(w.T_RB) @ w.T_R_tcp(np.asarray(ses.q_now(), float)[:5])
                T_v = bp["T"] @ w.T_cam_tcp
                d = (T_v[:3, 3] - T_fk[:3, 3]) * 1000
                print(f"board pose from {bp['n']} corners, {bp['rms_px']:.2f} px rms; camera FK vs vision "
                      f"{np.linalg.norm(pred[:3, 3] - bp['T'][:3, 3]) * 1000:.1f} mm")
                print("TCP in the board frame, FK    (mm):", np.round(T_fk[:3, 3] * 1000, 1).tolist())
                print("TCP in the board frame, vision(mm):", np.round(T_v[:3, 3] * 1000, 1).tolist())
                print("vision - FK (mm):", np.round(d, 1).tolist(), f"= {np.linalg.norm(d[:2]):.1f} mm sideways (pick refuses a first "
                      f"step over {a.max_step_mm:.0f} mm: --max-step-mm)")
            else:
                print(f"no board pose: {bp.get('why')} (the frame is in {out})")
            if a.go_hover:
                ses.finish(board)
            return
        ctrl = WristServo(w, per, w.K, LoopConfig(close_margin=a.close_margin_mm / 1000, step_in=a.close_margin_mm < 9.0,
                                                nadir_look=not a.no_nadir_look, edge_look=not a.no_edge_look,
                                                view_bias=a.view_bias_mm / 1000, place_upright=a.place_upright,
                                                release_back=0.0, read_gate=a.read_gate_mm / 1000, gentle_clear=0.0,
                                                seat_span=a.seat_span_mm / 1000,
                                                step_narrow=False), RobotState())
        board2 = board.copy()                   # the board as the planner should see it at the end
        ses.go_ready(board)
        ses.hover_squares(board, [a.square], max(0.092, h + 0.035), xy={a.square: scene_xy(prior)})
        if a.cmd == "pick":
            ses.set_jaw_here(a.open_deg)
        w.start()
        try:
            pk = ctrl.pick(prior, letter, h, z_g, mode="loop", r_g=a.radius_mm / 1000,
                           r_pad=None if a.pad_radius_mm is None else a.pad_radius_mm / 1000)
            print(f"pick: piece at {np.round(pk['piece_est'] * 1000, 1).tolist()} mm, v in the jaw {pk['v_est'] * 1000:+.1f} mm")
            if a.cmd == "pick":
                ses.set_jaw_here(a.close_deg)
                if a.jaw_gap_cal:
                    (d0, g0), (d1, g1) = [tuple(float(v) for v in s.split(":")) for s in a.jaw_gap_cal.split(",")]
                    deg = float(np.degrees(ses.q_now()[5]))
                    ctrl.gap_held = (g0 + (g1 - g0) * (deg - d0) / (d1 - d0)) / 1000
                    print(f"jaw stopped at {deg:.1f} deg: gap {ctrl.gap_held * 1000:.1f} mm (the piece axis {ctrl.gap_held * 500:.1f} mm from the fixed pad)")
                    d = ctrl.reclose_shift(ctrl.gap_held) if a.close_twice else None
                    if d is not None:                       # close twice (controller.reclose_shift)
                        ses.set_jaw_here(a.open_deg)
                        ctrl.shift_gentle(d)
                        ses.set_jaw_here(a.close_deg)
                        deg = float(np.degrees(ses.q_now()[5]))
                        ctrl.gap_held = (g0 + (g1 - g0) * (deg - d0) / (d1 - d0)) / 1000
                        print(f"closed twice after a {np.linalg.norm(d) * 1000:.1f} mm step toward the piece: gap {ctrl.gap_held * 1000:.1f} mm")
            w.move_tcp(ctrl.cmd_xy, pk["z_hover"])
            dest = square_xy(a.to, w.s, hinge)
            board2.remove_piece_at(chess.parse_square(a.square))
            ses.hover_squares(board2, [a.to], max(0.092, z_g + 0.07), xy={a.to: scene_xy(dest)}, from_here=True)
            w.start()
            pl = ctrl.place(dest, z_g, pk["v_est"], mode="loop")
            if a.cmd == "pick":
                ses.set_jaw_here(a.open_deg)
            post = ctrl.post_look(dest, pl["z_carry"])
            print("post-release look:", post)
            board2.set_piece_at(chess.parse_square(a.to), pc)
        except LoopAbort as e:
            print(f"loop stopped: {e}; lifting straight up, then the runner parks the arm"
                  + (" (the jaw may hold the piece: support it)" if ctrl.held else ""))
            w.lift_clear(max(0.092, h + 0.035))
            board2 = board
        finally:
            json.dump(ctrl.log, open(os.path.join(out, "loop_log.json"), "w"), indent=1, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x))
            print(f"{len(ctrl.log)} looks, {ctrl.fails} without a board pose; frames and log in {out}")
        ses.finish(board2)
    finally:
        ses.close()


if __name__ == "__main__":
    main()
