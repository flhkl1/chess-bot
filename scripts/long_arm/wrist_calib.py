#!/usr/bin/env python3
"""Repeatable wrist camera-to-arm calibration and a session-start check for the long arm (#602, Yuan's request on #439).

The wrist camera rides on the gripper; the chain "joints -> twin FK -> T_gripper_cam -> pixel" must put the board's lattice corners where the
camera sees them, or every wrist look (the closed loop's reads, the grasp aim) is off by the same amount. Three steps:

  collect   the arm visits FIXED poses over the board (squares x TCP heights x wrist turns, the runner's own collision-checked hover and
            TCP jog; the same walk as scripts/long_arm/overnight/cal_looks.py) and keeps one wrist frame + the measured joints at each.
            Frames and looks.json stay on the robot PC (default ~/wrist_calib_runs/<time>/, refused inside the repo): NEVER commit them.
  fit       finds the lattice corners in the frames (real/wrist_board.WristBoard.look: coarse color match, then sub-pixel X-corners)
            and fits the camera's rotation + translation in its own frame (6 numbers: mount := mount @ [R | t]) to the corner pixels.
            Joint offsets and the board model are NOT fitted (every hover is vertical, so the board height and the mount's translation along
            the gripper axis are indistinguishable). Writes the calib file complete, with date, git SHA, n_frames and the median / max
            residual in mm and px; the previous file is kept as <file>.before_<date>.
  check     5 fixed poses, NO fitting: the residual of the calib file as it stands, PASS or FAIL, exit code 0 / 1.

Dry run (no --execute): the twin plans every pose and nothing moves; --execute is the runner's usual live flag (typed go-ahead, e-stop keys).

    scripts/long_arm/ik_py.sh scripts/long_arm/wrist_calib.py collect --config calib/ik_real_long.json            # dry run: poses reachable?
    scripts/long_arm/ik_py.sh scripts/long_arm/wrist_calib.py collect --config calib/ik_real_long.json --execute
    scripts/long_arm/ik_py.sh scripts/long_arm/wrist_calib.py fit ~/wrist_calib_runs/<time> --config calib/ik_real_long.json [--write]
    scripts/long_arm/ik_py.sh scripts/long_arm/wrist_calib.py check --config calib/ik_real_long.json --execute        # at the start of a session
    scripts/long_arm/ik_py.sh scripts/long_arm/wrist_calib.py check --frames ~/wrist_calib_runs/<time>               # re-judge saved frames
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
from real import paths  # noqa: E402,F401
from real import refine as RF  # noqa: E402
from real.boardlayout import default_board_model, load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.wrist_board import WristBoard, board_point  # noqa: E402

# ---- the fixed poses: (square, TCP hover height above the board top in mm, wrist turn in deg from the hover's heading) ----
# Heights and turns are cal_looks.py's (92 / 130 mm; 0, +90, -90: never 180, the wrist camera cable). Squares are spread over the board.
FULL_POSES = [(sq, h, t) for sq in ("b2", "g2", "d3", "e4", "d5", "e6", "b7", "g7") for h in (92, 130) for t in (0, 90, -90)]
# The check: 5 poses over ranks 3-6 (empty in the start position, and kept clear of the 81 mm queen), spread in x and y, all at 190 mm TCP height.
# Why 190 mm and not 92 / 130: at 42 mm squares the camera sees too few lattice corners from low down. Rendered in the twin (renderer offset fixed;
# the same counts on the GitHub runner and locally): the count depends on where the tilted camera looks as much as on height. Over squares c-f x ranks 3-6,
# turns 0 / +90, 170 mm gave 3-35 corners and 190 mm gave 7-37. The walk is SEQUENTIAL (each hover starts from the last pose's joints), and a +90 turn
# can make the next hover unreachable or change its view, so the order matters: the first sequence tried at 170 mm lost one pose and gave 11 corners at
# another. This one, walked in this order from the ready pose, reaches all five and finds 37, 37, 35, 22 and 25 corners (the rule needs 12 in 4 of 5).
# Turn -90 is not used: the twin cannot reach it from the hover's heading. A change to the poses, their order or the planner needs this re-measured.
# The rule (MIN_CORNERS / MIN_LOOKS) is unchanged: the poses were moved, not the threshold (Andrew, 2026-12-14: "higher poses").
CHECK_POSES = [("c4", 190, 0), ("d4", 190, 0), ("e4", 190, 90), ("e6", 190, 90), ("f5", 190, 90)]
START_FEN = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"
EMPTY_FEN = "8/8/8/8/8/8/8/8 w - - 0 1"

# ---- the PASS rule (fixed BEFORE any measurement; never tuned afterwards) ----
# A grasp must land within 2 mm of the piece center (docs/REAL_CHECK_WRIST_LOOK.md; the jaws center a pawn +-2 mm). The wrist read is one
# term of that budget, and the arm's own control the rest, so the camera chain may use at most HALF of it in the typical corner and the
# whole tolerance in the worst look. Tonight's by-hand fit (12-08) read 0.9 mm median against forward kinematics: it passes.
MEDIAN_MM_MAX = 1.0         # median over every corner of every look: |corner seen through the calib - model lattice point|, on the board plane
LOOK_MEDIAN_MM_MAX = 2.0    # the worst look's own median (one bad pose = one bad grasp region)
MIN_CORNERS = 12            # corners found per look: a wrong calib moves the corners off their predicted pixels, and they are DROPPED, not
MIN_LOOKS = 4               # reported large: too few corners is a FAIL, not a pass on what survived
FIT_MIN_LOOKS = 8


def git_sha() -> str:
    try:
        return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:  # noqa: BLE001
        return "unknown"


def rot(v):
    import cv2
    return cv2.Rodrigues(np.asarray(v, float).reshape(3, 1))[0]


def mount_delta(x) -> np.ndarray:
    """x = (rotation vector, translation in m) -> the 4x4 correction M, mount := mount @ M (fit_kinematics.py's convention)."""
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = rot(x[:3]), x[3:6]
    return M


# ---------------------------------------------------------------- collect

def walk(tw, board, specs, q, move):
    """Visit the poses in order. tw: the planner twin; q: the start joints; move(plan, lock) executes the plan (or just pretends) and returns the
    joints after it. Yields (spec, q) at every pose, and (spec, None) for one the planner cannot reach. Consecutive specs of one square and height
    share the hover; each turn is the runner's TCP jog from the hover's heading (as cal_looks.py)."""
    import chess  # noqa: F401  (board is a chess.Board)
    last_hover = None
    q_hover = p = yaw0 = None
    for spec in specs:
        sq, h, turn = spec
        if (sq, h) != last_hover:
            xy = np.asarray(tw.L.square_xy(sq), float)
            hov = tw.plan_hover(board, ["probe"], q, h / 1000.0, xy={"probe": xy})
            last_hover = (sq, h)
            if not hov.ok:
                q_hover = None
                yield spec, None
                continue
            q = move(hov, q[5])
            q_hover = q.copy()
            p = np.asarray(tw.kin.fk(q[:5])[0], float)
            yaw0 = tw.kin.tilt_yaw_deg(q[:5])[1]                       # rad
        if q_hover is None:
            yield spec, None
            continue
        if turn:
            jog = tw.plan_tcp_jog(q, p, tilt=0.0, yaw=yaw0 + np.radians(turn))
            if not jog.ok:
                yield spec, None
                continue
            q = move(jog, q[5])
        yield spec, q


def default_out_dir() -> Path:
    return Path.home() / "wrist_calib_runs" / time.strftime("%Y%m%d_%H%M%S")


def collect(s, specs, out: Path, fen: str, execute: bool, settle: float = 0.8, close: bool = True) -> list:
    """Drive the Session through the poses, grab a frame and the measured joints at each. -> looks (also in out/looks.json). close=False: the
    caller's session goes on (the session-start check); the arm ends at the runner's rest, as after any move."""
    import chess
    import cv2
    if ROOT in out.resolve().parents or out.resolve() == ROOT:
        sys.exit(f"{out} is inside the repo: wrist frames show the home and are never committed. Use a folder outside it.")
    out.mkdir(parents=True, exist_ok=True)
    board = chess.Board(fen)
    tw, looks, status = s.twin, [], "ok"

    def move(plan, lock):
        s.execute(plan, lock=lock)
        return s.q_now() if execute else np.asarray(plan.traj[-1], float)

    try:
        if not s.at_home():
            s.open_jaw_here()
        s.snap_home(board)
        s.go_ready(board)
        for spec, q in walk(tw, board, specs, s.q_now(), move):
            sq, h, turn = spec
            if q is None:
                print(f"{sq}@{h}: turn {turn:+d}: not reachable, skipped", flush=True)
                continue
            rec = {"square": sq, "height_mm": h, "turn_deg": turn}
            if execute:
                time.sleep(settle)
                qm = np.median(np.array([s.q_now() for _ in range(5)]), 0)
                name = f"look_{sq}_{h}_{turn:+d}.png"
                cv2.imwrite(str(out / name), cv2.cvtColor(s.rig["wrist"].latest(), cv2.COLOR_RGB2BGR))
                rec.update(q=[float(v) for v in qm[:5]], image=name, t=round(time.time(), 2))
                looks.append(rec)
                (out / "looks.json").write_text(json.dumps(looks, indent=1))
            else:
                rec.update(q=[float(v) for v in q[:5]])
                looks.append(rec)
            print(f"{sq}@{h} turn {turn:+d}: {'look saved' if execute else 'planned (dry run)'}", flush=True)
        s.finish(board)
    except Exception as e:  # noqa: BLE001
        status = f"{type(e).__name__}: {e}"
        raise
    finally:
        (out / "looks_status.json").write_text(json.dumps({"status": status, "n": len(looks), "execute": execute}))
        if close:
            s.close()
    return looks


# ---------------------------------------------------------------- detect, residuals, fit

def make_wb(cfg, bm=None):
    """A WristBoard on a FLAT twin (its kinematics are the real frame; the tilted board's twin works in a rotated scene), as fit_kinematics.py."""
    from real.twin import Twin
    bm = bm or load_model(cfg.board_model)
    return WristBoard(Twin(cfg, default_board_model()), cfg, bm), bm


def detect(wb, looks, frames_dir: Path, mount=None) -> list:
    """Find the lattice corners in every look's frame with the given mount (default: wb's). -> looks with 'corners' [f, r, u, v] (px, newK)."""
    import cv2
    keep = wb.mount
    if mount is not None:
        wb.mount = np.asarray(mount, float)
    try:
        out = []
        for lk in looks:
            img = cv2.cvtColor(cv2.imread(str(Path(frames_dir) / lk["image"])), cv2.COLOR_BGR2RGB)
            info = wb.look(img, np.asarray(lk["q"], float)[:5])
            out.append(dict(lk, corners=info["corners"]))
        return out
    finally:
        wb.mount = keep


def corner_errors(wb, bm, looks, M=None):
    """Per look: (mm error array, px error array) of every corner seen through mount @ M. mm: the corner's pixel put on the board plane
    (the camera is tilted and wide: not px * z / f) minus the model's lattice point; px: predicted minus detected pixel."""
    M = np.eye(4) if M is None else M
    res = []
    for lk in looks:
        fr = np.array(lk["corners"], float).reshape(-1, 4)
        if not len(fr):
            res.append((np.zeros(0), np.zeros(0)))
            continue
        T = wb.cam_pose(np.asarray(lk["q"], float)[:5]) @ M
        P = np.array([board_point(bm, f, r) for f, r in fr[:, :2]])
        uv, _ = RF.project_points(T, wb.K, P)
        px = np.linalg.norm(uv - fr[:, 2:4], axis=1)
        mm = np.array([np.linalg.norm(wb.to_plane(T, (u, v)) - p) * 1000.0 for (u, v), p in zip(fr[:, 2:4], P)])
        res.append((mm, px))
    return res


def stats(wb, bm, looks, M=None) -> dict:
    errs = corner_errors(wb, bm, looks, M)
    mm = np.concatenate([e[0] for e in errs]) if errs else np.zeros(0)
    px = np.concatenate([e[1] for e in errs]) if errs else np.zeros(0)
    per = [dict(square=lk["square"], height_mm=lk["height_mm"], turn_deg=lk["turn_deg"], n_corners=int(len(e[0])),
                median_mm=round(float(np.median(e[0])), 3) if len(e[0]) else None) for lk, e in zip(looks, errs)]
    return dict(n_looks=len(looks), n_corners=int(len(mm)),
                median_mm=round(float(np.median(mm)), 3) if len(mm) else None, max_mm=round(float(mm.max()), 3) if len(mm) else None,
                median_px=round(float(np.median(px)), 3) if len(px) else None, max_px=round(float(px.max()), 3) if len(px) else None,
                per_look=per)


def _fit_once(wb, bm, looks):
    from scipy.optimize import least_squares
    obs = [(np.asarray(lk["q"], float)[:5], np.array(lk["corners"], float).reshape(-1, 4)) for lk in looks if len(lk["corners"]) >= 4]
    P = [np.array([board_point(bm, f, r) for f, r in fr[:, :2]]) for _, fr in obs]
    T0 = [wb.cam_pose(q) for q, _ in obs]

    def res(x):
        M = mount_delta(x)
        return np.concatenate([(RF.project_points(T @ M, wb.K, p)[0] - fr[:, 2:4]).ravel() for T, p, (_, fr) in zip(T0, P, obs)])

    sol = least_squares(res, np.zeros(6), loss="soft_l1", f_scale=1.0, x_scale=np.r_[np.full(3, 0.02), np.full(3, 0.003)])
    J = sol.jac * np.r_[np.full(3, 0.02), np.full(3, 0.003)]
    sv = np.linalg.svd(J, compute_uv=False)
    return mount_delta(sol.x), float(sv[-1] / sv[0])


def fit(wb, bm, looks, frames_dir: Path, passes: int = 2):
    """Camera rotation + translation fit. Corners are found with the current mount, fitted, and found again with the fitted one (a mount off
    by a few mm / degrees puts the first predictions off the true corners). -> (M, looks with corners, conditioning)."""
    if len(looks) < FIT_MIN_LOOKS:
        raise ValueError(f"need at least {FIT_MIN_LOOKS} looks to fit, got {len(looks)}")
    M = np.eye(4)
    nominal = wb.mount.copy()
    cond = None
    for _ in range(passes):
        det = detect(wb, looks, frames_dir, mount=nominal @ M)
        # the looks were found through nominal @ M, so the pose they are judged by is the same chain: fit the correction on top of it
        keep = wb.mount
        wb.mount = nominal @ M
        try:
            dM, cond = _fit_once(wb, bm, det)
        finally:
            wb.mount = keep
        M = M @ dM
    return M, detect(wb, looks, frames_dir, mount=nominal @ M), cond


def write_calib(path: Path, wb, M, st, arm="long", extra=None) -> Path:
    """The calib file, complete, from the old one's keys + the fit; the old file is kept as <path>.before_<YYYYmmdd_HHMM>."""
    path = Path(path)
    d = json.loads(path.read_text()) if path.exists() else {}
    if path.exists():
        shutil.copy(path, path.with_name(path.name + time.strftime(".before_%Y%m%d_%H%M")))
    d.update(T_gripper_cam=(wb.mount @ M).tolist(), arm=arm, date=time.strftime("%Y-%m-%d %H:%M"), git_sha=git_sha(),
             n_frames=st["n_looks"], n_corners=st["n_corners"], median_mm=st["median_mm"], max_mm=st["max_mm"],
             median_px=st["median_px"], max_px=st["max_px"], rms_px=st["median_px"], rms_mm=st["median_mm"],
             n=st["n_looks"], per_look=st["per_look"],
             method="wrist_calib.py fit: camera rotation + translation on the lattice corners of fixed-pose wrist frames (#602)",
             note="T_gripper_link<-camera, OpenCV axes, meters; rms_px / rms_mm are the MEDIAN residuals (see median_*, max_*)")
    d.update(extra or {})
    path.write_text(json.dumps(d, indent=1) + "\n")
    return path


# ---------------------------------------------------------------- check

def verdict(st: dict) -> tuple[bool, list]:
    """PASS iff enough looks with enough corners, the median residual <= MEDIAN_MM_MAX and no look's median > LOOK_MEDIAN_MM_MAX."""
    why = []
    good = [p for p in st["per_look"] if p["n_corners"] >= MIN_CORNERS]
    if len(good) < MIN_LOOKS:
        why.append(f"only {len(good)} of {st['n_looks']} looks have >= {MIN_CORNERS} corners (need {MIN_LOOKS}): corners the calib predicts are not found")
    if st["median_mm"] is None or st["median_mm"] > MEDIAN_MM_MAX:
        why.append(f"median residual {st['median_mm']} mm > {MEDIAN_MM_MAX} mm")
    worst = max([p["median_mm"] for p in good if p["median_mm"] is not None] or [float("inf")])
    if worst > LOOK_MEDIAN_MM_MAX:
        why.append(f"worst look's median {worst} mm > {LOOK_MEDIAN_MM_MAX} mm")
    return not why, why


def check_frames(cfg, frames_dir: Path, bm=None) -> tuple[bool, dict, list]:
    wb, bm = make_wb(cfg, bm)
    looks = json.loads((Path(frames_dir) / "looks.json").read_text())
    det = detect(wb, looks, frames_dir)
    st = stats(wb, bm, det)
    ok, why = verdict(st)
    return ok, st, why


def report_check(ok, st, why, calib_path) -> str:
    lines = [f"WRIST CALIB CHECK {'PASS' if ok else 'FAIL'}: {calib_path}",
             f"  {st['n_looks']} looks, {st['n_corners']} corners; median {st['median_mm']} mm, max {st['max_mm']} mm "
             f"(median {st['median_px']} px, max {st['max_px']} px)",
             f"  PASS needs: median <= {MEDIAN_MM_MAX} mm, every look's median <= {LOOK_MEDIAN_MM_MAX} mm, >= {MIN_LOOKS} looks with >= {MIN_CORNERS} corners"]
    lines += [f"  FAIL: {w}" for w in why]
    if not ok:
        lines.append("  -> do not trust wrist reads: run `wrist_calib.py collect --execute`, then `fit --write` (docs/WRIST_CALIB.md)")
    return "\n".join(lines)


# ---------------------------------------------------------------- CLI

def main(argv=None):
    sys.path.insert(0, str(ROOT / "ik_chess"))
    from real.cli import build, common
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    pc = sub.add_parser("collect", help="visit the fixed poses, keep frames + joints (dry run without --execute)")
    common(pc)
    pc.add_argument("--out", default=None, help="frame folder, OUTSIDE the repo (default ~/wrist_calib_runs/<time>)")
    pc.add_argument("--fen", default=EMPTY_FEN, help="the board as it stands (empty for a full collect)")
    pf = sub.add_parser("fit", help="fit the camera mount to the frames of a collect")
    pf.add_argument("frames")
    pf.add_argument("--config", default=str(ROOT / "calib" / "ik_real_long.json"))
    pf.add_argument("--write", action="store_true", help="write cfg.hand_eye (the old file kept as .before_<date>); default: only report")
    pk = sub.add_parser("check", help="5 fixed poses, PASS / FAIL on the residual of the current calib file; exit 0 / 1")
    common(pk)
    pk.add_argument("--frames", default=None, help="judge the frames of an earlier run instead of moving the arm")
    pk.add_argument("--out", default=None)
    pk.add_argument("--fen", default=START_FEN, help="the board as it stands (pieces are avoided by the planner)")
    a = ap.parse_args(argv)

    if a.cmd == "fit":
        cfg = Config.load(a.config)
        wb, bm = make_wb(cfg)
        fdir = Path(a.frames)
        looks = json.loads((fdir / "looks.json").read_text())
        M, det, cond = fit(wb, bm, looks, fdir)
        before = stats(wb, bm, detect(wb, looks, fdir))
        st = stats(wb, bm, det, M)
        print(f"before: median {before['median_mm']} mm, max {before['max_mm']} mm ({before['n_corners']} corners)")
        print(f"after:  median {st['median_mm']} mm, max {st['max_mm']} mm, {st['n_corners']} corners in {st['n_looks']} looks; "
              f"median {st['median_px']} px (Jacobian conditioning {cond:.1e})")
        print("camera correction: rotation %.3f deg, translation %.2f mm" % (np.degrees(np.linalg.norm(rot_vec(M))), 1000 * np.linalg.norm(M[:3, 3])))
        ok, why = verdict(st)
        print(f"as a check this fit would {'PASS' if ok else 'FAIL'}" + (": " + "; ".join(why) if why else ""))
        if a.write:
            p = write_calib(Path(cfg.hand_eye) if Path(cfg.hand_eye).is_absolute() else ROOT / cfg.hand_eye, wb, M, st)
            print("wrote", p)
        return 0
    s = build(a)
    cfg = s.cfg
    if a.cmd == "collect":
        out = Path(a.out) if a.out else default_out_dir()
        looks = collect(s, FULL_POSES, out, a.fen, a.execute)
        print(f"COLLECT: {len(looks)} looks -> {out}; next: wrist_calib.py fit {out} --config {a.config or ''} --write")
        return 0
    if a.frames:
        s.close()
        ok, st, why = check_frames(cfg, Path(a.frames))
    else:
        out = Path(a.out) if a.out else default_out_dir()
        looks = collect(s, CHECK_POSES, out, a.fen, a.execute)
        if not a.execute:
            print("dry run: poses planned, nothing moved, no frames: no verdict")
            return 0
        ok, st, why = check_frames(cfg, out)
    print(report_check(ok, st, why, cfg.hand_eye))
    return 0 if ok else 1


def session_start_check(s, fen: str, mode: str = "warn", out: Path | None = None) -> bool:
    """Called by the runner (`--wrist-check warn|strict`) on a live session before the first move: the 5 check poses, then the verdict.
    warn: a FAIL is printed loudly and the session goes on; strict: a FAIL raises SystemExit. Dry runs (no camera) skip it."""
    if s.rig.get("wrist") is None or s.mode == "dry-run":
        print("WRIST CALIB CHECK skipped: no live wrist camera in this session")
        return True
    out = out or default_out_dir()
    collect(s, CHECK_POSES, out, fen, True, close=False)
    ok, st, why = check_frames(s.cfg, out, s.bm)
    (out / "check.json").write_text(json.dumps(dict(ok=ok, why=why, date=time.strftime("%Y-%m-%d %H:%M"), git_sha=git_sha(), **st), indent=1))
    print(report_check(ok, st, why, s.cfg.hand_eye))
    if not ok and mode == "strict":
        sys.exit("wrist calib check FAILED (--wrist-check strict)")
    return ok


def rot_vec(M):
    import cv2
    return cv2.Rodrigues(M[:3, :3])[0].ravel()


if __name__ == "__main__":
    sys.exit(main())
