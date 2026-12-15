"""Wrist-probe session on the LONG follower, hand-guided (issue #21, tracked in #400 section E). OFFLINE ONLY: this module never opens a serial port or a camera.

Capture = `record_long.py` (the only sanctioned recorder for the long arm; dry-run -> --check-only -> live --i-am-at-the-robot), the user hand-guides the leader, one episode per
board position (plus one episode for the corner touch). This module then turns the recorded LeRobot dataset into the paired-capture boards that `score_wristlook` reads:

  stills   DATASET_ROOT --out DIR           find the moments the arm held still, save the wrist + overhead frame of each with the joint state and the gripper-frame FK tip (mm)
  touch    DIR/stills.json --episode 0 --out board_base.json    the 4 corner touches (a1 h1 h8 a8, in that order) -> board frame in the arm base frame
  build    DIR/stills.json --board-base ... --overhead-corners "x,y;x,y;x,y;x,y" --episode K --position NAME --fen FEN --out SESS
                                              one finished board_*.json (+ overlay contact sheet to LOOK at before trusting any number)
  score    SESS --out OUT [--ckpt --calib]    reader on the fixed view alone, then + wrist probes: per-square fixes, new errors, confidence before/after (GPU: dibs)

Pose chain of a wrist view (untested on real long-arm frames at the time of writing): follower joint degrees (LeRobot, from observation.state)
-> model radians (common.JOINT_MID_RAD + (deg*4095/360 + mid_F - 2048)/TICK_PER_RAD, exactly leader_stock.common.teleop_map) -> long-arm FK (kin_tools.Arm(140, 150))
-> T_base<-gripper link -> x hand-eye mount (calib/wrist_hand_eye.json, gripper frame) -> T_base<-cam; the board frame in the base frame comes from the corner touches.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
LS = ROOT / "src" / "robot" / "arms" / "leader_stock"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
STILL_DEG, STILL_WIN_S, STILL_MIN_S = 0.5, 0.5, 1.0     # still = no joint moves more than 0.5 deg inside a 0.5 s window, for at least 1 s
FORMAT = "chess-bot paired capture v1"


# ------------------------------------------------------------------------------------------------ stills from a joint-state time series
def find_stills(state_deg, fps=30.0, thr=STILL_DEG, win_s=STILL_WIN_S, min_s=STILL_MIN_S):
    """state_deg (N,>=5) follower degrees of ONE episode -> [(start, end)] frame ranges (end exclusive) where the arm held still for >= min_s.
    A frame is still if, in the window of win_s ending at it, every arm joint stays within `thr` degrees (peak to peak)."""
    s = np.asarray(state_deg, float)[:, :5]
    w = max(2, int(round(win_s * fps)))
    n = len(s)
    still = np.zeros(n, bool)
    for i in range(w - 1, n):
        seg = s[i - w + 1:i + 1]
        still[i] = bool(((seg.max(0) - seg.min(0)) <= thr).all())
    out, i = [], 0
    while i < n:
        if still[i]:
            j = i
            while j < n and still[j]:
                j += 1
            a = i - (w - 1)                    # the window that made frame i still starts w-1 frames earlier
            if (j - a) / fps >= min_s:
                out.append((max(a, 0), j))
            i = j
        else:
            i += 1
    return out


def sharpness(bgr):
    import cv2
    return float(cv2.Laplacian(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var())


# ------------------------------------------------------------------------------------------------ kinematics (long arm)
def _common():
    sys.path.insert(0, str(LS))
    import common
    return common


def follower_mid_ticks(calib_path):
    """{joint: (range_min + range_max)/2} from the follower's LeRobot calibration JSON."""
    c = json.loads(Path(calib_path).read_text())
    return np.array([0.5 * (c[j]["range_min"] + c[j]["range_max"]) for j in JOINTS[:5]])


def deg_to_model_rad(deg5, mid_f):
    """LeRobot follower degrees -> model radians, the inverse of leader_stock.common.teleop_map's follower step (raw = deg*4095/360 + mid_F)."""
    cm = _common()
    raw = np.asarray(deg5, float) * cm.MAX_RES / 360.0 + np.asarray(mid_f, float)
    return cm.JOINT_MID_RAD[:5] + (raw - 2048.0) / cm.TICK_PER_RAD


class LongKin:
    def __init__(self, arm=None):
        sys.path.insert(0, str(LS))
        import kin_tools as K
        self.arm = arm or K.long_arm()

    def T_base_gripper(self, q5):
        """(4,4) T_base<-gripper link in metres and the gripperframe site (tool tip) in metres."""
        a = self.arm
        a.fk(np.asarray(q5, float))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = a.d.xmat[a.gb].reshape(3, 3), a.d.xpos[a.gb]
        return T, a.d.site_xpos[a.site].copy()


def load_mount(path):
    return np.array(json.loads(Path(path).read_text())["T_gripper_cam"], float)


# ------------------------------------------------------------------------------------------------ board frame from the 4 corner touches
def board_from_corners(tips_mm):
    """tips_mm: {'a1','h1','h8','a8'} -> 3 points in the ARM BASE frame (mm) where the tool tip touched the playing-area corners.
    Returns dict(origin_mm, ex, ey, ez, sq_mm, residual_mm): a1 corner origin, files (+x), ranks (+y), z up; the fit is a plane + rigid square (least squares over 4 corners)."""
    P = np.array([tips_mm[k] for k in ("a1", "h1", "h8", "a8")], float)
    ctr = P.mean(0)
    u, s, vt = np.linalg.svd(P - ctr)
    n = vt[2] if vt[2][2] > 0 else -vt[2]
    ex = (P[1] - P[0]) + (P[2] - P[3]); ex -= n * (ex @ n); ex /= np.linalg.norm(ex)
    ey = np.cross(n, ex)
    if ey @ ((P[3] - P[0]) + (P[2] - P[1])) < 0:
        raise ValueError("corners are in the wrong order or mirrored: touch a1, h1, h8, a8 in that order, a1 at the arm's left when facing the board from the robot side as in the board model")
    a = ((P[1] - P[0]) @ ex + (P[2] - P[3]) @ ex) / 2.0
    b = ((P[3] - P[0]) @ ey + (P[2] - P[1]) @ ey) / 2.0
    origin = ctr - (a / 2.0) * ex - (b / 2.0) * ey          # the centroid of 4 corners is the board centre; a1 is half a board back along each axis
    fit = np.array([origin, origin + a * ex, origin + a * ex + b * ey, origin + b * ey])
    return dict(origin_mm=origin.tolist(), ex=ex.tolist(), ey=ey.tolist(), ez=n.tolist(), sq_mm=float((a + b) / 16.0),
                size_mm=[float(a), float(b)], residual_mm=float(np.linalg.norm(fit - P, axis=1).max()))


def pose_cam_from_board(T_base_cam_m, board):
    """camera<-board (R, t) with t in SQUARE units (the capture_format convention): x_cam = R x_board_su + t."""
    sq = board["sq_mm"] / 1000.0
    T_bb = np.eye(4)
    T_bb[:3, :3] = np.stack([board["ex"], board["ey"], board["ez"]], 1)
    T_bb[:3, 3] = np.array(board["origin_mm"], float) / 1000.0
    T = np.linalg.inv(np.asarray(T_base_cam_m, float)) @ T_bb
    return T[:3, :3], T[:3, 3] / sq


def wrist_pose(q_deg, mid_f, kin: LongKin, mount, board):
    T_bg, tip = kin.T_base_gripper(deg_to_model_rad(np.asarray(q_deg, float)[:5], mid_f))
    T_bc = T_bg @ mount
    R, t = pose_cam_from_board(T_bc, board)
    return R, t, tip * 1000.0, T_bc


def overhead_pose(corners_px, K, dist):
    """camera<-board (R, t in square units) of a FIXED camera from the 4 playing-area corners clicked in the RAW frame (a1, h1, h8, a8). Pose is for the UNDISTORTED image with K."""
    import cv2
    K, dist = np.asarray(K, float), np.asarray(dist, float)
    pts = cv2.undistortPoints(np.asarray(corners_px, float).reshape(-1, 1, 2), K, dist, P=K).reshape(-1, 2)
    obj = np.array([[0, 0, 0], [8, 0, 0], [8, 8, 0], [0, 8, 0]], float)
    ok, rv, tv = cv2.solvePnP(obj, pts, K, None, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise RuntimeError("PnP failed on the overhead corners")
    R = cv2.Rodrigues(rv)[0]
    proj = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2)
    return R, tv.reshape(3), float(np.sqrt(((proj - pts) ** 2).sum(1)).mean())


def project_grid(R, t, K, size, img):
    """Overlay: the 9x9 grid lines and the a1/h8 labels projected with the pose (undistorted image, pinhole K). Returns a new image: LOOK at it."""
    import cv2
    out = img.copy()
    def pr(x, y):
        X = R @ np.array([x, y, 0.0]) + t
        if X[2] <= 0:
            return None
        uv = K @ X
        return (int(round(uv[0] / uv[2])), int(round(uv[1] / uv[2])))
    for k in range(9):
        for (a, b) in (((k, 0), (k, 8)), ((0, k), (8, k))):
            p, q = pr(*a), pr(*b)
            if p and q:
                cv2.line(out, p, q, (0, 255, 0), 1, cv2.LINE_AA)
    for name, (x, y) in (("a1", (0.5, 0.5)), ("h8", (7.5, 7.5)), ("h1", (7.5, 0.5)), ("a8", (0.5, 7.5))):
        p = pr(x, y)
        if p:
            cv2.putText(out, name, p, cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2, cv2.LINE_AA)
    return out


# ------------------------------------------------------------------------------------------------ dataset -> stills
def stills_from_dataset(root, out, cams=("overhead", "wrist"), fps=30.0, follower_calib=None, log=print):
    """Walk every episode of the LeRobot dataset at `root`, find the still segments, save for each the middle-sharpest frame of every camera. Writes OUT/stills.json."""
    import cv2
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ds = LeRobotDataset(Path(root).name, root=root)
    out = Path(out)
    (out / "frames").mkdir(parents=True, exist_ok=True)
    ep_idx = np.asarray(ds.hf_dataset["episode_index"])
    state = np.stack([np.asarray(v, float) for v in ds.hf_dataset["observation.state"]])
    mid_f = follower_mid_ticks(follower_calib) if follower_calib else None
    kin = LongKin() if mid_f is not None else None
    rows = []
    for e in sorted(set(ep_idx.tolist())):
        idx = np.flatnonzero(ep_idx == e)
        for k, (a, b) in enumerate(find_stills(state[idx], fps)):
            cand = idx[a:b]
            mid = cand[len(cand) // 2]
            best = {}
            for c in cams:
                bestv, bestg = -1.0, None
                for i in cand[:: max(1, len(cand) // 5)]:
                    im = ds[int(i)][f"observation.images.{c}"]
                    g = (np.clip(im.numpy().transpose(1, 2, 0), 0, 1) * 255).astype(np.uint8)[:, :, ::-1].copy()
                    v = sharpness(g)
                    if v > bestv:
                        bestv, bestg = v, g
                best[c] = (bestv, bestg)
            row = dict(episode=int(e), still=k, frame_first=int(cand[0]), frame_last=int(cand[-1]), seconds=round(len(cand) / fps, 2),
                       state_deg=[round(float(v), 3) for v in state[mid]], images={}, sharpness={})
            for c, (v, g) in best.items():
                p = out / "frames" / f"ep{e:03d}_s{k:02d}_{c}.jpg"
                cv2.imwrite(str(p), g, [cv2.IMWRITE_JPEG_QUALITY, 95])
                row["images"][c] = str(p.relative_to(out)); row["sharpness"][c] = round(v, 1)
            if kin is not None:
                _, tip = kin.T_base_gripper(deg_to_model_rad(state[mid][:5], mid_f))
                row["tip_mm"] = [round(float(v) * 1000, 1) for v in tip]
            rows.append(row)
        log(f"episode {e}: {sum(1 for r in rows if r['episode'] == e)} stills")
    (out / "stills.json").write_text(json.dumps(dict(root=str(root), fps=fps, follower_calib=follower_calib, note="frames are decoded from the dataset's video (lossy); state is observation.state in follower degrees", stills=rows), indent=1))
    return rows


def touch(stills_json, episode, out):
    d = json.loads(Path(stills_json).read_text())
    rows = [r for r in d["stills"] if r["episode"] == episode and "tip_mm" in r]
    if len(rows) != 4:
        raise SystemExit(f"episode {episode} has {len(rows)} stills (need exactly 4: a1, h1, h8, a8, in that order, each held still >= 1 s; re-do the touch if a hold was missed)")
    b = board_from_corners(dict(zip(("a1", "h1", "h8", "a8"), (r["tip_mm"] for r in rows))))
    Path(out).write_text(json.dumps(b, indent=1))
    print(f"board in the arm base frame: square {b['sq_mm']:.2f} mm, size {b['size_mm'][0]:.1f} x {b['size_mm'][1]:.1f} mm, worst corner residual {b['residual_mm']:.2f} mm")
    return b


# ------------------------------------------------------------------------------------------------ stills -> finished paired-capture board
def build_board(stills_json, board_base, episode, position, fen, out_sess, overhead_corners_px, lamp="unspecified", lux=None, set_name="stock_plastic",
                calib_dir=None, hand_eye=None, min_sharp=30.0, log=print):
    import cv2
    from .capture import capture_format
    cf = capture_format()
    calib_dir = Path(calib_dir or ROOT / "calib")
    d = json.loads(Path(stills_json).read_text())
    base = Path(stills_json).parent
    board = json.loads(Path(board_base).read_text())
    mid_f = follower_mid_ticks(d["follower_calib"])
    kin, mount = LongKin(), load_mount(hand_eye or calib_dir / "wrist_hand_eye.json")
    rows = [r for r in d["stills"] if r["episode"] == episode]
    if len(rows) < 2:
        raise SystemExit(f"episode {episode}: need the parked still first, then >= 1 hover still (got {len(rows)})")
    rest, hovers = rows[0], rows[1:]
    ov = json.loads((calib_dir / "camera_intrinsics_overhead.json").read_text())
    wr = json.loads((calib_dir / "camera_intrinsics_wrist.json").read_text())
    Rv, tv, rms = overhead_pose(overhead_corners_px, ov["K"], ov["dist"])
    log(f"overhead PnP from the 4 clicked corners: mean reprojection {rms:.2f} px")
    sess = Path(out_sess) / f"ep{episode:03d}_{position}"
    (sess / "frames").mkdir(parents=True, exist_ok=True)
    calib_v = "long_session:" + Path(d["root"]).name
    views, sheet = [], []
    def copy(rel, name):
        im = cv2.imread(str(base / rel)); p = sess / "frames" / name; cv2.imwrite(str(p), im, [cv2.IMWRITE_JPEG_QUALITY, 95]); return im, str(p.relative_to(sess.parent))
    im, rel = copy(rest["images"]["overhead"], "overhead.jpg")
    views.append(dict(camera="overhead", image=rel, calib_version=calib_v, pose=dict(R=Rv.tolist(), t=tv.tolist(), frame="camera<-board, square units", source="calibration")))
    Kw = np.array(wr["K"], float); dw = np.array(wr["dist"], float); size = tuple(wr["image_size"])
    newK, _ = cv2.getOptimalNewCameraMatrix(Kw, dw, size, 0)
    for k, r in enumerate(hovers):
        if r["sharpness"]["wrist"] < min_sharp:
            log(f"skip hover {k}: blurry wrist frame (sharpness {r['sharpness']['wrist']})"); continue
        R, t, tip, _ = wrist_pose(r["state_deg"], mid_f, kin, mount, board)
        im, rel = copy(r["images"]["wrist"], f"wrist_{k:02d}.jpg")
        pos = -R.T @ t; vec = pos - np.array([4.0, 4.0, 0.0])      # camera position in the board frame (square units), seen from the board centre
        rng_cm, elev = float(np.linalg.norm(vec) * board["sq_mm"] / 10.0), float(np.degrees(np.arcsin(np.clip(vec[2] / np.linalg.norm(vec), -1, 1))))
        und = cv2.undistort(im, Kw, dw, None, newK)
        sheet.append(cv2.resize(project_grid(R, t, newK, size, und), (640, 360)))
        views.append(dict(camera="wrist", image=rel, calib_version=calib_v, pose=dict(R=R.tolist(), t=t.tolist(), frame="camera<-board, square units", source="long_fk_handeye"),
                          wrist=dict(range_cm=rng_cm, elevation_deg=elev,
                                     joint_state=r["state_deg"], tip_mm=r.get("tip_mm"))))
    bid = f"{Path(d['root']).name}_ep{episode:03d}"
    labels = cf.fen_to_labels(fen)
    board_json = dict(format=FORMAT, board_id=bid, session=Path(d["root"]).name, fen=fen.split(" ")[0], labels=labels, label_source="human", label_checked_by="operator_fen_setup",
                      set=set_name, board="long_session", lighting=dict(lamp=lamp, lux=lux, notes=""), views=views, position=position)
    cf.validate(board_json)
    p = sess.parent / f"board_{bid}.json"
    p.write_text(json.dumps(board_json))
    if sheet:
        cols = 3; rowsimg = [np.hstack(sheet[i:i + cols] + [np.zeros_like(sheet[0])] * (cols - len(sheet[i:i + cols]))) for i in range(0, len(sheet), cols)]
        cv2.imwrite(str(sess.parent / f"overlay_{bid}.jpg"), np.vstack(rowsimg))
    log(f"wrote {p} ({len(views) - 1} wrist views); LOOK at overlay_{bid}.jpg: the green grid must sit on the real squares, else the pose chain is wrong and no number is valid")
    return p


# ------------------------------------------------------------------------------------------------ scoring: per-square fixes, new errors, confidence
def per_square(board, reads, rules=None):
    """Per board and rule: for every square the fixed read (class, p_max) vs the fixed + wrist-probe read; lists of fixes (wrong -> right) and new errors (right -> wrong)."""
    from . import score_wristlook as S
    y = np.array(board["labels"])
    fx = [r for r in reads if r["camera"] in S.FIXED]
    wr = [r for r in reads if r["camera"] == "wrist"]
    prior = S._prior()
    p_fixed = S._fuse(np.stack([r["probs"] for r in fx]), prior, tau=S.TAU_FIXED, weights=np.stack([np.ones(64) for _ in fx]))
    usable = np.stack([r["vis"] & (r["px"] >= S.PX_MIN) for r in wr]) if wr else np.zeros((0, 64), bool)
    out = {}
    for name, rule in (rules or S.RULES):
        flags = S.flag_squares(p_fixed, rule)
        idx, left = S.select_looks(flags, usable)
        if idx:
            P = np.stack([r["probs"] for r in fx] + [wr[j]["probs"] for j in idx])
            W = np.stack([np.ones(64)] * len(fx) + [usable[j].astype(float) for j in idx])
            tau = np.array([S.TAU_FIXED] * len(fx) + [S.TAU_WRIST] * len(idx))
            p_after = S._fuse(P, prior, tau=tau, weights=W)
        else:
            p_after = p_fixed
        a, b = p_fixed.argmax(1), p_after.argmax(1)
        sq = [f + r for r in "12345678" for f in "abcdefgh"]
        out[name] = dict(looks=len(idx), flagged=[sq[i] for i in flags], uncovered=[sq[i] for i in left],
                         fixes=[sq[i] for i in range(64) if a[i] != y[i] and b[i] == y[i]], new_errors=[sq[i] for i in range(64) if a[i] == y[i] and b[i] != y[i]],
                         errors_before=int((a != y).sum()), errors_after=int((b != y).sum()),
                         conf_before=[round(float(v), 3) for v in p_fixed.max(1)[flags]], conf_after=[round(float(v), 3) for v in p_after.max(1)[flags]],
                         flagged_squares_detail=[dict(sq=sq[i], truth=int(y[i]), before=int(a[i]), after=int(b[i]), p_before=round(float(p_fixed[i].max()), 3), p_after=round(float(p_after[i].max()), 3)) for i in flags])
    return out


def intrinsics_from_calib(calib_dir):
    """({camera: (K, dist, (W, H))}, {camera: raw K}) as score_wristlook wants them, from calib/camera_intrinsics_*.json (no Rig, no stock-arm board model). The fixed cameras keep their own K; the wrist is undistorted into getOptimalNewCameraMatrix(alpha=0), the matrix the hand-eye poses use."""
    import cv2
    out, raw = {}, {}
    for cam in ("overhead", "diagonal", "wrist"):
        p = Path(calib_dir) / f"camera_intrinsics_{cam}.json"
        if not p.exists():
            continue
        d = json.loads(p.read_text()); K = np.array(d["K"], float); dist = np.array(d["dist"], float); size = tuple(int(v) for v in d["image_size"])
        raw[cam] = K
        out[cam] = (cv2.getOptimalNewCameraMatrix(K, dist, size, 0)[0] if cam == "wrist" else K, dist, size)
    return out, raw


def score_dir(sess, out, reader, intr):
    from . import score_wristlook as S
    boards = S.load_boards(sess)
    res, ps = [], {}
    for b in boards:
        reads = S.read_board(b, Path(b["_path"]).parent, reader, intr)
        res.append(S.score_board(b, reads))
        ps[b["board_id"]] = per_square(b, reads)
    Path(out).mkdir(parents=True, exist_ok=True)
    (Path(out) / "per_square.json").write_text(json.dumps(ps, indent=1))
    (Path(out) / "wristlook_scores.json").write_text(json.dumps(dict(boards=res, aggregate=S.aggregate(res)), indent=1, default=float))
    md = S.markdown(res) + "\n## Per square (fixed view vs fixed + probes)\n\n"
    for bid, rules in ps.items():
        for rule, d in rules.items():
            md += f"- {bid} / {rule}: {d['looks']} looks, errors {d['errors_before']} -> {d['errors_after']}, fixes {d['fixes'] or 'none'}, NEW ERRORS {d['new_errors'] or 'none'}\n"
    (Path(out) / "wristlook_scores.md").write_text(md)
    return res, ps


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("stills"); s.add_argument("dataset_root"); s.add_argument("--out", required=True); s.add_argument("--follower-calib", required=True)
    s.add_argument("--cams", default="overhead,wrist", help="comma-separated camera keys recorded in the dataset ('' = joint states only, e.g. no wrist camera plugged in)")
    t = sub.add_parser("touch"); t.add_argument("stills_json"); t.add_argument("--episode", type=int, default=0); t.add_argument("--out", required=True)
    b = sub.add_parser("build")
    b.add_argument("stills_json"); b.add_argument("--board-base", required=True); b.add_argument("--overhead-corners", required=True, help='raw-frame px "x,y;x,y;x,y;x,y" for a1;h1;h8;a8')
    b.add_argument("--episode", type=int, required=True); b.add_argument("--position", required=True); b.add_argument("--fen", required=True); b.add_argument("--out", required=True)
    b.add_argument("--lamp", default="unspecified"); b.add_argument("--lux", type=float)
    c = sub.add_parser("score"); c.add_argument("sess"); c.add_argument("--out", required=True); c.add_argument("--ckpt"); c.add_argument("--calib")
    a = ap.parse_args(argv)
    if a.cmd == "stills":
        stills_from_dataset(a.dataset_root, a.out, cams=tuple(c for c in a.cams.split(",") if c), follower_calib=a.follower_calib)
    elif a.cmd == "touch":
        touch(a.stills_json, a.episode, a.out)
    elif a.cmd == "build":
        pts = [[float(v) for v in p.split(",")] for p in a.overhead_corners.split(";")]
        build_board(a.stills_json, a.board_base, a.episode, a.position, a.fen, a.out, pts, a.lamp, a.lux)
    else:
        from . import score_wristlook as S
        intr, raw = intrinsics_from_calib(ROOT / "calib")
        score_dir(a.sess, a.out, S.Reader13(a.ckpt, a.calib, raw_K=raw), intr)


if __name__ == "__main__":
    main()
