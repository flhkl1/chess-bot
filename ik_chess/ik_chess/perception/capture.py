"""Paired-capture mode (percep-probe <-> percep-model): the robot reads the SAME static physical board with the fixed cameras and the wrist camera,
a human supplies the independent labels, and every board is written in percep-model's format (src/pieces/reader2/capture_format.py; validated on
write and on load). This is the data that bounds the shared-error floor f (shared_error.py): 72 boards for a 95% first target, 367 for 99% (lower bounds).

  Mode A (first): the human scrambles the board (random OR ILLEGAL placement of the physical set, pieces may sit in the trays); the robot leaves home, reads
                  with the fixed cameras, visits a FIXED COVERAGE SET of wrist views (every square seen >= 2x at a useful px, one top-down and one low PROFILE view
                  where reachable; the same views every board, so boards are comparable), saves every raw frame with its pose, and goes home. The human then labels
                  with label_ui, pre-filled with the reader's read.   (The coverage set is independent of any reader: capture does not depend on percep-model's model.)
  Mode B (later): the robot scrambles the board itself (`plan_scramble`: moves between squares and trays, ground truth = its placement log + grasp checks, uncertain
                  placements flagged for the human). Planned and its time measured; executing it on the arm waits for the smoke test (#177).

Labels. `label_source` is one of human | placement_log | reader_confirmed. `reader_confirmed` is NOT independent and never counts toward the gate: the default flow produces
`human` through label_ui. Prefilling risks automation bias (the human accepts the reader's mistake, which hides exactly the errors we are measuring):
the `blind` fraction (default 10% of boards, chosen by a seeded hash of the board id) is queued WITHOUT guesses, and the disagreement rate between prefilled and blind
boards is the bias check. Squares the human marks can't-tell / bad-frame keep the board a draft (excluded from the gate).

The real arm is never commanded here: `SimIO` drives the physics twin; a real-rig IO adapter is the integration agent's, after the arm smoke test (#177).

CLI: python -m ik_chess.perception.capture {coverage|sim|queue|finish|validate|throughput|procedure} --help
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .rig import SQ, Rig

FORMAT = "chess-bot paired capture v1"
CLS_OF = {"P": 1, "N": 2, "B": 3, "R": 4, "Q": 5, "K": 6}
FEN_CH = ".PNBRQKpnbrqk"


# ------------------------------------------------------------------------------------------------ format (percep-model's, validated)
def capture_format():
    """percep-model's capture_format module: imported from src/pieces/reader2 when present, else from $CAPTURE_FORMAT, else read from origin/percep-model (so a stale copy is never forked)."""
    import importlib.util
    root = Path(__file__).resolve().parents[3]
    for p in (os.environ.get("CAPTURE_FORMAT"), root / "src" / "pieces" / "reader2" / "capture_format.py"):
        if p and Path(p).exists():
            spec = importlib.util.spec_from_file_location("capture_format", p)
            m = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(m)
            return m
    import subprocess
    src = subprocess.run(["git", "-C", str(root), "show", "origin/percep-model:src/pieces/reader2/capture_format.py"], capture_output=True, text=True, check=True).stdout
    m = type(sys)("capture_format")
    exec(compile(src, "capture_format.py", "exec"), m.__dict__)
    return m


def labels_to_fen(labels):
    rows = []
    for r in range(7, -1, -1):
        s, run = "", 0
        for f in range(8):
            c = labels[r * 8 + f]
            if c == 0:
                run += 1
            else:
                s += (str(run) if run else "") + FEN_CH[c]
                run = 0
        rows.append(s + (str(run) if run else ""))
    return "/".join(rows)


def calib_version(rig: Rig):
    """Content hash of everything a pose or a read depends on (board model, fixed extrinsics, hand-eye, all intrinsics): a stale calibration changes it, so captures never mix silently."""
    h = hashlib.sha1()
    root = Path(rig.cfg.board_model).parent
    for p in sorted([Path(rig.cfg.board_model), Path(rig.cfg.extrinsics_overhead), Path(rig.cfg.hand_eye)] + list(Path(rig.cfg.intrinsics_dir).glob("camera_intrinsics_*.json"))):
        h.update(p.name.encode()); h.update(p.read_bytes())
    return f"calib/{root.name}@{h.hexdigest()[:12]}"


# ------------------------------------------------------------------------------------------------ poses in the capture format (camera <- board, SQUARE UNITS)
def board_frame(rig: Rig):
    """(R_rb 3x3, o_mm 3): board frame (a1 CORNER at 0, x files, y ranks, z up) in the robot frame, mm."""
    bm = rig.bm
    ex, ey = np.array(bm.files_dir, float), np.array(bm.ranks_dir, float)
    ez = np.cross(ex, ey)
    ez /= np.linalg.norm(ez)
    c = bm.corners_mm["a1"]
    return np.stack([ex, ey, ez], 1), np.array(c, float)


def pose_cam_from_board(rig: Rig, T_robot_cam_mm):
    """camera<-board as {R, t} with t and the camera frame in square units: x_cam = R x_board + t for x_board in square units."""
    Rrb, o = board_frame(rig)
    T_rb = np.eye(4); T_rb[:3, :3], T_rb[:3, 3] = Rrb, o
    T_cb = np.linalg.inv(np.asarray(T_robot_cam_mm, float)) @ T_rb
    return T_cb[:3, :3] * 1.0, T_cb[:3, 3] / rig.sq_mm


def wrist_summary(rig: Rig, T_robot_cam_m, px_min=40.0):
    """range_cm and elevation_deg of a wrist pose, medians over the squares it sees at >= px_min pixels (what the reader actually gets)."""
    from .wrist_library import square_view
    T = np.asarray(T_robot_cam_m, float)
    px, el, rg = square_view(rig, T, rig.wrist_K, rig.wrist_size)
    m = px >= px_min
    if not m.any():
        m = px > 0
    if not m.any():
        return dict(range_cm=float("nan"), elevation_deg=float("nan"), n_squares=0)
    return dict(range_cm=float(np.median(rg[m]) / 10.0), elevation_deg=float(np.median(el[m])), n_squares=int(m.sum()))


# ------------------------------------------------------------------------------------------------ the fixed wrist coverage set
@dataclass
class Coverage:
    lib_index: list
    q: np.ndarray
    T: np.ndarray                 # (k,4,4) T_robot<-cam, m
    px: np.ndarray                # (k,64)
    el: np.ndarray
    vis: np.ndarray
    report: dict = field(default_factory=dict)

    def save(self, path):
        np.savez_compressed(path, lib_index=np.array(self.lib_index), q=self.q, T=self.T, px=self.px, el=self.el, vis=self.vis, report=json.dumps(self.report))

    @staticmethod
    def load(path):
        d = np.load(path, allow_pickle=False)
        return Coverage(d["lib_index"].tolist(), d["q"], d["T"], d["px"], d["el"], d["vis"], json.loads(str(d["report"])))


def coverage_set(rig: Rig, lib, q_start, leg=None, n_cover=2, px_min=70.0, el_prof=40.0, el_steep=55.0, vis_min=0.5, max_views=30, pool=700, seed=0, min_gain=6, max_profile_views=8, log=print):
    """Greedy cover of (square, slot) units per second of arm travel, then an ordered tour. Slots per square: `n_cover` covering views (px >= px_min, expected visible >= vis_min
    under ANY-class neighbours), one low PROFILE view (elevation <= el_prof) and one steep view (>= el_steep). `leg(qa, qb)` (TransitPlanner.leg) vetoes poses with no checked leg."""
    from .probe_planner import ObsModel, ProbePlanner, joint_time
    lib = lib.prune(per_square=max(4, pool // 64), max_size=pool, seed=seed)
    pl = ProbePlanner(rig, lib, ObsModel())
    pl.update_visibility(np.full((64, 13), 1 / 13), n_boards=6)
    ok = (lib.px >= px_min) & (lib.vis >= vis_min)
    prof, steep = ok & (lib.el <= el_prof), ok & (lib.el >= el_steep)
    cnt, hasp, hass = np.zeros(64), np.zeros(64, bool), np.zeros(64, bool)
    chosen, banned, cur = [], set(), np.asarray(q_start, float)
    for phase_min, slots, extra in ((min_gain, True, max_views), (3, "profile", max_profile_views), (1, False, max_views)):      # 1: big wins only; 2: a few low PROFILE views (they see few squares each but are the diversity we want); 3: whatever still lacks its n_cover looks
        limit = len(chosen) + extra
        while len(chosen) < min(limit, max_views + max_profile_views):
            best, bj = 0.0, None
            for j in range(len(lib.q)):
                if j in chosen or j in banned:
                    continue
                g = (np.minimum(cnt + ok[j], n_cover) - np.minimum(cnt, n_cover)).sum() + (((prof[j] & ~hasp).sum() + ((steep[j] & ~hass).sum() if slots is True else 0)) if slots else 0)
                if g < phase_min:
                    continue
                s_ = g / (joint_time(cur, lib.q[j], pl.vmax) + pl.dwell)
                if s_ > best:
                    best, bj = s_, j
            if bj is None:
                break
            if leg is not None and leg(cur, lib.q[bj]) is None:
                banned.add(bj)
                continue
            chosen.append(bj)
            cnt = cnt + ok[bj]; hasp |= prof[bj]; hass |= steep[bj]
            cur = lib.q[bj]
    pl.leg = leg
    order = pl._order(chosen, np.asarray(q_start, float))
    sub = lib.subset(np.array(order))
    rep = dict(views=len(order), cover_ge_n=float((cnt >= n_cover).mean()), profile_squares=int(hasp.sum()), steep_squares=int(hass.sum()),
               no_profile=[SQ[i] for i in np.flatnonzero(~hasp)], no_steep=[SQ[i] for i in np.flatnonzero(~hass)],
               under_covered=[SQ[i] for i in np.flatnonzero(cnt < n_cover)], criteria=dict(n_cover=n_cover, px_min=px_min, el_prof=el_prof, el_steep=el_steep, vis_min=vis_min))
    log(rep)
    return Coverage(list(order), sub.q, sub.T, sub.px, sub.el, sub.vis, rep)


# ------------------------------------------------------------------------------------------------ board capture
@dataclass
class Session:
    root: Path
    session_id: str
    set_name: str = "stock_plastic"
    board_name: str = "folding_27mm"
    lamp: str = "warm_dim"
    lux: float | None = None
    notes: str = ""
    lamp_every: int = 10
    blind_frac: float = 0.10
    n_boards: int = 0

    def next_id(self):
        self.n_boards += 1
        return f"{self.session_id}_b{self.n_boards:03d}"

    def lighting_due(self):
        return self.n_boards > 0 and self.n_boards % self.lamp_every == 0

    def lighting(self):
        return dict(lamp=self.lamp, lux=self.lux, notes=self.notes)


def is_blind(board_id, frac):
    return int(hashlib.sha1(board_id.encode()).hexdigest()[:8], 16) / 0xFFFFFFFF < frac


def _save_jpg(path, rgb, q=95):
    import cv2
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, q])


def capture_board(io, rig: Rig, cov: Coverage, sess: Session, calib_ver: str, reader=None, log=print):
    """One board, Mode A. `io` provides: grab_fixed() -> {camera: raw rgb}, fixed_poses(), leave_home(), go_view(q) (checked leg), settle(), grab_wrist() -> (rgb, T_robot_cam_m, joints6), go_home().
    Writes <root>/<session>/<board_id>/ frames + `board_<id>.draft.json` (labels pre-filled by the reader or empty; label_source reader_confirmed = NOT independent until a human finishes it)."""
    bid = sess.next_id()
    d = Path(sess.root) / sess.session_id / bid
    t0 = time.time()
    views, timing = [], {}
    fixed = io.grab_fixed()
    for cam, rgb in fixed.items():
        p = d / f"{cam}.jpg"
        _save_jpg(p, rgb)
        R, t = pose_cam_from_board(rig, io.fixed_T_mm(cam))
        views.append(dict(camera=cam, image=str(p.relative_to(sess.root)), calib_version=calib_ver, pose=dict(R=R.tolist(), t=t.tolist(), frame="camera<-board, square units", source="calibration")))
    t_rob0 = io.clock()
    io.leave_home()
    for k, q in enumerate(cov.q):
        io.go_view(q)
        io.settle()
        rgb, T, joints = io.grab_wrist()
        p = d / f"wrist_{k:02d}.jpg"
        _save_jpg(p, rgb)
        T_mm = np.array(T, float)
        T_mm[:3, 3] *= 1000.0
        R, t = pose_cam_from_board(rig, T_mm)
        w = wrist_summary(rig, T)
        views.append(dict(camera="wrist", image=str(p.relative_to(sess.root)), calib_version=calib_ver, pose=dict(R=R.tolist(), t=t.tolist(), frame="camera<-board, square units", source="twin_fk_handeye"),
                          wrist=dict(range_cm=w["range_cm"], elevation_deg=w["elevation_deg"], joint_state=[float(v) for v in joints], n_squares=w["n_squares"], cover_index=k)))
    io.go_home()
    timing["robot_s"] = io.clock() - t_rob0
    labels = [0] * 64
    source, by = "reader_confirmed", None
    if reader is not None:
        out = reader.read_views([(img, cam, np.ones(64)) for cam, img in fixed.items()])
        labels = [int(c) for c in np.asarray(out.probs if hasattr(out, "probs") else out[0]).argmax(1)]
    draft = dict(format=FORMAT, board_id=bid, session=sess.session_id, fen=labels_to_fen(labels), labels=labels, label_source=source, label_checked_by=by,
                 set=sess.set_name, board=sess.board_name, lighting=sess.lighting(), views=views, blind=is_blind(bid, sess.blind_frac), prefilled_by_reader=reader is not None, timing=timing)
    capture_format().validate(draft)
    (d.parent / f"board_{bid}.draft.json").write_text(json.dumps(draft))
    timing["wall_s"] = time.time() - t0
    log(f"{bid}: {len(views)} views ({sum(v['camera'] == 'wrist' for v in views)} wrist), robot {timing['robot_s']:.1f} s")
    return bid


# ------------------------------------------------------------------------------------------------ labelling through label_ui
def corners_px(rig: Rig, cam):
    """a1, h1, h8, a8 playing-area corners in the RAW fixed frame (distorted), as label_ui wants them."""
    return rig.cams[cam].cam.project(np.array([rig.bm.corners_mm[k] for k in ("a1", "h1", "h8", "a8")], float), distort=True).tolist()


def make_queue(sess_dir, rig, out_dir, reader_reads=None, cam="overhead"):
    """label_ui queue (64 items per draft board). Prefilled guesses from reader_reads[board_id] = (64,13) probs; blind boards get none. Returns the queue path."""
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    q = out / "queue.jsonl"
    n = 0
    with open(q, "w") as f:
        for p in sorted(Path(sess_dir).glob("board_*.draft.json")):
            d = json.loads(p.read_text())
            v = next(v for v in d["views"] if v["camera"] == cam)
            probs = None if (d["blind"] or reader_reads is None) else reader_reads.get(d["board_id"])
            for sq in range(64):
                g = []
                if probs is not None:
                    pr = np.asarray(probs[sq]); top = np.argsort(-pr)[:3]
                    g = [[int(c), round(float(pr[c]), 3)] for c in top]
                elif not d["blind"] and d["prefilled_by_reader"]:
                    g = [[int(d["labels"][sq]), 1.0]]
                f.write(json.dumps(dict(qid=f"{d['board_id']}_{sq}", image=str(Path(sess_dir).parent / v["image"]) if not Path(v["image"]).is_absolute() else v["image"],
                                        corners=corners_px(rig, cam), sq=sq, guesses=g, labels=None, note="blind" if d["blind"] else "prefilled", group=d["session"])) + "\n")
                n += 1
    return q, n


def finish(sess_dir, answers_path, checked_by="label_ui", log=print):
    """Turn label_ui answers into final board JSONs. A board is finished only when all 64 squares have a numeric answer; can't-tell / bad frame keeps it a draft.
    -> (finished ids, drafts left, prefill-bias stats: squares where the human differs from the reader's prefill)."""
    ans = {}
    for l in open(answers_path):
        if l.strip():
            d = json.loads(l)
            if d.get("answer") is None:
                ans.pop(d["qid"], None)
            else:
                ans[d["qid"]] = d["answer"]
    done, left, diff = [], [], dict(prefilled_n=0, prefilled_changed=0, blind_n=0, blind_vs_reader_changed=0)
    for p in sorted(Path(sess_dir).glob("board_*.draft.json")):
        d = json.loads(p.read_text())
        a = [ans.get(f"{d['board_id']}_{sq}") for sq in range(64)]
        if any(not isinstance(v, int) for v in a):
            left.append(d["board_id"])
            continue
        ch = sum(int(x != y) for x, y in zip(a, d["labels"]))
        if d["blind"]:
            diff["blind_n"] += 1; diff["blind_vs_reader_changed"] += ch
        else:
            diff["prefilled_n"] += 1; diff["prefilled_changed"] += ch
        d.update(labels=[int(v) for v in a], fen=labels_to_fen(a), label_source="human", label_checked_by=checked_by)
        capture_format().validate(d)
        (p.parent / f"board_{d['board_id']}.json").write_text(json.dumps(d))
        p.unlink()
        done.append(d["board_id"])
    log(f"finished {len(done)} boards, {len(left)} left as drafts; prefill bias check: {diff}")
    return done, left, diff


# ------------------------------------------------------------------------------------------------ Mode B: the robot scrambles the board
def plan_scramble(cur, target, tray_cap=34):
    """Moves that turn `cur` (64 classes) into `target`, as the robot would do them: [(kind, piece class, from, to)], kind in square_to_square | square_to_tray | tray_to_square.
    Squares that already hold the right class stay. A target square occupied by a wrong piece is cleared to the tray first; pieces are matched to the nearest same-class source.
    Ground truth = this log (label_source placement_log) once each place passed its grasp check; a failed or uncertain place sets `uncertain` for the human."""
    cur, target = list(cur), list(target)
    moves = []
    avail = {c: [s for s in range(64) if cur[s] == c and target[s] != c] for c in range(1, 13)}     # movable pieces of each class (not in place)
    need = [s for s in range(64) if target[s] != 0 and cur[s] != target[s]]
    for s in need:
        c = target[s]
        if cur[s] != 0:
            moves.append(("square_to_tray", cur[s], s, None)); avail.setdefault(cur[s], [])
            cur[s] = 0
        src = [x for x in avail.get(c, []) if cur[x] == c and target[x] != c]
        if src:
            x = min(src, key=lambda x: abs(x // 8 - s // 8) + abs(x % 8 - s % 8))
            moves.append(("square_to_square", c, x, s)); cur[x] = 0
        else:
            moves.append(("tray_to_square", c, None, s))
        cur[s] = c
    for s in range(64):
        if cur[s] != 0 and target[s] == 0:
            moves.append(("square_to_tray", cur[s], s, None)); cur[s] = 0
    return moves


def random_board(rng, kind="mixed", inventory=None):
    """Truth class vector for a scramble: 'mixed' = a realistic piece count (16-32) of random classes (illegal allowed), 'legal' = random legal-play position; 'sparse' is
    deliberately NOT offered: mostly-empty boards certify nothing. `inventory` {class: count} caps the physical set (default 1 set + 1 spare queen per colour)."""
    inv = inventory or {1: 8, 2: 2, 3: 2, 4: 2, 5: 2, 6: 1, 7: 8, 8: 2, 9: 2, 10: 2, 11: 2, 12: 1}
    t = np.zeros(64, int)
    if kind == "legal":
        from .sim_eval import truth_board
        return truth_board("legal", rng)
    pool = [c for c, n in inv.items() for _ in range(n)]
    k = int(rng.integers(16, min(32, len(pool)) + 1))
    sqs = rng.choice(64, k, replace=False)
    pcs = rng.choice(len(pool), k, replace=False)
    for s, i in zip(sqs, pcs):
        t[s] = pool[i]
    return t


# ------------------------------------------------------------------------------------------------ throughput model
def throughput(robot_s, n_views, human_scramble_s=60.0, label_s=75.0, grab_s=1.5, settle_s=0.7, lamp_every=10, lamp_s=90.0, move_s=None, n_moves=None):
    """Boards per hour. A: serial human + robot (the arm must be home while the human works): scramble + robot (motion + per-view settle/grab + fixed grabs) + labelling (64 squares at ~1.2 s with
    prefill) + lamp changes every N boards. B: robot scramble n_moves x move_s (+ the same capture), human only confirms flagged squares and changes lamps."""
    cap = robot_s + n_views * (settle_s + grab_s) + 2 * grab_s
    a = human_scramble_s + cap + label_s + lamp_s / lamp_every
    out = dict(capture_s=cap, A_board_s=a, A_boards_per_hour=3600 / a, A_human_share=(human_scramble_s + label_s + lamp_s / lamp_every) / a)
    if move_s is not None:
        b = n_moves * move_s + cap + 20.0 + lamp_s / lamp_every
        out.update(B_board_s=b, B_boards_per_hour=3600 / b, B_n_moves=n_moves, B_move_s=move_s)
    return out


# ------------------------------------------------------------------------------------------------ CLI
PROCEDURE = """CAPTURE SESSION (Mode A), operator procedure. Dry-run validated in the twin; do NOT use on the arm before the arm smoke test (#177) passes.
 0. Once per session: lamp, set and board are the SESSION. Note lamp name and lux (phone app). Check calibration is current (the fixed cameras must not have moved since calib/ was
    written: if either was bumped, re-run the ChArUco calibration first; capture refuses stale `calib_version` mixes at analysis time).
 1. Arm parked at home, torque as for a normal run. Cameras locked (exposure, white balance).
 2. Scramble the board by hand in about a minute: random pieces on random squares, ILLEGAL positions welcome (no kings, several queens, pawns on rank 1/8). 16-32 pieces, never a
    mostly empty board. Spare pieces in the trays. Hands and arms out of the frame.
 3. Start the capture for this board (`capture sim` in the twin; the rig adapter after #177). The arm visits the fixed set of wrist views and returns home. Keep clear until it is home.
 4. Label with label_ui (tools/label_ui/run.sh <queue> <answers>): every square, 64 per board; `1` accepts the prefilled guess; `x` = can't tell, `g` = bad frame (the board then stays a
    draft). About 10% of boards come WITHOUT guesses (blind): label those honestly too; they measure whether prefill makes you accept the reader's mistakes.
 5. Every N boards (default 10) the tool asks you to CHANGE THE LAMP SETUP (different lamp, position, brightness) and starts a new session id. Also change the piece SET, and the day,
    as often as you can: boards from one sitting are correlated and count less.
 6. Targets: 72 boards (lower bound, 95%) then 367 (lower bound, 99%); each observed shared error about doubles the count. Never delete a board that looks like a reader failure.
"""


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("sim", help="dry run in the physics twin (never the real arm): scramble -> capture -> label -> validate")
    s.add_argument("--boards", type=int, default=3)
    s.add_argument("--out", required=True)
    s.add_argument("--lib", default=str(Path.home() / ".cache/claude-scratch/percep-probe/lib.npz"))
    s.add_argument("--coverage", default=None, help="cached coverage set (.npz); built and saved when absent")
    s.add_argument("--seed", type=int, default=0)
    s.add_argument("--variant", default="measured", choices=("measured", "official"), help="camera hardware in the twin")
    c = sub.add_parser("coverage", help="plan the fixed wrist coverage set for this rig's twin (needs a wrist library from wrist_library.py)")
    c.add_argument("--config", default=None)
    c.add_argument("--lib", required=True)
    c.add_argument("--out", required=True)
    c.add_argument("--variant", default="measured", choices=("measured", "official"))
    r = sub.add_parser("run", help="capture loop through the runner's Session: DRY unless --real --i-am-at-the-robot")
    r.add_argument("--config", default=None)
    r.add_argument("--coverage", required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--boards", type=int, default=1)
    r.add_argument("--frames", default=None, help="dry run: dir with overhead.jpg, diagonal.jpg, wrist.jpg (default: calib/empty_ref + a hand-eye wrist frame)")
    r.add_argument("--set", default="stock_plastic")
    r.add_argument("--lamp", default="unspecified")
    r.add_argument("--lux", type=float, default=None)
    r.add_argument("--lamp-every", type=int, default=10)
    r.add_argument("--no-prompt", action="store_true", help="do not wait for the human (dry runs, tests)")
    r.add_argument("--record", default=None)
    r.add_argument("--real", action="store_true", help="REAL ARM (after the arm smoke test): needs --i-am-at-the-robot")
    r.add_argument("--i-am-at-the-robot", dest="i_am_at_the_robot", action="store_true")
    v = sub.add_parser("validate", help="validate every board_*.json under a directory with percep-model's capture_format")
    v.add_argument("root")
    sub.add_parser("procedure", help="print the operator procedure")
    t = sub.add_parser("throughput", help="boards per hour from measured times")
    t.add_argument("--robot-s", type=float, required=True)
    t.add_argument("--views", type=int, required=True)
    t.add_argument("--move-s", type=float, default=None)
    t.add_argument("--moves", type=int, default=20)
    a = ap.parse_args(argv)
    if a.cmd == "procedure":
        print(PROCEDURE)
    elif a.cmd in ("coverage", "run"):
        from . import capture_real as CR
        CR.cmd_coverage(a) if a.cmd == "coverage" else CR.cmd_run(a)
    elif a.cmd == "validate":
        cf = capture_format()
        n = 0
        for p in sorted(Path(a.root).rglob("board_*.json")):
            cf.validate(json.loads(p.read_text())); n += 1
        print(f"{n} boards valid")
    elif a.cmd == "throughput":
        print(json.dumps(throughput(a.robot_s, a.views, move_s=a.move_s, n_moves=a.moves), indent=1))
    else:
        from .capture_sim import run_sim
        run_sim(a)


if __name__ == "__main__":
    main()
