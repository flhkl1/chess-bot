"""Periodic board check with the overhead + diagonal cameras (metrology's locate_pieces): which pieces stand more than 3 mm off their square centre?

What the robot has: two rendered camera images (sensor noise), ESTIMATED camera calibrations (small error), the position (python-chess), the board
corners (SIM SHORTCUT, flagged: true corners projected + 0.4 px noise, as in metrology_sim; the real finder needs the BoardNet checkpoint), and a piece
profile built from the piece set (SIM SHORTCUT: the set's true profile; a real run uses the measured scene profile).
Use: BoardScan(world).scan(board) -> {square: dict(dx_mm, dy_mm, magnitude_mm, sigma_mm, conf, off_centre, ...)}."""
from __future__ import annotations

import sys
import time
from dataclasses import dataclass
from pathlib import Path

import chess
import mujoco
import numpy as np

_ROOT = Path(__file__).resolve().parents[2]
for _p in (_ROOT / "src", _ROOT / "src" / "robot", _ROOT / "ik_chess" / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from .pieces import profile_points  # noqa: E402


@dataclass
class ScanPolicy:
    """When the robot checks the board, and which perceived offsets it acts on (issue #112).

    Schedule (checked at the start of the robot's own turn only, never during the opponent's move): every `every_n_plies` plies, and after a capture
    or castling (their release/slide errors and neighbour nudges are the likely sources of off-centre pieces). Decision: a piece is re-centred only when its
    PERCEIVED offset exceeds `thresh_mm` AND exceeds `k_sigma` times its own measured sigma (an offset inside the noise is not an offset), and the
    detection confidence is high enough (knights: their asymmetric head makes the base fit weaker, so a lower floor)."""
    every_n_plies: int = 6
    after_capture: bool = True
    after_castle: bool = True
    square_mm: float = 57.0               # the board's square side: every threshold SCALES with it (never fixed mm)
    trigger_frac: float = 0.10            # re-centre pieces off by at least this fraction of the square (5.7 mm at 57 mm): visibly off-centre, above the scan error (median 2.0, p95 4.5 mm) and the normal placement p95 (3.3-4.3 mm at mu 0.3)
    confirm_frac: float | None = 0.70     # the wrist look must measure at least this fraction of the trigger before the arm grasps (about 4 mm at 57 mm squares); None = no gate
    k_sigma: float = 2.0
    min_conf: float = 0.4
    min_conf_knight: float = 0.25
    max_n: int = 3
    check_first_turn: bool = False        # cb-rix3: also check at ply 0 (the robot's first own turn). Off by default (a fresh set-up); ON for the j'adoube-first planner: a position that starts off-centre (a person set it, or a one-move case from a FEN) must be straightened BEFORE the first move, not only from ply 1
    recentre_knights: bool = False        # a knight's offset from the base-collar fit is unreliable (g1 reads 9-14 mm off when it is 3 mm): never grasp one on the scan alone

    @property
    def thresh_mm(self) -> float:
        return self.trigger_frac * self.square_mm

    @property
    def confirm_mm(self):
        return None if self.confirm_frac is None else self.confirm_frac * self.thresh_mm

    def due(self, ply: int, prev_kind: str | None) -> str | None:
        """Why a check is due at the start of the turn at `ply` (0-based count of plies already played), or None."""
        if ply <= 0:
            return "first_turn" if self.check_first_turn else None
        if prev_kind == "capture" and self.after_capture:
            return "after_capture"
        if prev_kind == "castle" and self.after_castle:
            return "after_castle"
        if self.every_n_plies > 0 and ply % self.every_n_plies == 0:
            return "periodic"
        return None

    def hover_confirms(self, off_mm: float, score: float, min_score: float = 0.12) -> bool:
        """Does the wrist look at the hover justify the grasp? Needs a usable look (score) and a measured offset of at least `confirm_mm`."""
        return self.confirm_mm is None or (score > min_score and off_mm >= self.confirm_mm)

    def select(self, est: dict, exclude=()) -> list:
        """[(square, estimate)] to re-centre, most displaced first, from a locate_pieces result."""
        out = []
        for sq, e in est.items():
            if sq.startswith("_") or sq in exclude or e.get("found") is False:
                continue
            if e.get("letter") == "N" and not self.recentre_knights:
                continue
            mag, sig = float(e.get("magnitude_mm", 0.0)), float(e.get("sigma_mm", 0.0))
            floor = self.min_conf_knight if e.get("letter") == "N" else self.min_conf
            if mag > self.thresh_mm and mag > self.k_sigma * sig and e.get("conf", 0.0) >= floor:
                out.append((sq, e))
        out.sort(key=lambda t: -t[1]["magnitude_mm"])
        return out[:self.max_n]


class BoardScan:
    def __init__(self, world, size=(1280, 720), seed=0, cal_rot_deg=0.3, cal_trans_mm=1.0, noise_sigma=2.0, corner_noise_px=0.4):
        import metrology_sim as MS
        from scene_metrology import board as B, locate as LC
        self.MS, self.B, self.LC = MS, B, LC
        self.w, self.size = world, size
        self.rng = np.random.default_rng(7000 + seed)
        self.noise_sigma, self.corner_noise_px = noise_sigma, corner_noise_px
        self.r = mujoco.Renderer(world.m, size[1], size[0])
        self.cams_est = {}
        for cn in ("overhead", "diag"):
            self.cams_est[cn] = MS.perturb_camera(MS.mj_camera(world, cn, size), self.rng, cal_rot_deg, cal_trans_mm)   # calibration with a small error, fixed for the run
        self._truecams = {cn: MS.mj_camera(world, cn, size) for cn in ("overhead", "diag")}
        self.profile = self._profile()
        self.n_scans = 0
        self.last_compute_s = 0.0

    def _profile(self):
        L = self.w.L
        pcs = {}
        for letter, typ in (("K", "king"), ("Q", "queen"), ("R", "rook"), ("B", "bishop"), ("N", "knight"), ("P", "pawn")):
            pts = profile_points(typ, L.piece_scale, L.piece_set)
            from .geometry import PIECE_SETS
            prof = [[float(z), float(r)] for z, r in pts[1:-1]]
            h = float(PIECE_SETS[L.piece_set][typ]["h"] * L.piece_scale)
            if letter == "N":                      # knights: fit only the round base collar (a lathe shape); the asymmetric head is ignored
                cut = 0.020 * L.piece_scale                 # the native knight's round collar height x the SET's absolute scale (not a board-derived scale)
                prof = [p for p in prof if p[0] <= cut] or prof[:3]
                h = float(prof[-1][0])
            pcs[letter] = dict(height=h, profile=prof)
        return dict(pieces=pcs)

    def scan(self, position: chess.Board):
        w, MS = self.w, self.MS
        mujoco.mj_forward(w.m, w.d)
        images, corners = {}, {}
        cs = MS.true_corners_mm(w.L)
        for cn in ("overhead", "diag"):
            self.r.update_scene(w.d, camera=cn)
            images[cn] = MS.sensor(self.r.render().copy(), self.rng, self.noise_sigma)
            px = self._truecams[cn].project(np.array([cs[k] for k in ("a1", "h1", "h8", "a8")]), distort=False)
            corners[cn] = px + self.rng.normal(0, self.corner_noise_px, px.shape)
        t0 = time.perf_counter()
        bm, _ = self.B.refine_board(images, self.cams_est, corners, self.size)
        est = self.LC.locate_pieces(images, self.cams_est, bm, self.profile, position, self.size, corner_px=corners)
        self.last_compute_s = time.perf_counter() - t0          # perception compute only (the sim render is not part of the real cost)
        self.n_scans += 1
        return self.mark_not_found(est)

    @staticmethod
    def mark_not_found(est):
        """Every square gets a finite estimate or an explicit not-found: a NaN offset/sigma/conf (an empty ray set in the fit) must neither pass nor
        silently fail a comparison. Not-found squares: found=False, conf 0, sigma inf, never off_centre; their squares are listed in est['_meta']['not_found']."""
        nf = []
        for sq, e in est.items():
            if sq.startswith("_"):
                continue
            ok = all(np.isfinite(float(e.get(k, np.nan))) for k in ("dx_mm", "dy_mm", "magnitude_mm", "sigma_mm", "conf"))
            e["found"] = bool(ok)
            if not ok:
                e.update(conf=0.0, off_centre=False, magnitude_mm=0.0, dx_mm=0.0, dy_mm=0.0, sigma_mm=float("inf"))
                nf.append(sq)
        est.setdefault("_meta", {})["not_found"] = nf
        return est

    def flagged(self, position, min_conf=0.4, max_n=8, min_mag_mm=3.0):
        """Squares to re-centre, most displaced first: off_centre flag, conf >= min_conf (knights and low-confidence pieces are left to the wrist look)."""
        est = self.scan(position)
        out = [(sq, e) for sq, e in est.items() if not sq.startswith("_") and e.get("off_centre") and e.get("conf", 0) >= (0.25 if e.get("letter") == "N" else min_conf) and e.get("magnitude_mm", 0) >= min_mag_mm]
        out.sort(key=lambda t: -t[1]["magnitude_mm"])
        return out[:max_n], est


# ---- cb-rix3: what the planner BELIEVES about where the pieces stand --------------------------------------------------------------------------------------------------------------------
SCAN_SCALE_MM = 1.8        # per-axis sigma of the overhead+diagonal scan's position error (Rayleigh radial: median 2.1 mm, p95 4.4 mm; measured: median 2.0, p95 4.5 mm, jadoube_gate.py / #112)
SCAN_KNIGHT_MM = 4.0       # a knight's asymmetric head makes the base fit weak (g1 read 9-14 mm off when it was 3 mm): its own, larger sigma


class NoiseScan:
    """Simulator stand-in for BoardScan (same interface: scan / flagged / last_compute_s / n_scans) that costs no render: the TRUE position of every piece standing on a square plus the
    scan's calibrated error (SCAN_SCALE_MM; knights SCAN_KNIGHT_MM), each estimate carrying its own sigma. Used by the evaluation of the three planners (docs/OFFSET_AWARE_PREREG.md);
    BoardScan itself (renders + locate_pieces) validates the noise model on a subset."""

    def __init__(self, world, seed=0, scale_mm=SCAN_SCALE_MM, knight_mm=SCAN_KNIGHT_MM, off_centre_mm=3.0):
        self.w, self.rng = world, np.random.default_rng([seed, 4242])
        self.scale_mm, self.knight_mm, self.off_centre_mm = scale_mm, knight_mm, off_centre_mm
        self.last_compute_s = 0.0
        self.n_scans = 0

    def scan(self, position=None):
        w, est = self.w, {}
        for n, wh in w.where.items():
            if wh[0] != "sq":
                continue
            sq, letter = wh[1], w.typ[n]
            c = w.L.square_xy(sq)
            s_ = self.knight_mm if letter == "N" else self.scale_mm
            d = (w.pos(n)[:2] - c) * 1000.0 + self.rng.normal(0.0, s_, 2)
            mag = float(np.hypot(*d))
            est[sq] = dict(dx_mm=float(d[0]), dy_mm=float(d[1]), magnitude_mm=mag, sigma_mm=float(s_), conf=0.9, letter=letter, found=True, off_centre=bool(mag > self.off_centre_mm), name=n)
        est["_meta"] = dict(not_found=[])
        self.n_scans += 1
        return est

    def flagged(self, position, min_conf=0.4, max_n=8, min_mag_mm=3.0):
        est = self.scan(position)
        out = [(sq, e) for sq, e in est.items() if not sq.startswith("_") and e["off_centre"] and e["magnitude_mm"] >= min_mag_mm and e["letter"] != "N"]
        out.sort(key=lambda t: -t[1]["magnitude_mm"])
        return out[:max_n], est


class Percept:
    """The planner's view of the pieces for one ply (sets world.perceived, read by motion.Clearance / Motion.obstacles / Player.estimate; belief only, the physics stays the truth).
        centres  every piece on its square's centre, no margin (today's real runner)
        scan     the scan's estimate of every piece with its own sigma (the clearance margin is k x sigma); the wrist look at the hover then sets the grasped piece's position
    Both are refreshed at the start of the robot's own ply (a scan taken during the opponent's move is only a prior: his hand and his move invalidate it)."""

    def __init__(self, mode, scan=None, k_sigma=2.0):
        if mode not in ("centres", "scan"):
            raise ValueError(mode)
        if mode == "scan" and scan is None:
            raise ValueError("scan mode needs a scanner (NoiseScan or BoardScan)")
        self.mode, self.scan, self.k = mode, scan, k_sigma
        self.log = []

    def refresh(self, player):
        w = player.w
        w.perceived_k = self.k
        per = {}
        if self.mode == "centres":
            for n, wh in w.where.items():
                if wh[0] == "sq":
                    c = w.L.square_xy(wh[1])
                    per[n] = (float(c[0]), float(c[1]), 0.0)
        else:
            est = self.scan.scan(None)
            for sq, e in est.items():
                if sq.startswith("_") or not e.get("found", True):
                    continue
                n = e.get("name") or player.sq2name.get(sq)
                if n is None:
                    continue
                c = w.L.square_xy(sq)
                per[n] = (float(c[0] + e["dx_mm"] / 1000.0), float(c[1] + e["dy_mm"] / 1000.0), float(e["sigma_mm"]) / 1000.0)
        w.perceived = per
        self.log.append(dict(ply=len(player.events), n=len(per)))


# ---- #450 (percep): a perception error SHARED by a group of pieces, driven by the fixed cameras' pose error ------------------------------------------------------------------------------
def camera_shift_mm(R, t, dR_vec, dt, pts, z):
    """Where a fixed camera whose pose is wrong by a small rotation `dR_vec` (rad, rotation vector in the WORLD frame about the camera centre) and translation `dt` (m, world) puts points that
    really lie at xy `pts` (N,2, m) on the plane height z (m): the ray of each pixel is cast with the wrong pose and cut with the plane. R: camera->world (MuJoCo camera, looks along its -z),
    t: camera position. Returns (N,2) shifts in mm. A pure translation moves every piece the same; a rotation moves it by about angle x range, and varies slowly across the board."""
    import cv2
    P = np.c_[np.asarray(pts, float).reshape(-1, 2), np.full(len(pts), z)]
    dRm = cv2.Rodrigues(np.asarray(dR_vec, float).reshape(3, 1))[0]
    d_c = (P - t) @ R                                   # true viewing rays in the camera frame (rows)
    d_w = (d_c @ (dRm @ R).T)                           # the same pixels cast with the wrong pose
    t_e = np.asarray(t, float) + np.asarray(dt, float)
    s = (z - t_e[2]) / d_w[:, 2]
    Pe = t_e + d_w * s[:, None]
    return (Pe[:, :2] - P[:, :2]) * 1000.0


# per-camera pose error presets (1-sigma per axis: rotation deg, translation mm; COMMON = the same error on every camera, the touch calibration of the camera-to-arm transform).
# Magnitudes follow the #433 error budget (results/marker_registration): fixed 'typical' = run_geometry_mc.CAL (0.15 deg / 1.5 mm per camera, 0.35 deg / 1.5 mm common); marker tiles
# touch-calibrated at 1.5 mm give a board error of about 1.6 mm median, so a quarter of that pose error; 'observed' reproduces the real shift of Jack's rig (-2.5, +8.7) mm (#439) in size.
CAM_ERROR = {"tiles": dict(rot=0.04, trans=0.4, crot=0.08, ctrans=0.4), "fixed_good": dict(rot=0.05, trans=0.5, crot=0.2, ctrans=1.0),
             "fixed_typical": dict(rot=0.15, trans=1.5, crot=0.35, ctrans=1.5), "observed": dict(rot=0.16, trans=1.6, crot=0.32, ctrans=1.6)}


class GroupShiftScan(NoiseScan):
    """NoiseScan whose estimates carry a perception error SHARED by every piece (the real rig's finding, #439/#450): the fixed cameras' pose error is drawn ONCE (a camera that is a little off
    is off the same way for the whole game) and shifts each piece's believed position by the same vector, plus the usual independent per-piece noise.
        shift_mm=(dx, dy)  a literal common shift of every piece (e.g. the measured (-2.5, +8.7)); exact.
        cam='fixed_typical' | 'tiles' | ...  or a dict(rot, trans, crot, ctrans): the shift is `camera_shift_mm` of the world's overhead and diagonal cameras with those pose errors, averaged over the
                           two cameras (the two-view estimate); it varies slowly across the board (rotation x range) but is nearly common to neighbours.
        group=None | set of squares: the shift applies to these pieces only (a group); None = every piece.
    `last_shift_mm` is the (name -> shift) of the latest scan, for tests."""

    def __init__(self, world, seed=0, shift_mm=None, cam=None, group=None, **kw):
        super().__init__(world, seed=seed, **kw)
        self.group = None if group is None else set(group)
        self.shift_mm, self.cam, self.last_shift_mm = shift_mm, cam, {}
        self.cam_err = None
        if cam is not None:
            from .vision import cam_pose
            p = CAM_ERROR[cam] if isinstance(cam, str) else cam
            rng = np.random.default_rng([seed, 450])
            cr, ct = rng.normal(0, np.radians(p["crot"]), 3), rng.normal(0, p["ctrans"] * 1e-3, 3)
            self.cams = []
            for name in ("overhead", "diag"):
                R, t = cam_pose(world, name)
                self.cams.append((R, t, cr + rng.normal(0, np.radians(p["rot"]), 3), ct + rng.normal(0, p["trans"] * 1e-3, 3)))
            self.cam_err = p

    def shift_for(self, xy, z):
        """(2,) mm shift of a piece truly at xy (m) at height z."""
        if self.shift_mm is not None:
            return np.asarray(self.shift_mm, float)
        return np.mean([camera_shift_mm(R, t, dr, dt, [xy], z)[0] for R, t, dr, dt in self.cams], axis=0)

    def scan(self, position=None):
        est = super().scan(position)
        self.last_shift_mm = {}
        for sq, e in est.items():
            if sq.startswith("_") or (self.group is not None and sq not in self.group):
                continue
            p = self.w.pos(e["name"])
            s = self.shift_for(p[:2], float(p[2]))
            e["dx_mm"] += float(s[0])
            e["dy_mm"] += float(s[1])
            e["magnitude_mm"] = float(np.hypot(e["dx_mm"], e["dy_mm"]))
            e["off_centre"] = bool(e["magnitude_mm"] > self.off_centre_mm)
            self.last_shift_mm[e["name"]] = s
        return est
