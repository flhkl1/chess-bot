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
            return None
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
