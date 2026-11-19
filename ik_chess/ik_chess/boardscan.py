"""Periodic board check with the overhead + diagonal cameras (metrology's locate_pieces): which pieces stand more than 3 mm off their square centre?

What the robot has: two rendered camera images (sensor noise), ESTIMATED camera calibrations (small error), the position (python-chess), the board
corners (SIM SHORTCUT, flagged: true corners projected + 0.4 px noise, as in metrology_sim; the real finder needs the BoardNet checkpoint), and a piece
profile built from the piece set (SIM SHORTCUT: the set's true profile; a real run uses the measured scene profile).
Use: BoardScan(world).scan(board) -> {square: dict(dx_mm, dy_mm, magnitude_mm, sigma_mm, conf, off_centre, ...)}."""
from __future__ import annotations

import sys
from pathlib import Path

import chess
import mujoco
import numpy as np

_ROOT = Path(__file__).resolve().parents[2]
for _p in (_ROOT / "src", _ROOT / "src" / "robot", _ROOT / "ik_chess" / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from .pieces import profile_points  # noqa: E402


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

    def _profile(self):
        L = self.w.L
        pcs = {}
        for letter, typ in (("K", "king"), ("Q", "queen"), ("R", "rook"), ("B", "bishop"), ("N", "knight"), ("P", "pawn")):
            pts = profile_points(typ, L.piece_scale, L.piece_set)
            from .geometry import PIECE_SETS
            prof = [[float(z), float(r)] for z, r in pts[1:-1]]
            h = float(PIECE_SETS[L.piece_set][typ]["h"] * L.piece_scale)
            if letter == "N":                      # knights: fit only the round base collar (a lathe shape); the asymmetric head is ignored
                cut = 0.020 * L.piece_scale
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
        bm, _ = self.B.refine_board(images, self.cams_est, corners, self.size)
        est = self.LC.locate_pieces(images, self.cams_est, bm, self.profile, position, self.size, corner_px=corners)
        self.n_scans += 1
        return est

    def flagged(self, position, min_conf=0.4, max_n=8, min_mag_mm=3.0):
        """Squares to re-centre, most displaced first: off_centre flag, conf >= min_conf (knights and low-confidence pieces are left to the wrist look)."""
        est = self.scan(position)
        out = [(sq, e) for sq, e in est.items() if not sq.startswith("_") and e.get("off_centre") and e.get("conf", 0) >= (0.25 if e.get("letter") == "N" else min_conf) and e.get("magnitude_mm", 0) >= min_mag_mm]
        out.sort(key=lambda t: -t[1]["magnitude_mm"])
        return out[:max_n], est
