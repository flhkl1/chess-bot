"""Per-frame tone correction of the overhead frame, with the board's known-empty squares as the reference (#603, proposed by
Yuan on #439). Off by default: calib/ik_real_long.json  "setup": {"tone_correct": true}  (or a dict, see `settings`).

Why: in the evening light the overhead reader misread squares (the first Stockfish game stopped after one ply; 10 squares went on
--ignore). calib/camera_color.json locks exposure and gain from a daytime measurement, but the C920 drifts anyway (#536), and
the lamp is uneven. Nothing adjusted the brightness per frame. The board itself is the reference: the game knows which squares
are empty, and a light empty square should read LIGHT (200, white_balance.TARGET), a dark one DARK.

The model (the same gain and gamma on all three channels, so the white balance survives):
    v1  = v / m(x, y)               m: the level of an empty light square at that place, a smooth map fitted over the board
    out = LIGHT * v1 ** gamma       gamma from the dark squares: dark / light  ->  DARK
so an empty light square lands at LIGHT, an empty dark one at DARK, and everything else (pieces, hands) is carried along by
the same curve. The fit uses ONLY the squares the game says are empty, with a robust (Huber, then Tukey) polynomial fit of
log m over the light squares' centres, so a hand, the arm or a piece the game does not know about does not break it. The
polynomial's degree follows the coverage (a plane or a constant when the empty squares span too little), and outside the
squares used the map stays at the edge value (no extrapolation: at the start position only ranks 3 to 6 are empty).

It cannot undo clipping (squares at 255) or the noise of gain 255: those squares are dropped from the fit, and with too few
left the frame is returned UNCHANGED (info["applied"] is False and says why). #536's exposure lock is still needed.
Cost: about one 1280 x 720 frame of float maths (tens of ms on a CPU), the fit itself under a millisecond.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

LIGHT = 200.0                 # white_balance.TARGET: the light squares' brightest channel (of 255), the daytime level
DARK = 60.0                   # the dark squares' daytime level. A PLACEHOLDER until measured on a daytime frame (setup "tone_correct": {"dark": ...})
CLIP = 245.0                  # a square whose brightest channel median is above this is clipped, not a reference
MIN_LEVEL = 12.0              # below this a square is black noise, not a reference
GAMMA = (0.4, 3.0)            # fitted gammas outside this are not believed (dark squares clipped or lost): gamma stays 1
PATCH = 0.3                   # a reference patch is the square's centre +- PATCH squares
EXTEND = 0.75                 # board [-1, 1] units (a square is 0.25): 3 squares beyond the empty squares used (at the start position ranks 1-2 and 7-8 lie 2-3 squares out)
SPAN = 2.0                    # and the map never leaves [min / SPAN, max * SPAN] of the levels fitted
MAX_RATIO = 0.92              # dark / light above this: not separable (clipping, no contrast), gamma stays 1


@dataclass
class Settings:
    light: float = LIGHT
    dark: float = DARK
    min_light: int = 4        # fewest usable empty light squares to fit anything
    min_dark: int = 3         # fewest usable empty dark squares to fit a gamma


def settings(value) -> Settings | None:
    """setup["tone_correct"]: absent / false / null = off, true = defaults, a dict = defaults with these keys changed."""
    if not value:
        return None
    if value is True:
        return Settings()
    if isinstance(value, dict) and value.get("enabled", True) is not False:
        return Settings(**{k: v for k, v in value.items() if k in Settings.__dataclass_fields__})
    return None


def is_light(sq: str) -> bool:
    return ("abcdefgh".index(sq[0]) + int(sq[1]) - 1) % 2 == 1          # a1 is dark


def level(patch_pixels: np.ndarray) -> float:
    """Brightest channel of the per-channel median (the way white_balance.py defines the light squares' level)."""
    return float(np.median(patch_pixels.reshape(-1, patch_pixels.shape[-1]), 0).max()) if patch_pixels.size else float("nan")


def _terms(x, y, deg):
    cols = [np.ones_like(x)]
    if deg >= 1:
        cols += [x, y]
    if deg >= 2:
        cols += [x * x, x * y, y * y]
    return np.stack(cols, 1)


def robust_polyfit(x, y, z, deg, iters=30):
    """Coefficients of a robust least-squares polynomial z(x, y): Huber warm-up, then Tukey's biweight. None if it fails."""
    A = _terms(x, y, deg)
    w = np.ones(len(z))
    coef = None
    for i in range(iters):
        sw = np.sqrt(w)
        coef = np.linalg.lstsq(A * sw[:, None], z * sw, rcond=None)[0]
        r = z - A @ coef
        scale = max(1.4826 * np.median(np.abs(r - np.median(r))), 0.01)          # at least 1 % of the level: perfect data has MAD 0
        u = np.abs(r) / scale
        w = np.where(u <= 1.345, 1.0, 1.345 / np.maximum(u, 1e-9)) if i < 8 else np.where(u < 4.685, (1 - (u / 4.685) ** 2) ** 2, 0.0)
        if w.sum() < A.shape[1] + 1:
            return None
    return coef


class ToneCorrector:
    """quads: {square: (4, 2) pixel corners of the reference patch}; corners_px: the board's outer corners a1, h1, h8, a8 in the frame."""

    def __init__(self, quads: dict, corners_px, cfg: Settings | None = None):
        self.s = cfg or Settings()
        self.quads = {sq: np.asarray(q, np.float32).reshape(-1, 2) for sq, q in quads.items()}
        src = np.asarray(corners_px, np.float32).reshape(4, 2)
        self.H = cv2.getPerspectiveTransform(src, np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], np.float32))   # pixels -> board [-1, 1]^2
        self._idx, self._shape = {}, None
        self.last: dict = {}

    @classmethod
    def from_config(cls, cfg, st: Settings | None = None):
        """From a runner Config: the board model's square corners and the calibrated overhead camera."""
        from board_geometry import load_board_model
        from .piecepose import BoardFrame, _overhead
        bm = load_board_model(cfg.board_model)
        F, cam = BoardFrame.from_model(bm), _overhead(cfg)
        d = PATCH * F.S
        quads = {}
        for sq in (f + str(r) for f in "abcdefgh" for r in range(1, 9)):
            c = F.centre(sq)
            quads[sq] = cam.project(np.stack([F.robot(c + [sx * d, sy * d])[0] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]))
        corners = cam.project(np.array([bm.corners_mm[n] for n in ("a1", "h1", "h8", "a8")], float))
        return cls(quads, corners, st or settings(getattr(cfg, "setup", {}).get("tone_correct")) or Settings())

    # -- reference squares --
    def _index(self, shape):
        if shape != self._shape:
            self._idx = {}
            for sq, q in self.quads.items():
                m = np.zeros(shape, np.uint8)
                cv2.fillPoly(m, [np.round(q).astype(np.int32)], 1)
                self._idx[sq] = np.flatnonzero(m.ravel())
            self._shape = shape
        return self._idx

    def levels(self, bgr, squares):
        """{square: (level, spread)}: brightest channel of the patch's median, and the patch's spread (a piece's edge, a hand's edge)."""
        h, w = bgr.shape[:2]
        flat, idx = bgr.reshape(h * w, -1), self._index(bgr.shape[:2])
        out = {}
        for sq in squares:
            ix = idx.get(sq)
            if ix is None or len(ix) < 12:
                continue
            px = flat[ix].astype(np.float32)
            out[sq] = (float(np.median(px, 0).max()), float(np.median(px.std(0))))
        return out

    # -- the fit --
    def fit(self, bgr, empty):
        """-> dict(applied, reason, coef, deg, box, gamma, ...). `empty`: the squares the game knows are empty."""
        s = self.s
        info = dict(applied=False, reason="", n_light=0, n_dark=0, deg=None, gamma=1.0)
        lv = self.levels(bgr, [q for q in empty if q in self.quads])
        if lv:
            sp = np.array([v[1] for v in lv.values()])
            keep = {q for q, (m, sd) in lv.items() if sd <= np.median(sp) * 2.0 + 2.0 and MIN_LEVEL <= m <= CLIP}
        else:
            keep = set()
        light = sorted(q for q in keep if is_light(q))
        dark = sorted(q for q in keep if not is_light(q))
        info.update(n_light=len(light), n_dark=len(dark))
        if len(light) < s.min_light:
            info["reason"] = f"only {len(light)} usable empty light squares (need {s.min_light})"
            return info
        X = np.array([self._board_xy(q) for q in light])
        m = np.array([lv[q][0] for q in light])
        z = np.log(m)
        deg, coef = 0, None
        for d, nterms in ((2, 6), (1, 3), (0, 1)):
            A = _terms(X[:, 0], X[:, 1], d)
            if len(light) < nterms + 3 and d > 0:
                continue
            if d > 0 and np.linalg.cond(A / np.maximum(np.abs(A).max(0), 1e-9)) > 12.0:        # the empty squares span too little for this order
                continue
            coef = robust_polyfit(X[:, 0], X[:, 1], z, d)
            if coef is not None:
                deg = d
                break
        if coef is None:
            info["reason"] = "the robust fit rejected the reference squares"
            return info
        lo, hi = X.min(0) - EXTEND, X.max(0) + EXTEND          # the map is evaluated this far beyond the reference squares, then held constant
        fitted = np.exp(_terms(X[:, 0], X[:, 1], deg) @ coef)
        info.update(deg=deg, coef=coef, box=(lo, hi), light_fit=(float(fitted.min()), float(fitted.max())),
                    light_median=float(np.median(m)), gmin=float(fitted.min() / SPAN), gmax=float(fitted.max() * SPAN))
        if fitted.min() < MIN_LEVEL * 2:
            info["reason"] = f"the light squares are too dark to correct (level {fitted.min():.0f})"
            return info
        gamma, r = 1.0, None
        if len(dark) >= s.min_dark:
            Xd = np.array([self._board_xy(q) for q in dark])
            md = np.array([lv[q][0] for q in dark])
            r = float(np.median(md / self._m(info, Xd)))
            if 0.0 < r < MAX_RATIO and 0.0 < s.dark < s.light:
                g = float(np.log(s.dark / s.light) / np.log(r))
                if GAMMA[0] <= g <= GAMMA[1]:
                    gamma = g
        info.update(applied=True, gamma=gamma, dark_ratio=r, n_dark_used=len(dark))
        return info

    def _board_xy(self, sq):
        f, r = "abcdefgh".index(sq[0]), int(sq[1]) - 1
        return ((f + 0.5) / 4.0 - 1.0, (r + 0.5) / 4.0 - 1.0)

    def _m(self, info, xy):
        """The fitted empty-light-square level at board coordinates xy (n, 2): clamped to the squares used, never extrapolated."""
        lo, hi = info["box"]
        p = np.clip(np.asarray(xy, float), lo, hi)
        return np.clip(np.exp(_terms(p[:, 0], p[:, 1], info["deg"]) @ info["coef"]), info["gmin"], info["gmax"])

    # -- apply --
    def __call__(self, bgr, empty=None):
        """The corrected frame (uint8, same shape). `empty`: squares known to be empty; None = unknown: the frame is returned unchanged."""
        self.last = info = self.fit(bgr, empty) if empty is not None else dict(applied=False, reason="no known-empty squares given", gamma=1.0)
        if not info["applied"]:
            return bgr
        h, w = bgr.shape[:2]
        gy, gx = np.mgrid[0:h:8, 0:w:8]
        pts = np.stack([gx.ravel(), gy.ravel()], 1).astype(np.float32)
        xy = cv2.perspectiveTransform(pts[None], self.H)[0]
        G = (255.0 / self._m(info, xy)).reshape(gx.shape).astype(np.float32)           # light squares -> 1 after the gain
        G = cv2.resize(G, (w, h), interpolation=cv2.INTER_LINEAR)
        v = bgr.astype(np.float32) * (G / 255.0)[..., None]
        k = np.arange(4096, dtype=np.float32) / 1024.0                                   # v1 in [0, 4)
        lut = np.clip(self.s.light * k ** info["gamma"], 0, 255).round().astype(np.uint8)
        return lut[np.minimum((v * 1024.0).astype(np.int32), 4095)]
