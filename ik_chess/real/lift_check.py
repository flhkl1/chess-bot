"""After-lift wrist-camera check: is the piece still in the jaws? LOG-ONLY (it never stops, slows or changes the arm).

Why not colour or position: the jaw stalls at the queen's width even when the gripper is empty (nov21 15:47), the fingertip
colour changed at 16:01 and the black pieces sit in dim light (18:45). So the check is geometric and temporal.

Method. The wrist camera looks down the fingers; the jaw fingertips are in the lower middle of the image and a held piece fills
the gap between them. That ROI is fixed in the gripper frame, so a held piece stays put in the image while the background
(board, room) moves as the arm lifts and carries. An empty gripper shows scenery in the ROI that moves with the background.
So: take 3 frames FRAME_GAP_S (0.53 s) apart, blur and reduce them, and compute the zero-shift normalised
cross-correlation of the Sobel gradient magnitude inside the ROI for each consecutive pair (gradient magnitude, because it is
insensitive to exposure and to the piece colour). The score is the mean over the pairs: high = the ROI content did not move =
held. If the background itself did not change (arm not moving yet) the check says "undetermined" (held=None).

Constants carry their provenance. Method, numbers and limits: docs/lift_check.md (data: nov21 wrist videos, local only).
"""
from __future__ import annotations

import time

import numpy as np

SIZE = (320, 180)                 # (w, h) the frame is reduced to; 1280x720 wrist frames -> /4
# ROI as fractions (x0, x1, y0, y1) of the frame: the gap between the two fingertips, from the contact line up to the crown.
# Read off the nov21 wrist frames (queen and pawn centred at x 0.50-0.55, y 0.60-0.95; fingertips at x < 0.45 and x > 0.63).
ROI = (0.46, 0.62, 0.55, 0.97)
BG_ROWS = 0.45                    # the top 45 % of the image is the background reference (never touched by the jaws or a held piece)
FRAME_GAP_S = 8 / 15.0            # time between the frames of a pair: 8 frames at the 15 fps recorder rate (largest train-run gap between held and empty scores of 3, 5, 8, 10 frames)
N_FRAMES = 3                      # frames per check (2 pairs)
BG_STILL = 0.90                   # mean background correlation above this = the scene did not change: undetermined
HELD_THRESHOLD = 0.29             # score > this = held; fitted on the TRAIN runs only (ik_chess/scripts/lift_check_eval.py --fit), see docs/lift_check.md
GRAB_TIMEOUT_S = 1.0


def prepare(frame, rgb=False):
    """Frame (HxWx3 uint8, BGR unless rgb=True, or HxW gray) -> blurred float32 gray image of size SIZE. Raises on bad input."""
    import cv2
    a = np.asarray(frame)
    if a.ndim == 3 and a.shape[2] == 3:
        a = cv2.cvtColor(np.ascontiguousarray(a), cv2.COLOR_RGB2GRAY if rgb else cv2.COLOR_BGR2GRAY)
    elif a.ndim != 2:
        raise ValueError("frame must be HxW or HxWx3")
    if a.shape[0] < 8 or a.shape[1] < 8:
        raise ValueError("frame too small")
    a = cv2.resize(a, SIZE, interpolation=cv2.INTER_AREA)
    return cv2.GaussianBlur(a, (5, 5), 0).astype(np.float32)


def roi_box(roi=ROI, size=SIZE):
    """ROI fractions -> integer pixel box (x0, x1, y0, y1) in an image of `size` (w, h); at least 2 px each way, clipped to the image."""
    w, h = size
    x0, x1 = int(round(roi[0] * w)), int(round(roi[1] * w))
    y0, y1 = int(round(roi[2] * h)), int(round(roi[3] * h))
    x0, y0 = max(0, min(x0, w - 2)), max(0, min(y0, h - 2))
    return x0, max(x0 + 2, min(x1, w)), y0, max(y0 + 2, min(y1, h))


def _grad(g):
    import cv2
    return np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))


def ncc(a, b):
    """Zero-shift normalised cross-correlation of two equal-shape arrays in [-1, 1]; 0 when either is flat."""
    a = np.asarray(a, np.float64).ravel()
    b = np.asarray(b, np.float64).ravel()
    a = a - a.mean()
    b = b - b.mean()
    d = np.sqrt((a * a).sum() * (b * b).sum())
    return float((a * b).sum() / d) if d > 1e-9 else 0.0


def pair_stability(g0, g1, roi=ROI):
    """-> (roi_score, bg_score) of two prepared images: gradient-magnitude NCC inside the ROI, and plain NCC of the background rows."""
    x0, x1, y0, y1 = roi_box(roi, (g0.shape[1], g0.shape[0]))
    rows = max(2, int(BG_ROWS * g0.shape[0]))
    return ncc(_grad(g0)[y0:y1, x0:x1], _grad(g1)[y0:y1, x0:x1]), ncc(g0[:rows], g1[:rows])


def score_prepared(images, roi=ROI):
    """List of >= 2 prepared images (oldest first) -> (mean ROI score, mean background score, per-pair ROI scores)."""
    pairs = [pair_stability(a, b, roi) for a, b in zip(images[:-1], images[1:])]
    return float(np.mean([p[0] for p in pairs])), float(np.mean([p[1] for p in pairs])), [p[0] for p in pairs]


def decide(score, bg, threshold=HELD_THRESHOLD, bg_still=BG_STILL):
    """-> True (held), False (empty) or None (undetermined: the background did not move)."""
    if bg > bg_still:
        return None
    return bool(score > threshold)


def piece_in_jaws(frames, roi=ROI, threshold=HELD_THRESHOLD, bg_still=BG_STILL, rgb=False):
    """Frames (>= 2 consecutive wrist frames, oldest first, about FRAME_GAP_S apart, taken while the arm lifts/carries) -> (held, score, features).
    held is True / False / None (None = undetermined: too few frames, bad input, or the background did not move). Never raises."""
    try:
        frames = list(frames)
        if len(frames) < 2:
            return None, 0.0, {"reason": "need at least 2 frames", "n_frames": len(frames)}
        imgs = [prepare(f, rgb) for f in frames]
        score, bg, per = score_prepared(imgs, roi)
        held = decide(score, bg, threshold, bg_still)
        return held, score, {"n_frames": len(frames), "pair_scores": [round(p, 3) for p in per], "bg": round(bg, 3), "threshold": threshold,
                             "reason": "background did not move" if held is None else ""}
    except Exception as e:      # noqa: BLE001  (a diagnostic must never raise into the run)
        return None, 0.0, {"reason": f"error: {type(e).__name__}: {str(e)[:60]}"}


class LiftCheckHook:
    """Replayer hook (called as hook("tick", (i, q_cmd, q_meas, phase))): during the 'lift' phase it grabs N_FRAMES wrist frames FRAME_GAP_S apart
    (one camera grab each, reduced at once to a small gray image) and, when it has them, appends {"event": "lift_check", ...} through `log(kind, **fields)`
    (the Recorder's `event`). LOG-ONLY: it never returns anything to the replayer, never raises, and does one frame grab at most every FRAME_GAP_S.
    `grab()` returns the newest wrist frame as an RGB array (the camera's `latest(raw=True)`)."""

    def __init__(self, grab, log, now=time.monotonic, n_frames=N_FRAMES, gap_s=FRAME_GAP_S, rgb=True):
        self.grab, self.log, self.now, self.n, self.gap, self.rgb = grab, log, now, int(n_frames), float(gap_s), rgb
        self.reset()

    def reset(self):
        self._imgs, self._t_last, self._done, self._in_lift, self._tick0 = [], None, False, False, None

    def __call__(self, kind, x):
        try:
            if kind != "tick":
                return
            i, phase = x[0], (x[3] if len(x) > 3 else "")
            if phase != "lift":
                if self._in_lift and not self._done:
                    self._emit("phase ended before enough frames")
                self.reset()
                return
            if not self._in_lift:
                self._in_lift, self._tick0 = True, i
            if self._done:
                return
            t = self.now()
            if self._t_last is not None and t - self._t_last < self.gap:
                return
            self._t_last = t
            self._imgs.append(prepare(self.grab(), self.rgb))
            if len(self._imgs) >= self.n:
                self._emit("")
        except Exception:       # noqa: BLE001  (log-only: nothing here may reach the run)
            self._done = True

    def _emit(self, why):
        self._done = True
        try:
            if len(self._imgs) < 2:
                self.log("lift_check", held=None, score=None, reason=why or "too few frames", tick=self._tick0)
                return
            score, bg, per = score_prepared(self._imgs)
            held = decide(score, bg)
            self.log("lift_check", held=held, score=round(score, 3), bg=round(bg, 3), pairs=[round(p, 3) for p in per], threshold=HELD_THRESHOLD,
                     n_frames=len(self._imgs), tick=self._tick0, reason=("background did not move" if held is None else why), log_only=True)
        except Exception:       # noqa: BLE001
            pass
