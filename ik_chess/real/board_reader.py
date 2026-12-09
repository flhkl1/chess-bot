"""The board reader behind play.py: which squares hold a piece, and its colour, from overhead frames.

play.py depends only on the `BoardReader` interface below, so the reader can be swapped. `YoloColourReader` is the
team's reader of 2026-11-21 (what works on the rig today): Andrew's YOLO11s on the board crop (class-agnostic boxes),
each box put on its square by fitting the measured piece solids (calib/piece_profiles.json) through the calibrated
camera. Only occupancy and colour are read, never the piece type: the game knows the types, and YOLO's names are
unreliable on this set. The colour is the brightness (Lab L) at points that must be the piece itself: its axis at 30-75 %
of a pawn's height, projected from the fitted position. On game 1's frames (95 pieces) that split white >= 202 from
black <= 117; the middle of the YOLO box (the first version) mixed in the board behind small pieces (the f7 pawn read
214, "white"). The threshold is re-fitted on every read of a known position. (ik_chess/perception/ is meant to replace
this reader behind the same interface.)
"""
from __future__ import annotations

import time
from pathlib import Path
from typing import Protocol

import chess
import cv2
import numpy as np

WEAK = 0.05                       # YOLO confidence from which a box counts as "maybe a piece" (play.SURE: as a piece)


class BoardReader(Protocol):
    """What play.Game needs from a board reader. A read is {square name: {"L": brightness (white pieces high), "conf": 0..1}}
    (more keys are allowed). Only occupancy and colour; the game knows the piece types."""
    thr: float                                                        # brightness splitting black from white pieces

    def read(self, img=None, rots=(None,)) -> dict: ...               # one read of a fresh frame
    def more(self, seen: dict) -> dict: ...                           # `seen` plus a read of another fresh frame, harder
    def calibrate(self, board: chess.Board, seen: dict) -> None: ...  # re-fit `thr` on a read of a KNOWN position
    # optional: expect(board), the position the game believes is there, before a read (board_reader.expect(); the tone correction's reference)
    def white(self, s: dict) -> bool: ...                             # is this read piece white?


def make_reader(cfg, cam, save_dir=None) -> BoardReader:
    """The reader of the real board. `cam`: the overhead camera (cameras.py); `save_dir`: every frame it judges is saved there.
    cfg.board_reader = "piecepose" picks PiecePose (piecepose.py) instead of the YOLO + brightness reader."""
    if getattr(cfg, "board_reader", "yolo_colour") == "piecepose":
        from .piecepose import PiecePoseReader
        return PiecePoseReader(cfg, lambda: rig_grab(cam), save_dir, burst=lambda n: rig_burst(cam, n))
    return YoloColourReader(cfg, lambda: rig_grab(cam), save_dir)


def expect(reader, board):
    """Tell a reader the position the game believes is on the board (readers with a tone correction use its empty squares, tone.py)."""
    f = getattr(reader, "expect", None)
    if f is not None:
        f(board)


def rig_burst(cam, n):
    """n consecutive raw overhead frames, BGR, not averaged (PiecePose votes over them instead): about (n - 1) / 30 s at 30 fps
    against 0.3 s per rig_grab. A camera without burst() (replays, mocks) gives its latest frame n times."""
    fr = cam.burst(n, raw=True) if hasattr(cam, "burst") else [cam.latest(raw=True)] * n
    return [cv2.cvtColor(f, cv2.COLOR_RGB2BGR) for f in fr]


def rig_grab(cam, n=6):
    """Mean of n overhead frames (raw: the camera model carries the distortion), BGR like the saved grabs."""
    fr = []
    for _ in range(n):
        fr.append(cam.latest(raw=True).astype(np.float32))
        time.sleep(0.05)
    return cv2.cvtColor(np.mean(fr, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR)


class YoloColourReader:
    """Which squares hold a piece, and its colour, from overhead frames. {square: {L, conf, xy_mm}}.
    Game 1 (runs/20261121_184503) replayed: YOLO on the upright crop never boxed the g8 knight the gripper had turned
    sideways (not even at confidence 0.05), the same crop turned 90 deg did (0.63). So a read that disagrees with the
    expected position is repeated on a fresh frame with YOLO in all four rotations (boxes merged). A box under SURE only
    says "maybe a piece". The other false alarms of game 1 were hands over the board while it was read."""

    def __init__(self, cfg, grab, save_dir=None):
        from .yolo_pieces import PieceFinder
        self.pf = PieceFinder(cfg, conf=WEAK)
        self.grab = grab
        self.thr = 160.0                    # Lab L between the black and the white pieces (see calibrate)
        self.save_dir, self.n = (Path(save_dir) if save_dir else None), 0
        from .tone import ToneCorrector, settings as tone_settings
        st = tone_settings((getattr(cfg, "setup", None) or {}).get("tone_correct"))
        self.tone = ToneCorrector.from_config(cfg, st) if st else None      # per-frame tone correction before the colour test (tone.py, #603); off by default
        self.empty = None
        paw = self.pf.prof["pawn"]          # colour samples: inside the smallest piece, whatever the fitted type
        self._samples = []
        for f in (0.3, 0.45, 0.6, 0.75):
            z = f * paw["h"] * 1000.0
            r = 0.4 * paw["r"][min(int(z // 5), len(paw["r"]) - 1)]
            self._samples += [(r * np.cos(a), r * np.sin(a), z) for a in np.linspace(0, 2 * np.pi, 6, endpoint=False)]
        self._samples = np.array(self._samples)

    def read(self, img=None, rots=(None,)):
        """One read of one (averaged) frame, YOLO in the given crop rotations (None = upright)."""
        im = self.grab() if img is None else img
        if self.save_dir is not None and img is None:       # every frame the game judged the board on
            self.save_dir.mkdir(parents=True, exist_ok=True)
            self.n += 1
            cv2.imwrite(str(self.save_dir / f"read_{self.n:03d}.jpg"), im)      # the frame as the camera gave it
        if self.tone is not None:
            im = self.tone(im, self.empty)
        return self.read1(im, rots)

    def expect(self, board):
        """The position the game believes is on the board: its empty squares are the tone correction's reference."""
        import chess
        self.empty = {chess.square_name(q) for q in chess.SQUARES if board.piece_at(q) is None}

    def more(self, seen):
        """`seen` plus a fresh frame read with YOLO in all four crop rotations (best box per square)."""
        from .yolo_pieces import ROTS
        out = dict(seen)
        for sq, o in self.read(rots=ROTS).items():
            if sq not in out or o["conf"] > out[sq]["conf"]:
                out[sq] = o
        return out

    def boxes(self, img, rots=(None,)):
        """Class-agnostic YOLO boxes on the board crop in each rotation; overlapping boxes (IoU > 0.5) are one piece."""
        pf, out = self.pf, []
        keep = pf.rot["overhead"]
        try:
            for rot in rots:
                pf.rot["overhead"] = rot
                out += pf.detect("overhead", img)
        finally:
            pf.rot["overhead"] = keep
        merged = []
        for d in sorted(out, key=lambda d: -d[5]):
            if all(_iou(d, k) <= 0.5 for k in merged):
                merged.append(d)
        return merged

    def lightness(self, lum, xy):
        """Median Lab L at the colour sample points of a piece standing at xy (mm)."""
        P = self._samples + [xy[0], xy[1], self.pf.top]
        uv = np.round(self.pf.cams["overhead"].project(P)).astype(int)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < lum.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < lum.shape[0])
        return float(np.median(lum[uv[ok, 1], uv[ok, 0]])) if ok.any() else float("nan")

    def read1(self, img, rots=(None,)):
        lum = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)[..., 0]
        pf, seen = self.pf, {}
        for d in self.boxes(img, rots):
            box = d[:4]
            seed = pf._ground_xy("overhead", box)
            (xy, _), _ = min(((pf.fit({"overhead": box}, t, seed), t) for t in pf.prof), key=lambda f: f[0][1])
            sq = pf.L.square_of_xy(np.asarray(xy) / 1000.0)
            if sq is None:                  # off the board: the graveyard, captured pieces put aside
                continue
            if sq not in seen or d[5] > seen[sq]["conf"]:
                seen[sq] = dict(L=self.lightness(lum, xy), conf=round(float(d[5]), 2),
                                xy_mm=[round(float(xy[0]), 1), round(float(xy[1]), 1)])
        return seen

    def calibrate(self, board, seen):
        """Re-fit the black / white threshold on a read of a KNOWN position (the start; after each robot move): halfway
        between the lightest black piece and the darkest white one (an unsupervised split cut the white group in two)."""
        wh, bl = [], []
        for n, s in seen.items():
            p = board.piece_at(chess.parse_square(n))
            if p is not None and np.isfinite(s["L"]):
                (wh if p.color else bl).append(s["L"])
        if wh and bl and max(bl) + 10 < min(wh):
            self.thr = float((max(bl) + min(wh)) / 2)

    def white(self, s):
        return s["L"] > self.thr


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / max((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter, 1e-9)
