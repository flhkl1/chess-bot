"""The board as the overhead camera reads it, as the match's Eyes (contracts.Eyes): board_reader.YoloColourReader (Andrew's YOLO boxes put
on their squares by fitting the measured piece solids, the colour from the piece's own pixels). Read with the arm at rest: the rest pose
hides no square from the overhead camera (hands.py)."""
from __future__ import annotations

import time

from ..board_reader import expect, make_reader
from .contracts import Read, Seen

NEAR_SPLIT = 20.0          # Lab L this close to the black / white split: the colour read is unsure


class CameraEyes:
    def __init__(self, reader, event=None):
        self.r = reader
        self.event = event or (lambda kind, **kw: None)
        self._raw = {}                      # the last read as the reader gave it (learn() re-fits on it)

    @classmethod
    def overhead(cls, session, save_dir=None):
        cam = session.rig.get("overhead")
        if cam is None:
            raise RuntimeError("no overhead camera in this session")
        return cls(make_reader(session.cfg, cam, save_dir), session.event)

    def read(self, harder=False) -> Read:
        t0 = time.monotonic()
        raw = self.r.read()
        if harder:
            raw = self.r.more(raw)
        self._raw = raw
        out = {sq: Seen(white=self.r.white(o), conf=float(o.get("conf", 1.0)), sure_colour=abs(o["L"] - self.r.thr) >= NEAR_SPLIT,
                        xy=(o["xy_mm"][0] / 1000.0, o["xy_mm"][1] / 1000.0) if "xy_mm" in o else None)
               for sq, o in raw.items()}
        self.event("eyes_read", harder=harder, pieces=len(out), seconds=round(time.monotonic() - t0, 3), thr=round(self.r.thr, 1))
        return out

    def learn(self, board, read):
        self.r.calibrate(board, self._raw)
        expect(self.r, board)               # the next read's tone reference (tone.py): the empty squares of the last known position


class TrustingEyes:
    """No camera: the board is taken to show the position (the human types every move; nothing is checked)."""

    def __init__(self, ref):
        self.ref = ref

    def read(self, harder=False) -> Read:
        import chess
        return {chess.square_name(s): Seen(white=p.color == chess.WHITE) for s, p in self.ref.board.piece_map().items()}

    def learn(self, board, read):
        pass
