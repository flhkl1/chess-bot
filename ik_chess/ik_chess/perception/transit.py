"""Transit legs between wrist-view poses, planned by the SAME machinery as piece moves (motion.Skills): lift-first arcs (`_mids`), the
one-via search (`_shortest_via`), clearance by `Clearance.min_dist` (pieces, trays, clock, floor, the wrist HOUSING and self-collision, housing with its extra margin),
at PREF_CLEAR, plus the executor's joint-range band. NEVER straight joint interpolation over pieces: a leg that fails every candidate is vetoed.

Unknown pieces: the twin's world holds the pieces we believe in; squares we are unsure of may hold any piece, so every leg is ALSO checked against a king-height
cylinder on every square (wrist_library.worst_case_hits) unless `worst_case=False`.
Use: TransitPlanner(twin).leg  -> the `leg(qa, qb)` hook of ProbePlanner.plan."""
from __future__ import annotations

import numpy as np

from ik_chess import arm as _arm
from ik_chess import motion as M

from .rig import SQ


class TransitPlanner:
    def __init__(self, tw, worst_case=True, clear=None):
        from .wrist_library import PIECE_MARGIN
        self.tw, self.mo, self.cl = tw, tw.mo, tw.mo.cl
        self.worst_case = worst_case
        self.clear = M.PREF_CLEAR if clear is None else clear
        L = tw.L
        self.sq_scene = np.array([L.square_xyz(n) for n in SQ])
        from .rig import Rig
        self.top_z = L.board_top + L.tallest + PIECE_MARGIN       # the layout's tallest piece (#559: a fixed 53 mm king let a leg graze the 81 mm queen / 73 mm king of the 42 mm rig's wooden set)
        self.n_planned = 0

    def _worst_ok(self, pts):
        if not self.worst_case:
            return True
        from .wrist_library import worst_case_hits
        for q in pts[:: max(1, len(pts) // 40)] + pts[-1:]:
            self.cl.min_dist(np.asarray(q, float))              # leaves the kinematics in cl.pd
            if worst_case_hits(self.tw, self.cl.pd, self.sq_scene, self.top_z):
                return False
        return True

    def _in_band(self, pts):
        sr = getattr(self.tw.srv, "strict_range", None)
        return sr is None or _arm.band_violation(np.asarray(pts, float)[:, :5], *sr) <= 0

    def leg(self, qa, qb):
        """Joint path (list of 6-vectors, qa excluded) from qa to qb with PREF_CLEAR to every piece, or None."""
        self.n_planned += 1
        mo = self.mo
        qa6 = np.r_[np.asarray(qa, float)[:5], mo.q_now()[5]]
        qb6 = np.r_[np.asarray(qb, float)[:5], qa6[5]]
        chains = [m for m in mo._mids(qa6, qb6)]
        for mids in chains:
            pts, prev = [], qa6
            for q in mids + [qb6]:
                pts += mo._joint_path(prev, np.asarray(q, float))
                prev = q
            if not self._in_band(pts):
                continue
            if mo.check([qa6] + pts, None, None) >= self.clear and self._worst_ok(pts):
                return pts
        via = mo._shortest_via(qa6, qb6, None, None, clear=self.clear)
        if via is not None and self._in_band(via) and self._worst_ok(via):
            return via
        return None
