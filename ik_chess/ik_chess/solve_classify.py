"""Why does a Kin.solve call fail? (#367, measurement.) Classifies a failing call (pose target p, jaw heading, approach tilt) independently of the numeric solver:

  NOT_CONVERGED          a within-joint-limits solution exists inside the caller's acceptance band: found by the CLOSED FORM (ik_closed) and CHECKED by forward kinematics and the limits LO/HI, so the iterative solver gave up on a solvable target
  OUT_OF_REACH           the TCP is farther from the arm than the arm can stretch: a rigorous bound, triangle inequality over the links (|tcp - P0| > o + L1 + L2 + D, see `Envelope`)
  BELOW_TABLE:*          target z under the table plane (z < 0); suffix says whether the POINT is kinematically reachable at all
  INSIDE_BASE:*          horizontal distance to the pan axis under BASE_R; same suffix
  POSITION_INFEASIBLE    inside the bound, but a bounded multi-start position-only least-squares finds no joint vector within the limits at that point
  ORIENTATION_INFEASIBLE the point is reachable (position-only solve succeeds) but no pose within the acceptance band exists (the closed form finds none)

Evidence level: NOT_CONVERGED and OUT_OF_REACH are checked certificates; the others rest on the closed form returning nothing over a dense grid of the band and a multi-start numeric solve, i.e. strong but not a proof."""
from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares

from . import arm as A
from . import ik_closed as C

BASE_R = 0.05
# acceptance bands by caller (position m, tilt deg, heading rad) as in motion.py
BANDS = {"ik_path": (6e-4, 2.0, 0.07), "reachable": (1e-3, 2.0, 0.05), "ready_pose": (1e-3, 3.0, 0.1), "_via_seeds": (1e-3, 1e9, 1e9)}
DEFAULT_BAND = BANDS["ik_path"]


def band_of(caller):
    return BANDS.get(caller, DEFAULT_BAND)


def accepted(r, band):
    return r[1] < band[0] and r[2] < band[1] and abs(r[3]) < band[2]


def joint_ids(kin):
    ids = getattr(kin, "_vj_ids", None)
    if ids is None:
        adr = {int(kin.m.jnt_qposadr[j]): j for j in range(kin.m.njnt)}
        ids = kin._vj_ids = [adr[int(a)] for a in kin.qa[:5]]
    return ids


class Envelope:
    """Rigorous reach bound of the 5-joint chain: with P0 = (pan axis, height of the lift anchor), |tcp - P0| <= o + L1 + L2 + D for EVERY joint vector (links are rigid; the flex joint rotates the rest about its own
    anchor so |tcp - A_flex| depends only on the roll angle, bounded by a dense scan of the roll range)."""

    def __init__(self, kin):
        q = np.zeros(5)
        kin.fk(q)
        d = kin.d
        jid = joint_ids(kin)
        self.A = [np.array(d.xanchor[j]) for j in jid]
        self.L1 = float(np.linalg.norm(self.A[2] - self.A[1]))
        self.L2 = float(np.linalg.norm(self.A[3] - self.A[2]))
        self.z_lift = float(self.A[1][2])
        self.o = float(np.linalg.norm(self.A[1][:2] - self.A[0][:2]))
        D = 0.0
        for r in np.linspace(A.LO[4], A.HI[4], 1441):
            q5 = np.array([0.0, 0.0, 0.0, 0.0, r])
            p, _ = kin.fk(q5)
            D = max(D, float(np.linalg.norm(p - np.array(d.xanchor[jid[3]]))))
        self.D = D + 1e-6
        self.kin = kin
        self.bound = self.o + self.L1 + self.L2 + self.D

    def beyond(self, p, slack=0.0):
        P0 = np.array([self.kin.pan_xy[0], self.kin.pan_xy[1], self.z_lift])
        return float(np.linalg.norm(np.asarray(p, float) - P0)) > self.bound + slack


def _check(kin, q, p, yaw, tilt, band):
    """Independent forward-kinematics check of a candidate q (within limits, inside the band around the ORIGINAL target)."""
    if (q < A.LO - 1e-9).any() or (q > A.HI + 1e-9).any():
        return False
    pp, _ = kin.fk(q)
    t_q, y_q = kin.tilt_yaw_deg(q)
    h = np.arctan2(np.sin(y_q - yaw), np.cos(y_q - yaw))
    return bool(np.linalg.norm(pp - np.asarray(p, float)) < band[0] and abs(t_q - tilt) < band[1] and abs(h) < band[2])


GRID_T = (0.0, 0.5, -0.5, 1.0, -1.0, 1.5, -1.5, 1.9, -1.9, 2.5, -2.5, 2.9, -2.9)
GRID_Y = (0.0, 0.02, -0.02, 0.04, -0.04, 0.06, -0.06, 0.09, -0.09)


SLACK = 0.00055
SLACK_OFFSETS = tuple(np.array(v) * SLACK for v in ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)))


def closed_form_solution(kin, p, yaw, tilt, q0, band, grid_t=None, grid_y=None, slack=False):
    """A verified in-band solution from the closed form over a grid of the band (joint limits = the arm's LO/HI, not the model's), or None. `slack`: also try targets displaced by 0.55 mm on each axis (an
    accepted numeric solution may sit ON a joint limit with up to 0.6 mm position error, which an exact closed form cannot represent)."""
    p = np.asarray(p, float)
    for off in (SLACK_OFFSETS if slack else SLACK_OFFSETS[:1]):
        for dt in (GRID_T if grid_t is None else grid_t):
            if abs(dt) >= band[1]:
                continue
            for dy in (GRID_Y if grid_y is None else grid_y):
                if abs(dy) >= band[2]:
                    continue
                r = C.solve_closed_form(kin, p + off, yaw + dy, tilt + dt, q0, lo=A.LO, hi=A.HI)
                if r is not None and r[1] < 1e-4 and _check(kin, r[0], p, yaw, tilt, band):
                    return r[0]
    return None


def position_reachable(kin, p, seeds, rng, n_random=4):
    p = np.asarray(p, float)
    starts = [np.clip(np.asarray(s, float)[:5], A.LO, A.HI) for s in seeds] + [A.LO + (A.HI - A.LO) * rng.uniform(0.05, 0.95, 5) for _ in range(n_random)]
    for q in starts:
        r = least_squares(lambda x: (kin.fk(x)[0] - p) * 1000.0, q, bounds=(A.LO, A.HI), xtol=1e-12, ftol=1e-12, max_nfev=60)
        if np.linalg.norm(kin.fk(r.x)[0] - p) < 3e-4:
            return True
    return False


def classify(kin, env, p, yaw, tilt, q0, caller="ik_path", table_z=0.0):
    band = band_of(caller)
    p = np.asarray(p, float)
    if closed_form_solution(kin, p, yaw, tilt, q0, band) is not None:
        return "NOT_CONVERGED"
    if env.beyond(p, band[0]):
        return "OUT_OF_REACH"
    rng = np.random.default_rng(0)
    reach = position_reachable(kin, p, [q0, A.HOME_Q[:5]], rng)
    tag = "BELOW_TABLE" if p[2] < table_z else ("INSIDE_BASE" if float(np.linalg.norm(p[:2] - np.asarray(kin.pan_xy, float))) < BASE_R else None)
    if tag:                                    # geometric tag first, with the kinematic fact beside it
        return f"{tag}:{'position_reachable' if reach else 'position_infeasible'}"
    return "ORIENTATION_INFEASIBLE" if reach else "POSITION_INFEASIBLE"
