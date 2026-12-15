"""#478 / #454 rows 3 and 10: calibration error injection. The planner believes its calibration; the real arm is off by a residual it cannot see.
`joint_offsets(seed)` -> per-joint offsets (rad, pan lift elbow flex roll jaw): the arm's PHYSICAL joint = the planner's joint + offset, while every encoder reading the planner sees (`Servo.q()`) stays in its own frame,
so the tracking monitor does not trip on it, exactly as the real encoders cannot reveal a calibration residual. Select with IK_CALIB_ERR=<seed> (unset = off); IK_CALIB_ERR_DEG overrides the per-joint sigma.
Sigma 0.5 deg per joint is DERIVED, not measured: it puts the tool tip at ~7.5 mm rms on the long arm, the leave-one-out error of the Dec 3 touch-fit board (docs/DEC3.md, #454 row 3). The measured joint residuals
of ~10 deg (shoulder +9.9, elbow -8.5, flex +11.8) were a gross offset that the fit removed; what remains is only visible as that LOO. Replace with a measured residual spread from #400 when it exists.
`budget_mm` lists the tip error by source (RSS-combined for independent sources)."""
from __future__ import annotations

import os

import numpy as np

SIGMA_DEG = 0.5
# Measured position-error sources of the real rig (mm, 1 sigma-ish, docs/DEC3.md on jack/long-arm-bringup; #454 rows 3, 5, 10): not joint-space, so they live in the belief of piece / board positions.
MEASURED_MM = {
    "servo tracking (cmd - measured, tip mean, Dec 3 replay)": 6.4,
    "touch-fit board pose (leave-one-out)": 7.5,
    "hand-marked overhead positions (bias)": 8.0,
    "wrist-look scatter (5-9 mm)": 7.0,
    "camera group shift (-2.5, +8.7)": 9.0,
}


def joint_offsets(seed=None, sigma_deg=None):
    if seed is None:
        seed = os.environ.get("IK_CALIB_ERR")
        if seed in (None, "", "0", "off"):
            return np.zeros(6)
        seed = int(seed)
    s = np.deg2rad(float(os.environ.get("IK_CALIB_ERR_DEG", SIGMA_DEG)) if sigma_deg is None else sigma_deg)
    off = np.random.default_rng(int(seed)).normal(0.0, s, 6)
    off[5] = 0.0
    return off


def tip_rms_mm(srv, q_nominal, sigma_deg=SIGMA_DEG, n=200, seed=0):
    """Tool-tip rms error (mm) of random joint offsets at one pose (belief FK vs physical FK)."""
    rng = np.random.default_rng(seed)
    q = np.asarray(q_nominal, float).copy()
    p0 = srv._fk_tcp(q)
    e = []
    for _ in range(n):
        o = rng.normal(0, np.deg2rad(sigma_deg), 6)
        o[5] = 0
        e.append(np.linalg.norm(srv._fk_tcp(q + o) - p0))
    return float(np.sqrt(np.mean(np.square(e)))) * 1000.0


def budget_mm(srv, q_nominal, sigma_deg=SIGMA_DEG):
    """-> {source: mm}, plus 'total (RSS)'. The joint-offset line is computed at q_nominal; the others are the measured numbers above."""
    b = {f"joint calibration residual ({sigma_deg} deg/joint, derived)": tip_rms_mm(srv, q_nominal, sigma_deg)}
    b.update(MEASURED_MM)
    b["total (RSS, independent sources)"] = float(np.sqrt(sum(v * v for v in b.values())))
    return b
