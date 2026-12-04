"""The long arm's shoulder spring force law, from the user's hang test (src/robot/arms/spring_measured.json, 2026-12-02).

Real spring (CREEYA 1.2 x 12 x 70): F = 0 while the pin-centre distance L < Lp (the coils are closed and the hooks only bear on the
pins), then F = IT + k (L - Lp): an initial tension IT that is there the moment the coils open, plus the rate k. A MuJoCo tendon can
only do k (L - L0)+, so the force is built from THREE spatial tendons on the same two sites:

  tendon 0   stiffness  k        springlength [0, Lp]        ->  k (L - Lp)+             (the rate; index 0 stays the 'main' spring)
  tendon 1   stiffness +IT/ramp  springlength [0, Lp]        ->  (IT/ramp) (L - Lp)+
  tendon 2   stiffness -IT/ramp  springlength [0, Lp+ramp]   ->  -(IT/ramp) (L - Lp - ramp)+

tendons 1+2 sum to IT/ramp (L - Lp) on [Lp, Lp+ramp] and to the constant IT above it: the initial tension as a step smeared over
`ramp` = 1 mm (a real spring has no sharper edge than the hook's play). Compared with the alternative of ONE tendon of free length
Lp - IT/k = 64.5 mm (same force above Lp), this keeps F = 0 on [64.5, 73.8] mm, where the real spring is slack and that arm
pose is common (the parked and READY poses). The ramp stiffness (3.1 kN/m) is 10x the rate: stable at the sim's 2 ms step.
Position-controlled kinematics do not change; the spring enters torque, retiming (TorqueModel, mj_inverse), holding and bearing loads."""
from __future__ import annotations

import json
from pathlib import Path

SPEC_PATH = Path(__file__).resolve().parents[2] / "src" / "robot" / "arms" / "spring_measured.json"
SPEC = json.loads(SPEC_PATH.read_text())

K = SPEC["rate_N_per_mm"] * 1000.0                    # N/m
IT = SPEC["initial_tension_N"]                        # N
LP = SPEC["pull_start_pin_centre_mm"] / 1000.0        # m, pin-centre distance where the pull starts (70 mm empty length measured 2026-12-02 + the print kit's hook geometry)
RAMP = SPEC["ramp_mm"] / 1000.0                       # m

# (stiffness N/m, springlength [lo, hi] m) of the three tendons, in order
TENDONS = ((K, (0.0, LP)), (IT / RAMP, (0.0, LP)), (-IT / RAMP, (0.0, LP + RAMP)))


def force_ideal(L):
    """Real spring force (N) at pin-centre distance L (m): 0 below Lp, IT + k (L - Lp) above."""
    return 0.0 if L < LP else IT + K * (L - LP)


# The model before the user's measurement (2026-12-02): one tendon, k = 0.302 N/mm, 70 mm, no initial tension. Kept only to reproduce the old numbers.
OLD_TENDONS = ((302.0, (0.0, 0.070)),)


def force_sim(L, tendons=None):
    """What the tendons produce (N) at L (m): the ideal law with the initial-tension step ramped over RAMP."""
    return sum(k * max(L - hi, 0.0) for k, (_, hi) in (TENDONS if tendons is None else tendons))


def add_tendons(spec, site_a="spring_base", site_b="spring_arm", name="shoulder_spring", tendons=None):
    """Add the three tendons to a mujoco.MjSpec; the first keeps `name`. Returns them."""
    out = []
    for i, (k, (lo, hi)) in enumerate(TENDONS if tendons is None else tendons):
        t = spec.add_tendon()
        t.name = name if i == 0 else f"{name}_it{i}"
        t.stiffness = [k, 0.0, 0.0]
        t.springlength = [lo, hi]
        t.width = 0.002
        t.wrap_site(site_a)
        t.wrap_site(site_b)
        out.append(t)
    return out
