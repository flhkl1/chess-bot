"""Reduce the V-wheel bench test (docs/SIMUL_RAIL.md 3h) to a roll stiffness and a verdict.

    python3 wheel_bench.py --mass-kg 2 --stick-m 0.5 --dot-mm 4.5 --wall-m 3.0
    python3 wheel_bench.py --table      # what each dot shift means

The twist is M = m g L about the rail axis. The laser rides on the plate and points along the stick's axis (across the rails), so a roll of the plate by theta moves the dot on the wall by
theta * wall distance (the wall is far, the pointer is rigid on the plate). K = M / theta [N m/rad] is the number the sim needs (docs/simul_rail/bwood.json: 7,500 N m/rad is the need for 1 mm of TCP stability).
Pass: dot shift <= 3 mm for 10 N m at 3 m (theta <= 1 mrad, K >= 9,500); marginal 3-10 mm (K 3,000-10,000: add the T-nut hold-down or tighten the pre-load); fail above (K < 3,000).
"""
import argparse

G = 9.81


def reduce(mass_kg, stick_m, dot_mm, wall_m, tcp_lever_m=0.5, swing_nm=15.0):
    M = mass_kg * G * stick_m
    theta = (dot_mm / 1000.0) / wall_m / 1.0        # small angle; the dot moves by theta * wall distance (a beam rotating by theta)
    K = M / theta if theta > 0 else float("inf")
    shift_mm = swing_nm / K * tcp_lever_m * 1000.0 if K > 0 else float("inf")
    return dict(M_Nm=round(M, 2), theta_mrad=round(theta * 1000, 3), K_Nm_per_rad=round(K), predicted_tcp_shift_mm_at_swing=round(shift_mm, 2),
                verdict="PASS" if K >= 9500 else ("MARGINAL: pre-load / T-nut hold-down" if K >= 3000 else "FAIL: use the MGN15H rails"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--mass-kg", type=float, default=2.0)
    ap.add_argument("--stick-m", type=float, default=0.5)
    ap.add_argument("--dot-mm", type=float)
    ap.add_argument("--wall-m", type=float, default=3.0)
    ap.add_argument("--table", action="store_true")
    a = ap.parse_args()
    if a.table or a.dot_mm is None:
        for d in (1, 2, 3, 4.5, 6, 10, 15, 30):
            print(d, "mm at 3 m ->", reduce(a.mass_kg, a.stick_m, d, a.wall_m))
    else:
        print(reduce(a.mass_kg, a.stick_m, a.dot_mm, a.wall_m))
