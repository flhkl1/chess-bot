"""Checks of the contact world (grasp_world.JawWorld) on a synthetic pawn: aim the grasp point (fixed pad 9 mm off the piece, jaw 26 mm
wider than the piece: the long rig's push grasp), plunge, close, lift 30 mm; then the old aim (TCP on the piece axis) and a sweep of aim
errors along the jaw (u, + toward the moving jaw) and along the pads (v).

  python grasp_world_test.py SO101_XML
"""
import sys
import time

import numpy as np

from arm_long import LongArm
from grasp_world import JawWorld, tilt_deg

G_FROM_TCP = np.diag([-1.0, 1.0, -1.0])


def pawn(xy, scale=1.0):
    h = 0.030 * scale
    z = np.linspace(h / 24, h, 24)
    prof = np.interp(z / h, [0, 0.12, 0.2, 0.45, 0.6, 0.66, 0.8, 0.92, 1.0], [10, 10, 7.5, 4.5, 4.0, 6.5, 6.8, 5.0, 1.5]) / 1000 * scale
    return {"xy": xy, "z": 0.0, "prof_z": z.tolist(), "prof_r": prof.tolist(), "h": h}


def trial(xml, T_g_tcp, du, dv, old_aim=False, neighbour=None, verbose=False):
    p = pawn((0.0, 0.0))
    pcs = [p] + ([neighbour] if neighbour else [])
    W = JawWorld(xml, T_g_tcp, pcs)
    z_g = 0.6 * p["h"]
    r_g = float(np.interp(z_g, p["prof_z"], p["prof_r"]))
    R_tcp = np.eye(3) @ np.linalg.inv(G_FROM_TCP)          # gripper axes = B axes, fingers down
    off = 0.0 if old_aim else r_g + 0.009                   # the TCP stands on the fixed pad face, 9 mm off the piece
    T = np.eye(4)
    T[:3, :3] = R_tcp
    T[:3, 3] = [-off + du, dv, z_g + 0.04]
    q_open = W.q_for_gap(2 * r_g + 0.026)
    W.reset(T, q_open)
    T2 = T.copy()
    T2[2, 3] = z_g
    W.move(T2)
    z_before = W.piece_T(0)[2, 3]
    tilt_plunge = tilt_deg(W.piece_T(0))
    q = W.jaw_to(W.q_for_gap(2 * r_g - 0.003), sec=0.6, hold=0.3)
    gap = W.gap_of(q)
    P = W.piece_T(0)
    T3 = T2.copy()
    T3[2, 3] += 0.03
    W.move(T3)
    W.run(0.3)
    P2 = W.piece_T(0)
    lifted = P2[2, 3] - z_before
    held = lifted > 0.025 and tilt_deg(P2) < 20
    nb = None
    if neighbour:
        nb = float(np.linalg.norm(W.piece_T(1)[:2, 3] - np.array(neighbour["xy"])) * 1000)
    if verbose:
        print(f"  plunge tilt {tilt_plunge:.1f} deg, closed gap {gap * 1000:.1f} mm (piece 2r {2 * r_g * 1000:.1f}), piece after close at "
              f"x {P[0, 3] * 1000:+.1f} y {P[1, 3] * 1000:+.1f} tilt {tilt_deg(P):.1f}; lifted {lifted * 1000:.1f} mm, tilt {tilt_deg(P2):.1f}"
              + (f", neighbour moved {nb:.1f} mm" if nb is not None else ""))
    return held, gap, lifted, nb


def main():
    xml = sys.argv[1]
    arm = LongArm()
    T_g_tcp = arm.T_g_tcp
    t0 = time.time()
    print("grasp-point aim, no error:")
    print("  held:", trial(xml, T_g_tcp, 0, 0, verbose=True)[0], f"({time.time() - t0:.1f} s)")
    print("old aim (TCP on the piece axis):")
    print("  held:", trial(xml, T_g_tcp, 0, 0, old_aim=True, verbose=True)[0])
    print("neighbour one square away on the moving-jaw side (27.25 mm):")
    print("  held:", trial(xml, T_g_tcp, 0, 0, neighbour=pawn((0.02725, 0.0)), verbose=True)[0])
    print("aim error sweep (u along the jaw, + toward the moving jaw; v along the pads), mm:")
    us = [-10, -8, -6, -4, -2, 0, 2, 4, 6, 8, 10, 12, 14]
    vs = [-8, -6, -4, -2, 0, 2, 4, 6, 8]
    print("   v\\u " + " ".join(f"{u:>4d}" for u in us))
    for v in vs:
        row = []
        for u in us:
            row.append("  ok" if trial(xml, T_g_tcp, u / 1000, v / 1000)[0] else "   .")
        print(f"  {v:+4d} " + " ".join(row), flush=True)
    print(f"total {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
