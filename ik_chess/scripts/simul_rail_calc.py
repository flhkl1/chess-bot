"""Closed-form layout, travel-time and rail-load numbers for docs/SIMUL_RAIL.md (issue #202). Pure numpy, no MuJoCo.
  python simul_rail_calc.py layout            -> table of layouts (rail length, table size, round travel time)
  python simul_rail_calc.py loads LOADS_DIR   -> block / bolt / tilt numbers per arm variant and spacing S, from docs/simul_rail/loads_*.json
All inputs marked ASSUMED below are assumptions, to be replaced by measurements or the user's table data."""
import json
import sys
from pathlib import Path

import numpy as np

G = 9.81
# ----- layout (all ASSUMED unless stated) -----
BORDER = 0.025          # board border, m (the repo's FIDE-board study: 25 mm)
GAP_BOARDS = 0.030      # clear gap between neighbouring boards (clock / hand room), m
GAP_PAN = 0.100         # pan axis to the board's near playing edge, m (docs/ANTI_TIP.md and the reach study: 85-100 mm; set by rail_reach.py)
CARRIAGE_L = 0.30       # carriage plate length along the rail, m
END_MARGIN = 0.05       # bump stop + switch, each end, m
VMAX, AMAX = 0.5, 1.0   # carriage speed m/s and acceleration m/s^2 (ASSUMED; a move of the arm takes tens of seconds)
T_MOVE = 80.0           # s per chess move today on the real robot (ik_chess/docs/REAL_ROBOT.md), the bottleneck
T_LOOK = 10.0           # s wrist-camera look at the board (ASSUMED)


def hop(d):
    """Trapezoid move time (s) over d metres."""
    if d <= 0:
        return 0.0
    if d >= VMAX ** 2 / AMAX:
        return d / VMAX + VMAX / AMAX
    return 2 * np.sqrt(d / AMAX)


def layout(sq_mm):
    s = sq_mm / 1000
    W = 8 * s + 2 * BORDER                    # board incl. border
    P = W + GAP_BOARDS                        # pitch
    rows = {}
    # one row of 8, one stop per board
    stroke = 7 * P
    rows["1 row x 8"] = dict(stroke=stroke, rail=stroke + CARRIAGE_L + 2 * END_MARGIN, table_depth=W + GAP_PAN + 0.10 + 0.05, table_len=8 * P,
                             hops_round_return=7 * hop(P) + hop(7 * P), hops_round_serpentine=7 * hop(P))
    # two rows of 4 facing, rail between, arm yaw 90 deg to the rail (pan +-90 on each side)
    stroke2 = 3 * P
    rows["2 rows x 4 facing"] = dict(stroke=stroke2, rail=stroke2 + CARRIAGE_L + 2 * END_MARGIN, table_depth=2 * W + 2 * GAP_PAN + 0.20, table_len=4 * P,
                                     hops_round_return=3 * hop(P) + hop(3 * P), hops_round_serpentine=3 * hop(P) + 3 * hop(P))
    for k, v in rows.items():
        v["round_time_s"] = 8 * (T_MOVE + T_LOOK) + v["hops_round_return"]
        v["rail_share_pct"] = 100 * v["hops_round_return"] / v["round_time_s"]
    return dict(square_mm=sq_mm, board_w_mm=round(W * 1000), pitch_mm=round(P * 1000), layouts={k: {a: round(b, 3) for a, b in v.items()} for k, v in rows.items()})


# ----- rail loads -----
BLOCKS = {"MGN12H": dict(C0=5880.0, M0X=38.2, M0Y=36.3, M0Z=36.3, C=3720.0, h=0.020), "MGN15H": dict(C0=9110.0, M0X=73.5, M0Y=57.8, M0Z=57.8, C=6370.0, h=0.024)}    # Hiwin MGN catalog 2023


def block_loads(W, m_carriage, S, Lb, hO):
    """W = (F, M) of the arm on the base about O (N, N.m), world frame; blocks at (+-Lb/2, +-S/2) a height hO below O. Returns max per-block vertical |R|, lateral |Y|, and the equivalent load."""
    F, M = np.asarray(W[0], float), np.asarray(W[1], float)
    Fc = F + np.array([0, 0, -m_carriage * G])
    Mc = M + np.cross([0, 0, hO], F)                    # transport from O down to the block plane (carriage weight acts at the centre)
    xs = np.array([1, 1, -1, -1]) * Lb / 2; ys = np.array([1, -1, 1, -1]) * S / 2
    R = -Fc[2] / 4 - Mc[0] * ys / (S ** 2) + Mc[1] * xs / (Lb ** 2)
    Y = -Fc[1] / 4 - Mc[2] * xs / (Lb ** 2)
    return float(np.abs(R).max()), float(np.abs(Y).max()), float(np.abs(R).max() + np.abs(Y).max()), float(Fc[0])


def loads(d):
    out = []
    for v in ("long", "extended", "stock"):
        f = Path(d) / f"loads_{v}.json"
        if not f.exists():
            continue
        r = json.loads(f.read_text())[v]
        cases = {"static (envelope)": r["static_envelope"], "swing (working set)": r["swing_work"], "blocked TCP (working set, 50 N)": r["blocked_work"],
                 "blocked TCP (envelope)": r["blocked_envelope"], "human push 30 N (envelope)": r["human30_envelope"], "carriage 5 m/s2 e-stop": r["carriage"]["5.0"]}
        for name, c in cases.items():
            for S in (0.0, 0.04, 0.08, 0.12, 0.16):
                Se = max(S, 0.03)
                Fv, Mv = np.array(c["F_at_Mh"]), np.array(c["M_at_Mh"])
                for blk, spec in BLOCKS.items():
                    Rm, Ym, Pe, Fx = block_loads((Fv, Mv), 3.0, Se, 0.12, 0.09)
                    out.append(dict(variant=v, case=name, S_mm=int(S * 1000), block=blk, Mh=c["Mh_max"], Fh=c["Fh_max"], R_max_N=round(Rm), Y_max_N=round(Ym), s0=round(spec["C0"] / max(Pe, 1e-9), 1)))
    return out


def anchor(d, hO=0.09):
    """Fastener / clamp uplift to hold the rail beam, and the table-tipping safety factor, from the long-arm base wrench cases. Roll moment (about the rail axis) is reacted by a couple of
    fasteners a width Wb apart at the two supports flanking the carriage (worst: carriage midway, two supports share): F = M / (Wb * 2). Tipping of the TABLE about its near long edge:
    SF = m_t g D/2 / (M + F_z,up * a)  (a = rail axis to the near edge line; D = table depth). All table values ASSUMED until the user answers."""
    r = json.loads((Path(d) / "loads_long.json").read_text())["long"]
    out = []
    for name, c in (("working set blocked (9.1)", r["blocked_work"]), ("envelope blocked (29.2)", r["blocked_envelope"]), ("arm swing", r["swing_work"])):
        M = c["Mh_max"] + hO * c["Fh_max"]
        row = dict(case=name, M_N_m=round(M, 1), Fz_up=c["Fz_max"])
        for Wb in (0.08, 0.12, 0.20):
            row[f"fastener_N_Wb{int(Wb*1000)}"] = round(M / (Wb * 2), 0)
            row[f"clamp_kgf_for_SF2_Wb{int(Wb*1000)}"] = round(2 * M / (Wb * 2) / G, 1)
        for mt in (15, 25, 40):
            for D in (0.75,):
                row[f"table_SF_{mt}kg"] = round(mt * G * D / 2 / (M + max(c["Fz_max"], 0) * 0.15), 2)
        out.append(row)
    return out


if __name__ == "__main__":
    if sys.argv[1] == "anchor":
        print(json.dumps(anchor(sys.argv[2]), indent=1))
    elif sys.argv[1] == "layout":
        print(json.dumps([layout(s) for s in (50, 55, 57, 60)], indent=1))
    else:
        print(json.dumps(loads(sys.argv[2]), indent=1))
