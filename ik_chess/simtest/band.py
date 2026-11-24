"""Grasp-height band sweep (issue #192): for one piece set and type, sweep the grasp height around the chosen one (+-span mm, step mm) and at each height run grasp, lift/carry and
release of a real piece between a crowded start square and an open square on the other side of the board, both directions. The chosen height must sit inside a CONTIGUOUS band of clean runs at least `min_band` mm
wide and at least `margin` mm from both band edges. A band that touches the end of the sweep window counts as continuing (its edge is unknown, so it is not charged against the margin).

    python -m simtest.band --set polyhaven_staunton --type pawn --arm long --out band.json        (about 5 min per set x type; heavy tier: one dibs job each)
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

TYPES = {"king": "K", "queen": "Q", "rook": "R", "bishop": "B", "knight": "N", "pawn": "P"}
OPEN_SQ = ("c4", "f4")                    # open squares on the queen side / king side of the 4th rank (nothing stands there at the start)


def evaluate_band(offsets_mm, ok, min_band=4.0, margin=1.0):
    """offsets_mm: sweep offsets from the chosen height (0 = the chosen one); ok: clean/not per offset. -> dict(passed, lo, hi, width, reason). Pure function (unit-tested)."""
    off = np.asarray(offsets_mm, float)
    ok = np.asarray(ok, bool)
    i0 = int(np.argmin(np.abs(off)))
    if not ok[i0]:
        return dict(passed=False, lo=None, hi=None, width=0.0, reason="the chosen height itself fails")
    lo = hi = i0
    while lo > 0 and ok[lo - 1]:
        lo -= 1
    while hi < len(ok) - 1 and ok[hi + 1]:
        hi += 1
    open_lo, open_hi = lo == 0, hi == len(ok) - 1          # the band reaches the window edge: it may continue beyond
    width = float(off[hi] - off[lo])
    m_lo = np.inf if open_lo else float(off[i0] - off[lo])
    m_hi = np.inf if open_hi else float(off[hi] - off[i0])
    okw = width >= min_band - 1e-9 or (open_lo and open_hi)
    passed = okw and m_lo >= margin - 1e-9 and m_hi >= margin - 1e-9
    reason = "" if passed else (f"band {off[lo]:+.1f}..{off[hi]:+.1f} mm is {width:.1f} mm wide (need {min_band}), margins {m_lo:.1f}/{m_hi:.1f} mm (need {margin})")
    return dict(passed=bool(passed), lo=float(off[lo]), hi=float(off[hi]), width=width, centre_shift_mm=float(0.5 * (off[lo] + off[hi])), reason=reason)


def build_world(pset, arm="long", seed=5, near_gap=None):
    from ik_chess.geometry import layout_for
    from ik_chess.world import SimWorld
    sq = {"long": 0.057, "extended": 0.040, "stock": 0.030}.get(arm, 0.057)
    try:
        from ik_chess import piece_sets as ps
        if pset in ps.SPECS:
            L = ps.layout_for_set(pset, arm, robot_white=True, **({} if near_gap is None else dict(near_gap=near_gap)))
        else:
            L = layout_for(sq, arm, two_robots=True, border=0.025, piece_set=pset, robot_white=True, **({} if near_gap is None else dict(near_gap=near_gap)))
    except ImportError:
        L = layout_for(sq, arm, two_robots=True, border=0.025, piece_set=pset, robot_white=True, **({} if near_gap is None else dict(near_gap=near_gap)))
    w = SimWorld(L, seed=seed, arm=arm, offset_frac=0.10, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    return w


def one_trial(w, mo_factory, mo, name, src_xy, dst_xy, dst_sq):
    from ik_chess.motion import Fail
    try:
        mo.pick(name, src_xy)
        mo.place(dst_xy)
        mo.go_home()
    except Fail as e:
        return False, f"{e.phase}: {e.why}"[:160], mo_factory()
    except Exception as e:                       # TrackingError / TorqueInfeasible: a failed trial too
        return False, f"{type(e).__name__}: {e}"[:160], mo_factory()
    p = w.pos(name)
    L = w.L
    if L.square_of_xy(p[:2]) != dst_sq:
        return False, f"landed on {L.square_of_xy(p[:2])}, not {dst_sq}", mo
    if w.tilt_deg(name) > 5.0 or abs(p[2] - L.board_top) > 0.003:
        return False, f"not resting upright (tilt {w.tilt_deg(name):.0f} deg, z {1000 * (p[2] - L.board_top):.1f} mm)", mo
    return True, "", mo


def sweep(pset, typ, arm="long", span=3.0, step=0.5, seed=5, log=print, where="centre", yaws=("0", "20", "45", "rand"), near_gap=None):
    """Per yaw (degrees, or "rand" = a fresh random draw each trial): a fresh Skills for EVERY trial (no state carries over), both directions, per-direction result recorded.
    A height counts as clean only if it is clean at EVERY yaw: the opponent leaves the pieces at whatever yaw, so a band that holds at some yaws only is narrow."""
    from ik_chess.motion import Skills
    w = build_world(pset, arm, seed, near_gap)
    L = w.L
    cands = [n for n in w.names if n.startswith("w_" + TYPES[typ] + "_")]
    # where="centre": the piece nearest the middle files; "edge": the piece farthest from them (a/h file): games grasp both, so both are swept
    dist = lambda n: abs("abcdefgh".index(w.meta["piece_start"][n][0]) - 3.5)          # noqa: E731
    name = (min if where == "centre" else max)(cands, key=dist)
    start_sq = w.meta["piece_start"][name]
    rng = np.random.default_rng(seed)

    def fresh(bias):
        w.reset_arms()
        mo = Skills(w, 0)
        mo.gh_bias = bias
        return mo
    base = fresh(0.0).spec(name)[1]
    offs = np.arange(-span, span + 1e-9, step)
    per_yaw = {y: [] for y in yaws}
    for d in offs:
        for y in yaws:
            dirs = {}
            for src_sq, dst_sq in ((start_sq, OPEN_SQ[0]), (OPEN_SQ[1], start_sq)):
                yaw = float(rng.uniform(0, 2 * np.pi)) if y == "rand" else np.deg2rad(float(y))
                w.put(name, L.square_xy(src_sq), yaw)
                mo = fresh(d / 1000.0)
                t_ok, t_why, _ = one_trial(w, lambda: fresh(d / 1000.0), mo, name, w.pos(name)[:2], L.square_xy(dst_sq), dst_sq)
                dirs[f"{src_sq}->{dst_sq}"] = "" if t_ok else t_why
            ok = not any(dirs.values())
            per_yaw[y].append(dict(offset_mm=float(d), height_mm=1000 * (base + d / 1000.0), ok=ok, dirs=dirs))
            log(f"{pset} {typ} {where} {name} yaw {y:>4} {d:+.1f} mm (TCP {1000 * (base + d / 1000.0):.1f}): {'ok' if ok else 'FAIL ' + str(dirs)}")
    bands = {y: evaluate_band(offs, [r["ok"] for r in rows]) for y, rows in per_yaw.items()}
    allok = [all(per_yaw[y][k]["ok"] for y in yaws) for k in range(len(offs))]
    res = evaluate_band(offs, allok)
    return dict(set=pset, type=typ, arm=arm, where=where, piece=name, chosen_mm=1000 * base, per_yaw=per_yaw, band_per_yaw=bands, **res)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", required=True)
    ap.add_argument("--type", required=True, choices=list(TYPES))
    ap.add_argument("--arm", default="long")
    ap.add_argument("--span", type=float, default=3.0)
    ap.add_argument("--step", type=float, default=0.5)
    ap.add_argument("--near-gap-mm", type=float, default=None, help="pan axis to the board's near playing edge (mm); default: the layout's own rule")
    ap.add_argument("--yaws", default="0,20,45,rand")
    ap.add_argument("--where", choices=["centre", "edge"], default="centre")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    r = sweep(a.set, a.type, a.arm, a.span, a.step, where=a.where, yaws=tuple(a.yaws.split(",")), near_gap=None if a.near_gap_mm is None else a.near_gap_mm / 1000.0)
    Path(a.out).write_text(json.dumps(r, indent=1))
    print(json.dumps({k: v for k, v in r.items() if k != "per_yaw"}))


if __name__ == "__main__":
    main()
