"""DIAGNOSTIC (planfin, #261): per-tick TCP height vs the commanded TCP height around every release of one matrix cell-move. Not a gate; removed before merge."""
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from simtest import Case  # noqa: E402
from simtest import runner as R  # noqa: E402
from simtest import trace as T  # noqa: E402
import test_matrix_smoke as M  # noqa: E402


@pytest.mark.skipif(not os.environ.get("DIAG_CELL"), reason="diagnostic")
def test_diag(monkeypatch):
    cell, move = os.environ["DIAG_CELL"], os.environ["DIAG_MOVE"]
    arm, board, pset, near_gap, riser = M.CELLS[cell]
    long_arm = arm.startswith("ext:")
    if long_arm:
        monkeypatch.setenv("IK_WRIST_HW", "1")
    sq, border, hinge, thick = M.BOARDS[board]
    fen, uci = (M.BLACK_MOVES if cell.endswith("black") else M.MOVES)[move]
    case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=not long_arm))
    if os.environ.get("DIAG_NO_MASS"):
        from ik_chess import wristrig
        monkeypatch.setattr(wristrig, "mass", lambda: ())
    if os.environ.get("DIAG_OLD_BOX"):
        from real import wrist_housing as wh
        orig = wh.housing_geoms

        def _old(he, spec, *a, **k):
            spec = {**spec, "box_cam_mm": list(spec["box_cam_mm"][:4]) + [-26] + list(spec["box_cam_mm"][5:])}
            return orig(he, spec, *a, **k)
        monkeypatch.setattr(wh, "housing_geoms", _old)
    w, mo, pl, b = R.build(case)
    skills = pl.skills if hasattr(pl, "skills") else [mo]
    if os.environ.get("DIAG_LOG"):
        for s_ in skills:
            s_.log = lambda *a: print("LOG", *a, flush=True)
    if os.environ.get("DIAG_NO_TRACE"):
        res = pl.play(b, case.move)
        print("DIAG notrace result ok", res.ok, res.phase, res.why, flush=True)
        return
    tr = T.attach(w, skills, 3, pl)
    loads = []

    pz = []

    def _load_hook(srv):
        h = skills[0].held
        loads.append((skills[0]._board_load(h) if h is not None else 0.0, int(w.d.ncon)))
        pz.append((h, w.pos(h).copy(), float(w.tilt_deg(h))) if h is not None else (None, None, 0.0))
    skills[0].srv.hooks.append(_load_hook)
    res = pl.play(b, case.move)
    a = tr.arrays()
    if os.environ.get("DIAG_CARRY"):
        for r in range(0, len(pz), 5):
            h, pp, tl = pz[r]
            if h is not None and r < len(a["tcp"]):
                d = (pp - a["tcp"][r]) * 1000
                print(f"CARRY row {r} {h} piece-tcp dx {d[0]:+7.2f} dy {d[1]:+7.2f} dz {d[2]:+7.2f} tilt {tl:6.1f} tcp z {1000 * a['tcp'][r][2]:7.2f} g_meas {a['q'][r][5]:.3f}", flush=True)
    print("DIAG result ok", res.ok, res.phase, res.why, "min_clear_mm", res.min_clear_mm, flush=True)
    for s_ in skills:
        print("DIAG clear_log", [(k_, c_) for k_, c_ in s_.clear_log if c_ < 3.0], flush=True)
    for k in sorted(set(a["arm"].tolist())):
        rows = np.flatnonzero(a["arm"] == k)
        g, gm, z = a["q_cmd"][rows, 5], a["q"][rows, 5], a["tcp"][rows, 2]
        held = np.array([tr.held[r] is not None for r in rows])
        kin = skills[k].kin
        zc = np.array([float(kin.fk(a["q_cmd"][r, :5])[0][2]) for r in rows])
        opening = np.concatenate([[False], np.diff(g) > 1e-4])
        for j in np.flatnonzero(opening[1:] & ~opening[:-1] & held[:-1]) + 1:
            print(f"DIAG arm {k} release at row {rows[j]} piece {tr.held[rows[j-1]]}", flush=True)
            for i in range(max(j - 12, 0), min(j + 40, len(rows))):
                print(f"DIAG  i={i - j:+3d} g_cmd={g[i]:.4f} g_meas={gm[i]:.4f} tcp_z={1000 * z[i]:9.3f} cmd_z={1000 * zc[i]:9.3f} err={1000 * (z[i] - zc[i]):+7.3f} held={held[i]} load={loads[rows[i]][0]:.3f} ncon={loads[rows[i]][1]}", flush=True)


@pytest.mark.skipif(not os.environ.get("DIAG_DIGEST"), reason="diagnostic")
def test_diag_digest_game():
    """The determinism test's game (simtest.digest defaults): why does e2e4 fail in plan_grasp?"""
    import chess
    case = Case(seed=5, arm="long", square=0.057)
    w, mo, pl, b = R.build(case)
    for u in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(u)
        r = pl.play(b, mv)
        b.push(mv)
        print("DIAG", u, "ok", r.ok, "phase", r.phase, "msg", getattr(r, "msg", None) or getattr(r, "reason", None) or r, flush=True)
