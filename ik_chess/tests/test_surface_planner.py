"""Planner on a measured surface: the grasp descent must bottom out at the TRUE surface under the square, not at the flat plane.
The physics world has the ridge / roll-up; the planner either knows it (L.surface set: the fix) or assumes a flat board (L.surface hidden: today's behaviour).
Plan-level only (IK, no execution): fast and deterministic. Run from ik_chess/: python -m pytest tests/test_surface_planner.py -q"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.surface import ridge_surface, rollup_surface  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

L0 = layout_for(0.0309, "short")
BOARDS = {"ridge": lambda: ridge_surface(L0, kink_deg=2.5), "rollup": lambda: rollup_surface(L0, bow_mm=4.0, twist_mm=3.0, edge_curl_mm=3.0)}


def _bottom_z_error(kind, aware, clear_search=False, nsq=6):
    """For the near-robot squares where the surface departs most from the flat plane: planned TCP z at the bottom of the grasp descent minus (true surface z + grasp height), mm."""
    S = BOARDS[kind]()
    L = L0.with_(surface=S)
    w = SimWorld(L, seed=1, arm="short", offset_frac=0.0)
    w.reset_arms()
    mo = Skills(w, 0, log=lambda *a: None)
    name = next(n for n in w.names if n.endswith("_P_3"))
    typ, gh, rg, hh = mo.spec(name)
    mo.clear_search = clear_search                   # the #232 clearance search is orthogonal to height awareness and can take minutes per unreachable square (#307)
    cand = sorted((f + r for f in "abcdefgh" for r in "5678"), key=lambda s: -abs(S.residual(L.square_xy(s))))
    cand = [s_ for s_ in cand if mo.reachable(L.square_xy(s_), name)]          # the cheap IK-only filter: skip squares the arm cannot reach
    sqs = cand[:3] + cand[3:][:: max(1, (len(cand) - 3) // max(nsq - 3, 1))][: nsq - 3]        # the 3 largest residuals (ridge peak / roll-up edge) and 3 spread over the rest
    if not aware:
        w.L = L0                                     # the planner's flat assumption (physics keeps the surface)
    seed = mo.ready_pose()[:5]
    errs = {}
    for sq in sqs:
        xy = L.square_xy(sq)
        plan = mo.plan_descent(name, xy, seed, mo.z_top)
        if plan is None or not len(plan["qs"]):
            continue
        z_tcp = float(mo.kin.fk(np.asarray(plan["qs"][-1], float)[:5])[0][2])
        errs[sq] = (z_tcp - (L.top_at(xy) + gh + mo.gh_bump)) * 1000.0, S.residual(xy) * 1000.0
    return errs


@pytest.mark.parametrize("kind", ["ridge", "rollup"])
def test_flat_planner_misplaces_grasp_height(kind):
    errs = _bottom_z_error(kind, aware=False)
    assert len(errs) >= 2, errs
    worst = max(abs(e) for e, _ in errs.values())
    assert worst > 1.5, f"{kind}: the flat planner should be off by the surface residual here, got {worst:.2f} mm ({errs})"


@pytest.mark.parametrize("kind", ["ridge", "rollup"])
def test_aware_planner_bottoms_out_on_the_surface(kind):
    errs = _bottom_z_error(kind, aware=True)
    assert len(errs) >= 2, errs
    worst = max(abs(e) for e, _ in errs.values())
    assert worst < 1.0, f"{kind}: aware planner descent bottoms out {worst:.2f} mm from the true surface ({errs})"


@pytest.mark.xfail(strict=True, reason="#380: with #307 merged the default clearance search is bounded (1.5 M evaluations per search, never run on a refused square) but the 3 squares still cost about 580 s: 6.7 M IK residual evaluations at about 0.09 ms each (dibs 8189, main ef285f05); goes green when the cost per evaluation or the per-search budget drops", run=True)
@pytest.mark.timeout(300, method="signal")
def test_aware_planner_with_the_default_clearance_search_on_ridge():
    """Integration check in the DEFAULT config (the #232 clearance search ON): 3 squares. The search's wall-clock budget is only checked between variants (#307 replaces it with evaluation counts checked inside
    the search), so this can run past its timeout today."""
    errs = _bottom_z_error("ridge", aware=True, clear_search=True, nsq=3)
    assert len(errs) >= 2, errs
    assert max(abs(e) for e, _ in errs.values()) < 1.0, errs
