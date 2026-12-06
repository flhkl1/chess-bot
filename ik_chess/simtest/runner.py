"""Play one case in a fresh world and check the invariants on the recorded stream."""
from __future__ import annotations

import gc
import sys
import os
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import trace as _trace
from .cases import Case
from .invariants import INVARIANTS, Gates, Violation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


@dataclass
class Ctx:
    case: Case
    world: object
    skills: list
    player: object
    result: object
    gates: Gates
    metrics: dict = field(default_factory=dict)


@dataclass
class CaseResult:
    case: Case
    ok: bool                       # the move itself succeeded
    violations: list
    metrics: dict
    digest: str                    # hash of the commanded stream: identical across reruns of the same case
    ticks: int
    wall_s: float
    error: str = ""                # exception text when the setup or the play raised

    def summary(self):
        v = "; ".join(str(x) for x in self.violations[:4])
        return f"{self.case.describe()} -> {'ok' if self.ok else 'MOVE FAILED'}, {len(self.violations)} violations {v} {self.error}"


def build(case: Case):
    """-> (world, skills, player, board) for a case, set up but not played."""
    import chess  # noqa: F401
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.vision import Refiner
    from ik_chess.world import SimWorld
    b = case.board()
    x = case.extra or {}
    pset = case.piece_set
    if pset == "measured":                       # the team's measured set (calib/piece_profiles.json), registered at its absolute size
        from ik_chess.geometry import register_piece_profiles
        pset = register_piece_profiles(str(Path(__file__).resolve().parents[2] / "calib" / "piece_profiles.json"))
    kw = {k: x[k] for k in ("near_gap",) if k in x}
    L = layout_for(case.square, case.arm, two_robots=bool(x.get("two_robots", False)), robot_white=b.turn, border=case.border, piece_set=pset,
                   clock_size=case.clock, **kw)
    if x.get("measured_housing"):                # the team's measured wrist camera housing + bracket on the stock arm (real/wrist_housing.py, calib/ik_real.json)
        import json as _json
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from real.wrist_housing import housing_geoms
        calib = Path(__file__).resolve().parents[2] / "calib"
        spec = _json.loads((calib / "ik_real.json").read_text()).get("setup", {}).get("wrist_housing")
        x = dict(x, wrist_geoms=housing_geoms(calib / "wrist_hand_eye.json", spec))
    L = L.with_(**{k: x[k] for k in ("hinge_gap", "board_thick", "arm_raise", "wrist_geoms") if k in x})      # folding board gap / thickness, base riser height (m)
    w = SimWorld(L, seed=case.seed, offset_frac=case.offset_frac, arm=case.arm, style=case.style, jaw_mu=case.jaw_mu)
    w.reset_arms()
    mo = Skills(w, 0)
    ref = Refiner(w, 0.0, 0.0, seed=case.seed) if case.mode == "wrist" else None
    pl = Player(w, mo, case.mode, refiner=ref)
    if os.environ.get("IK_WRIST_LOOK", "") == "oracle" and ref is None:      # #478: ORACLE wrist look at the hover (closed-loop logic test, not perception); belief stays the physics' truth (mode "oracle")
        from ik_chess.vision import OracleLook
        for s_ in (pl.skills if hasattr(pl, "skills") else [mo]):
            s_.refiner = OracleLook(w, seed=case.seed)
    pl.reset(b)
    return w, mo, pl, b


def run_case(case: Case, invariants=None, gates: Gates | None = None, clear_every: int = 3, pre_play=None) -> CaseResult:
    """Play `case.move` and check `invariants` (default: all registered, see invariants.INVARIANTS) on the executed stream."""
    t0 = time.time()
    gates = gates or Gates()
    w = mo = pl = None
    try:
        w, mo, pl, b = build(case)
        skills = pl.skills if hasattr(pl, "skills") else [mo]
        tr = _trace.attach(w, skills, clear_every, pl)
        if pre_play is not None:
            pre_play(w, skills, pl)              # config assertions on the built world; an AssertionError here propagates (it is a regression, not a move failure)
        res = pl.play(b, case.move)
    except AssertionError:
        raise
    except Exception as e:           # a setup/plan exception is a finding too, never swallowed silently
        return CaseResult(case, False, [Violation("exception", f"{type(e).__name__}: {e}")], {}, "", 0, time.time() - t0, error=repr(e))
    ctx = Ctx(case, w, skills, pl, res, gates)
    vio = []
    for name in (invariants or list(INVARIANTS)):
        vio += INVARIANTS[name](tr, ctx) if isinstance(name, str) else name(tr, ctx)
    out = CaseResult(case, bool(res.ok), vio, dict(ctx.metrics), tr.digest(), len(tr.t), time.time() - t0)
    del w, mo, pl, tr, ctx
    gc.collect()
    return out
