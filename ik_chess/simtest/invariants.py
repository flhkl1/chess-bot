"""Invariants checked on the executed stream of one move. An invariant is `f(trace, ctx) -> list[Violation]`;
register it with `@invariant("name")`. `ctx` is a `runner.Ctx` (case, world, skills, result, gates). Tolerances live in
`Gates`, one place, and are never loosened to make a case pass: a violation is a finding (file an issue with the case JSON)."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

INVARIANTS = {}


@dataclass
class Violation:
    name: str
    msg: str
    tick: int | None = None
    value: float | None = None

    def __str__(self):
        return f"[{self.name}] {self.msg}" + (f" (tick {self.tick})" if self.tick is not None else "")


@dataclass
class Gates:
    joint_tol: float = 0.01             # rad outside the arm's own range on joints 0-4: the executor's own refusal threshold (arm.py: `over > 0.01`); the metric max_joint_over_rad reports the actual overshoot
    clear_gate: float = 0.0006          # m: motion.MIN_CLEAR, the hard planner gate; arm/held piece vs everything else (the chosen piece being handled excepted)
    release_dip: float = 0.0001         # m: the TCP may not go down by more than this while the jaw opens after a release
    release_window: float = 0.012       # m: ... until the jaw is this high above the release height
    max_tilt_deg: float = 15.0          # a piece the move did not handle may not be tilted more than this afterwards
    nontarget_disp_mm: float = 3.0      # ... nor displaced more than this


def invariant(name):
    def deco(f):
        INVARIANTS[name] = f
        f.invariant_name = name
        return f
    return deco


@invariant("move_executed")
def move_executed(tr, ctx):
    r = ctx.result
    return [] if r.ok else [Violation("move_executed", f"{r.uci} failed in {r.phase}: {r.why}")]


@invariant("joint_limits")
def joint_limits(tr, ctx):
    a = tr.arrays()
    if not len(a["t"]):
        return []
    lo, hi = tr.limits
    over = np.maximum(lo - a["q_cmd"][:, :5], a["q_cmd"][:, :5] - hi).max(1)
    i = int(np.argmax(over))
    ctx.metrics["max_joint_over_rad"] = max(0.0, float(over[i]))
    return [Violation("joint_limits", f"commanded joint outside the range by {over[i]:.4f} rad", i, float(over[i]))] if over[i] > ctx.gates.joint_tol else []


@invariant("no_collision")
def no_collision(tr, ctx):
    """Clearance of the arm (+ held piece) to everything but the piece being handled, sampled on the commanded stream, never below the planner's hard gate."""
    a = tr.arrays()
    c = a["clear"]
    ok = ~np.isnan(c)
    if not ok.any():
        return []
    i = int(np.nanargmin(c))
    ctx.metrics["min_clear_mm"] = 1000 * float(c[i])
    if c[i] >= ctx.gates.clear_gate:
        return []
    who = tr.clear_who.get(i)
    return [Violation("no_collision", f"arm/held-piece clearance {1000 * c[i]:.2f} mm below the {1000 * ctx.gates.clear_gate:.2f} mm gate; closest pair, held, focus: {who}", i, float(c[i]))]


@invariant("neighbour_clearance")
def neighbour_clearance(tr, ctx):
    """The planner's own result.min_clear_mm (computed on the plan with the handled piece's neighbours) at or above the gate."""
    mc = ctx.result.min_clear_mm
    if mc != mc:
        return []
    return [Violation("neighbour_clearance", f"result min clearance {mc:.2f} mm below the {1000 * ctx.gates.clear_gate:.2f} mm gate", None, mc / 1000)] if mc / 1000 < ctx.gates.clear_gate else []


@invariant("no_release_dip")
def no_release_dip(tr, ctx):
    """After a release (the gripper command starts opening while a piece is held) the TCP may not go down until the jaw is a piece height above."""
    a = tr.arrays()
    out = []
    for k in set(a["arm"].tolist()):
        rows = np.flatnonzero(a["arm"] == k)
        g, z = a["q_cmd"][rows, 5], a["tcp"][rows, 2]
        held = np.array([tr.held[r] is not None for r in rows])
        opening = np.concatenate([[False], np.diff(g) > 1e-4])
        for j in np.flatnonzero(opening[1:] & ~opening[:-1] & held[:-1]) + 1:      # first tick of each opening that began while a piece was held
            z0 = z[j]
            seg = z[j:]
            above = np.flatnonzero(seg > z0 + ctx.gates.release_window)
            seg = seg[:above[0]] if len(above) else seg[:60]
            if len(seg) and z0 - seg.min() > ctx.gates.release_dip:
                out.append(Violation("no_release_dip", f"TCP dips {1000 * (z0 - seg.min()):.2f} mm after the release", int(rows[j]), float(z0 - seg.min())))
    return out


@invariant("bystanders_undisturbed")
def bystanders_undisturbed(tr, ctx):
    r = ctx.result
    out = []
    if r.knocked:
        out.append(Violation("bystanders_undisturbed", f"knocked: {r.knocked}"))
    if r.nontarget_max_disp_mm > ctx.gates.nontarget_disp_mm:
        out.append(Violation("bystanders_undisturbed", f"a piece the move did not handle moved {r.nontarget_max_disp_mm:.1f} mm", None, r.nontarget_max_disp_mm))
    if r.max_tilt > ctx.gates.max_tilt_deg:
        out.append(Violation("bystanders_undisturbed", f"max piece tilt {r.max_tilt:.0f} deg", None, r.max_tilt))
    return out


@invariant("housing_clearance")
def housing_clearance_inv(tr, ctx):
    """The wrist camera housing / bracket / hex-nut mount + module never within the clearance gate of a piece (handled ones included: the housing has no business touching the piece in the jaws),
    the board or the arm's own links, on explicit mj_geomDistance (trace.housing_clearance): these geoms are contype 0 and invisible to MuJoCo contacts."""
    h = np.array(tr.hclear, float)
    if not len(h) or np.isnan(h).all():
        return []
    i = int(np.nanargmin(h))
    ctx.metrics["min_housing_clear_mm"] = 1000 * float(h[i])
    hh = np.array(tr.hheld, float)
    if len(hh) and not np.isnan(hh).all():
        ctx.metrics["min_housing_held_mm"] = 1000 * float(np.nanmin(hh))       # the camera box to the piece in the jaws (log only; the gate above covers it too)
    if h[i] >= ctx.gates.clear_gate:
        return []
    return [Violation("housing_clearance", f"camera housing {1000 * h[i]:.2f} mm from {tr.clear_who.get(('housing', i))}, below the {1000 * ctx.gates.clear_gate:.2f} mm gate", i, float(h[i]))]


@invariant("no_tunnelling")
def no_tunnelling(tr, ctx):
    """No piece may end up below the local board surface (minus 1 mm) or below the floor plane (minus 0.5 mm), at any sampled tick and at the end of the play: a pawn that went through a roll-up board only showed up as 'target not
    occupied afterwards'. Fails loudly with the piece name, its square and the penetration. The depth is the TRUE lowest point of the piece's collision geometry (#261; the axis-aligned
    bound overstated it for a tilted knight), with the same thresholds; MuJoCo's contact distances are recorded as a cross-check."""
    from .trace import piece_margins, piece_margins_aabb
    rows = [(m, n, sq, i) for i, m, n, sq in tr.pmargin]
    if ctx.world is not None:
        m, n, sq = piece_margins(ctx.world)[0]
        rows.append((m, n, sq, None))
    old = [(m, n, sq, i) for i, m, n, sq in getattr(tr, "pmargin_aabb", [])]
    if ctx.world is not None:
        m, n, sq = piece_margins_aabb(ctx.world)[0]
        old.append((m, n, sq, None))
    if old:
        ctx.metrics["tunnelling_aabb_worst_mm"] = min(old, key=lambda r: r[0])[0]            # the previous (axis-aligned) measure, for the verdict comparison only
    con = [(m, n, sq, i) for i, m, n, sq in getattr(tr, "pmargin_contact", [])]
    if ctx.world is not None:
        from .trace import piece_margins_contact
        m, n, sq = piece_margins_contact(ctx.world)[0]
        con.append((m, n, sq, None))
    if con:
        ctx.metrics["tunnelling_contact_worst_mm"] = min(con, key=lambda r: r[0])[0]         # cross-check by MuJoCo's contact distances
    if rows:
        ctx.metrics["tunnelling_true_worst_mm"] = min(rows, key=lambda r: r[0])[0]           # the verdict measure (true lowest point)
    bad = [r for r in rows if r[0] < 0.0]
    if not bad:
        return []
    m, n, sq, i = min(bad)
    return [Violation("no_tunnelling", f"piece {n} on square {sq} is {-m:.1f} mm below the board surface / floor limit (it went through the board)", i, m / 1000)]
