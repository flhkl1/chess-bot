"""Hybrid move: IK carries the arm between squares, a skill (scripted or learned) does the
grasp and the place from the wrist camera.

  A  IK      READY -> hover over the source, aimed with a perception error (`noise_mm`)
  B  skill   hover -> open, descend, grasp, lift back onto the hover
  C  IK      carry to the hover over the target, again aimed with a perception error
  D  skill   lower, release, rise back onto the hover
  E  IK      back to READY

HybridDriver runs all five phases with the scripted expert (B and D are the demonstrations the
skill dataset is cut from, and the IK baseline of the evaluation). `driver.phase` names the phase
of the wire goal last returned. The skill episodes start where an imprecise IK hand-off leaves
the arm, so the demonstrations show the wrist-camera correction.
"""
from __future__ import annotations

import numpy as np

from arm import mapping as J
from arm import so101_kin as K
from chess import task as T
from chess.real import phases
from chess.sim import expert as X

SKILL_TASK = {"B": "pick up the {piece}", "D": "place the {piece}"}


def skill_task(phase: str, piece: str) -> str:
    return SKILL_TASK[phase].format(piece=piece)


def draw_noise(rng, noise_mm: float):
    if noise_mm <= 0:
        return (0.0, 0.0)
    r = noise_mm / 1000.0 * np.sqrt(rng.uniform())
    a = rng.uniform(0, 2 * np.pi)
    return (r * np.cos(a), r * np.sin(a))


def safe_hover(pl, cell, off, noise, roll, seed=None):
    for s in (1.0, 0.5, 0.0):
        try:
            return pl.hover(cell, seed=seed, off=(off[0] + s * noise[0], off[1] + s * noise[1]), roll=roll)
        except RuntimeError:
            continue
    raise RuntimeError(f"no hover over {T.cell_name(cell)}")


def wire_from_qpos(qpos, meta) -> np.ndarray:
    deg6 = J.deg_from_qpos(np.asarray(qpos[meta["arm_qposadr"]], float))
    return np.concatenate([deg6[:5], [float(J.grip_deg_to_0_100(deg6[5]))]])


def tcp_z(pl, wire) -> float:
    return float(pl.tcp_z(wire))


def hover_from_wire(pl, wire, cell) -> phases.Hover:
    s = list(wire)
    s[5] = J.grip_0_100_to_deg(s[5])
    q, _ = J.urdf_from_deg(np.asarray(s, float))
    q = np.asarray(q, float)[:5]
    p = np.asarray(K.tcp(q)[0], float)
    b = np.linalg.inv(pl.T_base_board) @ np.append(p, 1.0)
    r, c = cell
    off = (b[0] - (c - T.HALF) * T.CELL, b[1] - (r - T.HALF) * T.CELL)
    return phases.Hover(q, b[2], cell, (off[0], off[1], 0.0), float(q[4]))


class Gauges:
    """Measured-state predicates that end a skill (usable on the real arm: joint state only)."""

    def __init__(self, pl, piece: str):
        self.pl = pl
        contact = pl.grip_wire(phases.contact_gap(piece))
        self.open_w = pl.grip_wire(phases.real_grasp(piece).open_gap)
        self.holding_w = 0.5 * contact
        self.released_w = contact + 0.5 * (self.open_w - contact)

    def picked(self, wire, hover_z: float) -> bool:
        return wire[5] > self.holding_w and wire[5] < self.released_w and tcp_z(self.pl, wire) > hover_z - 0.015

    def empty(self, wire, hover_z: float) -> bool:
        return wire[5] < self.holding_w and tcp_z(self.pl, wire) > hover_z - 0.015

    def placed(self, wire, hover_z: float) -> bool:
        return wire[5] > self.released_w and tcp_z(self.pl, wire) > hover_z - 0.015


class HybridDriver(X.ExpertDriver):
    """The scripted hybrid move. noise_mm: radius of the aim error of the two IK hand-offs."""

    def __init__(self, planner, src, tgt, dx_mm, dy_mm, meta, piece="king", rng=None,
                 noise_mm: float = 15.0):
        self.rng = rng if rng is not None else np.random.default_rng()
        self.noise_mm = noise_mm
        self.phase = "A"
        self.hand = {}
        super().__init__(planner, src, tgt, dx_mm, dy_mm, meta, piece, home_tail=True,
                         piece_xy=lambda: None, style=None)

    def _run(self):
        pl = self.pl
        self._cur = self._wire_now()
        roll = pl.move_roll(self.src, self.tgt)
        hv = pl.hover(self.src, off=self.off, roll=roll)
        yield from self.ik_to_source(hv)
        self.phase = "B"
        hold = yield from self.scripted_pick(hv)
        if hold is None:
            self.phase = "E"
            yield from self.ik_home()
            return
        yield from self.ik_carry(hv, hold)
        self.phase = "D"
        yield from self.scripted_place(self.hand["hv_place"], hold)
        self.phase = "E"
        yield from self.ik_home()

    def ik_to_source(self, hv):
        pl = self.pl
        noise = draw_noise(self.rng, self.noise_mm)
        hv_a = safe_hover(pl, self.src, self.off, noise, hv.roll, seed=hv.q)
        self.hand["noise_a_mm"] = [1000 * (hv_a.off[0] - self.off[0]), 1000 * (hv_a.off[1] - self.off[1])]
        self.hand["hv_a"] = hv_a
        self.hand["hv_pick"] = hv
        self.phase = "A"
        goals = pl.return_plan(list(self._cur), grip=phases.SCRIPTED_GRIP,
                               to=pl.goal(hv_a.q, phases.SCRIPTED_GRIP))
        yield from self._chain([(goals, X.MAX_REL, X.TRAVEL_SPEED)], settle_ticks=X._DWELL_TICKS)

    def ik_carry(self, hv, hold):
        pl = self.pl
        self.phase = "C"
        lean = pl.place_lean_off(self.tgt, self.piece)
        hv_place = pl.hover(self.tgt, seed=hv.q, roll=hv.roll, off=lean)
        noise = draw_noise(self.rng, self.noise_mm)
        try:
            goals, hv_c = pl.transport_plan(hv, self.tgt, hold, piece=self.piece, off_extra=noise)
        except RuntimeError:
            goals, hv_c = pl.transport_plan(hv, self.tgt, hold, piece=self.piece)
        self.hand["noise_c_mm"] = [1000 * (hv_c.off[0] - lean[0]), 1000 * (hv_c.off[1] - lean[1])]
        self.hand["hv_place"] = hv_place
        self.hand["hv_c"] = hv_c
        yield from self._chain([(goals, X.CARRY_REL, X.TRAVEL_SPEED)], settle_ticks=X._DWELL_TICKS)

    def ik_home(self):
        self.phase = "E"
        goals = self.pl.return_plan(list(self._wire_now()), rest="ready")
        yield from self._chain([(goals, X.MAX_REL, X.TRAVEL_SPEED)], settle_ticks=X._RELEASE_TICKS)

    def scripted_pick(self, hv, touch=True):
        pl, piece = self.pl, self.piece
        flat = lambda stages: [g for st in stages for g in st]
        approach, descent, lift, z_band = pl.pick_plan(hv, piece=piece, handoff=True, touch=touch)
        yield from self._chain([(flat(approach), X.GRASP_REL, X.GRASP_SPEED)])
        engage, still, last = None, 0, None
        for z_cmd, goal, follow in descent:
            yield from self._stream(goal, settle_ticks=X._RUNG_TICKS, rel=X.GRASP_REL, speed=X.GRASP_SPEED)
            engage = follow
            z = self._tcp_z()
            if z <= z_band + phases.GRASP_Z_TOL:
                break
            if last is not None and last - z < 0.4 * phases.GRASP_PUSH_STEP:
                still += 1
                if still >= 2:
                    break
            else:
                still = 0
            last = z
        if engage is not None:
            yield from self._stream(engage, rel=X.GRASP_REL, speed=X.GRASP_SPEED)
        goal = dict(engage if engage is not None else descent[-1][1])
        hold = yield from self._close(goal)
        if hold is None:
            return None
        yield from self._stream(goal, rel=X.GRASP_REL, speed=X.GRASP_SPEED)
        yield from self._chain([(flat(lift(hold)), X.GRASP_REL, X.GRASP_SPEED)], settle_ticks=X._DWELL_TICKS)
        return hold

    def scripted_place(self, hv2, hold, touch=True):
        pl, piece = self.pl, self.piece
        flat = lambda stages: [g for st in stages for g in st]
        approach_d, descent_d, release, _ = pl.place_plan(hv2, hold, piece=piece, handoff=True, touch=touch)
        yield from self._chain([(flat(approach_d), X.GRASP_REL, X.GRASP_SPEED)])
        z_place = phases.real_grasp(piece).z + phases.PLACE_DZ
        still, last = 0, None
        for z_cmd, goal, _f in descent_d:
            yield from self._stream(goal, settle_ticks=X._RUNG_TICKS, rel=X.GRASP_REL, speed=X.GRASP_SPEED)
            z = self._tcp_z()
            if z <= z_place + phases.GRASP_Z_TOL:
                break
            if last is not None and last - z < 0.4 * phases.GRASP_PUSH_STEP:
                still += 1
                if still >= 2:
                    break
            else:
                still = 0
            last = z
        stages = release()
        yield from self._chain([(stages[0], X.GRASP_REL, X.GRASP_SPEED)], settle_ticks=X._RELEASE_TICKS)
        yield from self._chain([(flat(stages[1:]), X.GRASP_REL, X.GRASP_SPEED)], settle_ticks=X._DWELL_TICKS)
