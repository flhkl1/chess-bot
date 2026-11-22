"""Per-tick record of the EXACT commanded stream (what `Servo.tick` receives: the final smoothed trajectory) plus what the world looked like."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class StreamTrace:
    """Parallel per-tick lists; `arrays()` gives numpy views. One row per control tick (50 Hz) of any robot."""
    t: list = field(default_factory=list)
    arm: list = field(default_factory=list)            # robot index that ticked
    q_cmd: list = field(default_factory=list)          # 6 joint targets (rad), gripper last
    q: list = field(default_factory=list)              # 6 measured joints
    tcp: list = field(default_factory=list)            # measured TCP (world, m)
    held: list = field(default_factory=list)           # piece in the jaws of that arm (name or None)
    focus: list = field(default_factory=list)          # piece being grasped / placed (the one allowed to touch)
    clear: list = field(default_factory=list)          # arm/held-piece clearance to everything else (m), NaN when not sampled
    clear_who: dict = field(default_factory=dict)      # tick -> (geom1, geom2, body1, body2) of the closest pair, for samples below 2 mm
    limits: tuple = None                               # (lo, hi) of joints 0-4

    def arrays(self):
        return dict(t=np.array(self.t), arm=np.array(self.arm), q_cmd=np.array(self.q_cmd), q=np.array(self.q),
                    tcp=np.array(self.tcp), clear=np.array(self.clear))

    def arm_rows(self, k):
        return np.flatnonzero(np.array(self.arm) == k)

    def digest(self):
        """sha256 of the commanded stream rounded to 1e-9 rad: identical for identical runs."""
        import hashlib
        a = self.arrays()
        h = hashlib.sha256()
        h.update(np.round(a["q_cmd"], 9).tobytes())
        h.update(np.round(a["t"], 9).tobytes())
        h.update(np.asarray(a["arm"], np.int8).tobytes())
        return h.hexdigest()


def attach(world, skills, clear_every=3, player=None):
    """Hook every robot's tick. Clearance (a MuJoCo collision query) is sampled every `clear_every` ticks of an arm; 0 disables it."""
    tr = StreamTrace()
    cnt = [0] * world.nrob

    def hook(srv):
        k = srv.k
        mo = skills[min(k, len(skills) - 1)] if skills else None
        tr.t.append(world.clock.t)
        tr.arm.append(k)
        tr.q_cmd.append(np.array(srv.q_cmd, float))
        q = srv.q()
        tr.q.append(q)
        tr.tcp.append(world.kins[k].fk(q[:5])[0])
        held = mo.held if mo is not None else None
        tr.held.append(held)
        tr.focus.append(mo.focus if mo is not None else None)
        c = np.nan
        cnt[k] += 1
        if clear_every and mo is not None and cnt[k] % clear_every == 0:
            ig = {mo.focus} if mo.focus else set()
            if player is not None:          # the pieces this ply handles on purpose (mover, victim, castling rook, re-centred): the arm grasps them by design (Player._touch_hook's own notion)
                ig |= set(player.handled) | {x for x in (player.ctx or {}).values() if isinstance(x, str)} | {s_.focus for s_ in skills if s_.focus}
            ig = tuple(ig)
            c, who = mo.cl.min_dist(np.array(srv.q_cmd, float), held, mo.rel if held else None, ignore=ig, detail=True)
            c = float(c)
            if who and any(("btn_" in str(x) or str(x).startswith("clock")) for x in who):
                c = np.nan            # the clock press: the gripper touches the button and the clock body by design
            elif c < 0.002:
                tr.clear_who[len(tr.t) - 1] = (who, held, mo.focus)
        tr.clear.append(c)

    tr.limits = world.servos[0]._joint_limits()
    world.clock.hooks.append(hook)
    return tr
