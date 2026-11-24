"""Explicit-distance verification of the wrist camera housing (the housing is the part contacts cannot be trusted for).

Why: MuJoCo builds a body's collision tree at compile time from geoms that CAN collide, so a geom added with contype 0 (the measured housing `wristmount_*`) produces no contacts
and the planner's contact list never saw it (found on port-nov21-old: housing 0.26 mm from the h7 pawn while the planner reported 5.5 mm; fix 4a1053be adds explicit signed
distances to motion.Clearance). A test that counts CONTACTS is therefore vacuous for it. Everything here uses mj_geomDistance on the PHYSICS data, every tick.

Two hardware variants: `measured` (Jack's housing + bracket, contype 0, `setup.wrist_housing`) and `official` (IK_WRIST_HW=1 hex-nut mount + camera module, collision proxies with contype 1;
its `*_vis` meshes are visual only, covered by the proxies). `build_variant` builds the twin for one of them."""
from __future__ import annotations

import dataclasses
import os

import mujoco
import numpy as np

HOUSING_KEYS = ("wristhw", "wristmount")


def build_variant(rig, variant):
    """Twin for variant 'measured' (cfg.setup.wrist_housing, IK_WRIST_HW=0) or 'official' (IK_WRIST_HW=1, no measured housing). The env var is read at scene build time."""
    from real.twin import Twin
    assert variant in ("measured", "official")
    os.environ["IK_WRIST_HW"] = "1" if variant == "official" else "0"
    cfg = rig.cfg
    if variant == "official":
        cfg = dataclasses.replace(cfg, setup={k: v for k, v in (cfg.setup or {}).items() if k != "wrist_housing"})
    tw = Twin(cfg, rig.bm)
    assert_housing_covered(tw, variant)
    return tw


def housing_geom_ids(m, rb_shoulder):
    """Geoms under the robot's shoulder that belong to the camera / housing (name contains wristhw or wristmount), visual-only `_vis` meshes excluded."""
    sub = set()
    for b in range(m.nbody):
        x = b
        while x > 0:
            if x == rb_shoulder:
                sub.add(b)
                break
            x = int(m.body_parentid[x])
    return [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in sub and any(k in (m.geom(g).name or "") for k in HOUSING_KEYS) and not (m.geom(g).name or "").endswith("_vis")]


def assert_housing_covered(tw, variant=None):
    """Every camera / housing solid is in the clearance set: contact-capable ones in Clearance.arm_g, contype-0 ones in Clearance.mount_g (explicit distances)."""
    cl, m = tw.mo.cl, tw.w.m
    ids = housing_geom_ids(m, cl.rb["shoulder"])
    assert ids, "no camera / housing geoms found: the twin was built without the wrist hardware"
    arm, mount = set(cl.arm_g.tolist()), set(cl.mount_g)
    rows = []
    for g in ids:
        ct, ca = int(m.geom_contype[g]), int(m.geom_conaffinity[g])
        rows.append((m.geom(g).name, ct, ca))
        if ct == 0 and ca == 0:
            assert g in mount, f"housing geom {m.geom(g).name} has contype 0 and is NOT in Clearance.mount_g: the planner would never see it"
        else:
            assert g in arm, f"housing geom {m.geom(g).name} (contype {ct}) is not in Clearance.arm_g"
    if variant == "measured":
        assert len(mount) >= 1 and all(m.geom_contype[g] == 0 for g in mount), "measured housing expected as contype-0 solids"
    if variant == "official":
        assert not mount and all(m.geom_contype[g] > 0 for g in ids), "official hardware expected as contact-capable proxies"
    return rows


class ExplicitMonitor:
    """Per-tick explicit signed distances (m) on the physics data: housing vs pieces, vs the board / trays / clock (static), vs the floor, vs the arm's own proximal links;
    and every other arm geom vs pieces. Keeps the minimum of each and where it happened. Attach with `srv.hooks.append(mon.hook)`."""
    REACH = 0.05

    def __init__(self, tw):
        self.tw, self.w, self.cl = tw, tw.w, tw.mo.cl
        m, cl = self.w.m, self.cl
        self.hg = housing_geom_ids(m, cl.rb["shoulder"])
        hs = set(self.hg)
        self.other_arm = [int(g) for g in cl.arm_g if int(g) not in hs]
        self.piece = np.array([int(g) for gs in cl.piece_g.values() for g in gs])
        self.static = np.array([int(g) for g in cl.static_g if int(g) not in set(cl.floor_g)], int)
        self.floor = list(cl.floor_g)
        self.prox = np.array(cl.proximal_g, int)
        self.reset()

    def reset(self):
        self.min = {k: (1.0, None, -1) for k in ("housing_piece", "housing_static", "housing_floor", "housing_self", "arm_piece")}
        self.ticks = 0

    def _near(self, d, g1, cand):
        m = self.w.m
        if not len(cand):
            return cand
        return cand[np.linalg.norm(d.geom_xpos[cand] - d.geom_xpos[g1], axis=1) - m.geom_rbound[cand] - m.geom_rbound[g1] < self.REACH]

    def _upd(self, key, g1, cand):
        m, d = self.w.m, self.w.d
        for g2 in self._near(d, g1, np.asarray(cand, int)):
            dist = float(mujoco.mj_geomDistance(m, d, int(g1), int(g2), self.REACH, None))
            if dist < self.min[key][0]:
                self.min[key] = (dist, (m.geom(int(g1)).name, m.geom(int(g2)).name), self.ticks)

    def hook(self, s=None):
        self.ticks += 1
        for g in self.hg:
            self._upd("housing_piece", g, self.piece)
            self._upd("housing_static", g, self.static)
            self._upd("housing_floor", g, self.floor)
            self._upd("housing_self", g, self.prox)
        for g in self.other_arm:
            self._upd("arm_piece", g, self.piece)

    def report_mm(self):
        return {k: (None if v[1] is None else round(1000 * v[0], 2)) for k, v in self.min.items()} | {"ticks": self.ticks, "housing_geoms": len(self.hg)}

    def worst(self):
        return {k: v for k, v in self.min.items() if v[1] is not None}
