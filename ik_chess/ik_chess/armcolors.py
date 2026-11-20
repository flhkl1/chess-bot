"""Per-robot arm colours for videos, applied to a compiled model (visual change only, idempotent, no scene.py hunk).

Robot r1 is White (pearl printed parts, light-grey servo bodies), robot r0 is Black (graphite parts, near-black servos). Every visual geom in a
robot's body subtree is recoloured, so later additions (wrist-camera mount, camera body) are covered automatically; servo bodies are recognised
by their material name ("sts3215"), everything else takes the part colour. `scheme=None` or `"stock"` keeps the vendored yellow/black."""
from __future__ import annotations

import numpy as np

SCHEMES = {
    "pearl-graphite": {1: dict(body=(0.93, 0.91, 0.86), joint=(0.60, 0.61, 0.63)),
                       0: dict(body=(0.21, 0.22, 0.25), joint=(0.07, 0.07, 0.08))},
}
DEFAULT = "pearl-graphite"


def apply(model, scheme=DEFAULT):
    if scheme in (None, "", "stock", "off"):
        return model
    sc = SCHEMES[scheme] if isinstance(scheme, str) else scheme
    import mujoco
    for k, cols in sc.items():
        try:
            base = model.body(f"r{k}_base").id
        except KeyError:
            continue
        for g in range(model.ngeom):
            if model.geom_group[g] >= 3 or model.geom_contype[g] or model.geom_conaffinity[g] or model.geom_rgba[g][3] <= 0:
                continue
            b = model.geom_bodyid[g]
            while b > 0 and b != base:
                b = model.body_parentid[b]
            if b != base:
                continue
            mid = model.geom_matid[g]
            servo = mid >= 0 and "sts3215" in mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MATERIAL, mid)
            model.geom_matid[g] = -1
            model.geom_rgba[g] = (*cols["joint" if servo else "body"], 1.0)
    return model
