"""CONCEPT ONLY (#141, cb-eckd): printable elbow sheave for the cable-and-sheave counterbalance (docs/ELBOW_OPTIONS.md).
Groove core radius 18 mm (the torque lever R), flanges 48 mm OD, 8 mm wide groove for 1 mm braided line, cable anchored through a 1.6 mm cross hole drilled in the core after printing.
The hub interface (bore and bolt circle) is a PLACEHOLDER: it must be matched to the forearm's elbow-end pattern before printing, which has NOT been done.
Print flat (axis up, 3 stacked layers of the groove profile), 6 walls, 40 % infill. Fits the 256 mm bed trivially.  -> stl/concepts/elbow_sheave_R18_concept.stl"""
import numpy as np, trimesh, pathlib
R, FL_R, GROOVE, FL_T, HUB_T = 18.0, 24.0, 8.0, 2.5, 3.0
def layer(r, z0, h):
    m = trimesh.creation.annulus(r_min=5.0, r_max=r, height=h, sections=96); m.apply_translation([0, 0, z0 + h / 2]); return m
parts = [layer(FL_R, 0, HUB_T), layer(R, HUB_T, GROOVE), layer(FL_R, HUB_T + GROOVE, FL_T)]      # PLACEHOLDER 10 mm bore only; the bolt holes depend on the real hub pattern
m = trimesh.util.concatenate(parts)
# the 1.6 mm cable anchor cross hole is a drilled feature (drill after printing); not modelled
out = pathlib.Path(__file__).resolve().parents[1] / "stl/concepts/elbow_sheave_R18_concept.stl"; m.export(out)
print(out, "watertight", m.is_watertight, "volume cm3 %.2f" % (m.volume / 1000), "mass g (PLA, 40%% infill est) %.1f" % (m.volume / 1000 * 1.24 * 0.6), "bbox", m.bounding_box.extents.round(1))
