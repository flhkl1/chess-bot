"""Pack the follower's printed parts onto the fewest Bambu X1C plates (256 x 256 mm), by their top-view hulls (the pinned print orientations of the STLs) with rotation about z.
Each part's hull is grown by SPACING/2 (tree supports and first-layer squish need room) and the bed is shrunk by MARGIN.  Output: plates.json (per plate: part, rotation, x, y of the part's STL-frame
origin, so that tools/build_packed_3mfs.py can place the objects exactly) and a top-view figure per plate.
  python tools/pack_plates.py [--spacing 8] [--margin 4] -> slicer/packing/plates.json, drawings/packing/*.png"""
import itertools, json, math, pathlib, sys
import numpy as np, trimesh
from shapely import affinity
from shapely.geometry import MultiPoint, box
ROOT = pathlib.Path(__file__).resolve().parents[1]
arg = lambda n, d: float(sys.argv[sys.argv.index(n) + 1]) if n in sys.argv else d
SPACING, MARGIN, BED = arg("--spacing", 8.0), arg("--margin", 3.0), 256.0
PARTS = {"upper_arm": "stl/long_arm/Upper_arm_SO101_plus140_spring.stl", "forearm": "stl/long_arm/Under_arm_SO101_plus150.stl", "bracket": "stl/springs/Rotation_Pitch_SO101_springpost.stl",
         "shoe_L": "stl/cclamp_shoe/Cclamp_shoe.stl", "shoe_R": "stl/cclamp_shoe/Cclamp_shoe.stl", "camera_mount": "stl/optional/wrist_hexnut_camera_mount.stl",
         "gauge_0": "upstream/SO-ARM100/STL/Gauges/Gauge_0.STL", "gauge_tight_1": "upstream/SO-ARM100/STL/Gauges/Gauge_tight_1.STL"}
HULL = {k: MultiPoint(trimesh.load(ROOT / f).vertices[:, :2]).convex_hull for k, f in PARTS.items()}
EXCL = box(0, 0, 18.0 + 4.0, 28.0 + 4.0)               # X1C project bed_exclude_area 0x0..18x28 (front-left), grown by 4 mm
FREE = box(MARGIN, MARGIN, BED - MARGIN, BED - MARGIN).difference(EXCL)
def place(plate, name, step=3.0, rot_step=5.0, rots=None):
    """First position (scanning the bed) where HULL[name] (rotated) grown by SPACING/2 fits inside the free bed and clears the placed parts. -> (angle, dx, dy, polygon) or None"""
    h0 = HULL[name]; c = h0.centroid
    for ang in (rots if rots is not None else np.arange(0, 180, rot_step)):
        h = affinity.rotate(h0, ang, origin=c); g = h.buffer(SPACING / 2); x0, y0, x1, y1 = g.bounds
        for ty in np.arange(MARGIN - y0, BED - MARGIN - y1 + 1e-6, step):
            for tx in np.arange(MARGIN - x0, BED - MARGIN - x1 + 1e-6, step):
                gg = affinity.translate(g, tx, ty)
                if not FREE.contains(gg) or any(gg.intersects(p["grown"]) for p in plate): continue
                return float(ang), float(tx), float(ty), affinity.translate(h, tx, ty), gg
    return None
def pack(names):
    plate = []
    for n in sorted(names, key=lambda n: -HULL[n].area):
        rots = [45.0 + d for d in np.arange(-6, 6.1, 1.0)] + [135.0 + d for d in np.arange(-6, 6.1, 1.0)] if n in ("upper_arm", "forearm") else None
        if n == "upper_arm":    # long axis is y: rotate to +-45 deg about the bed centre diagonal
            pass
        r = place(plate, n, step=2.0 if n in ("upper_arm", "forearm") else 3.0, rots=rots)
        if r is None: return None
        ang, tx, ty, poly, grown = r; plate.append(dict(name=n, angle=ang, tx=tx, ty=ty, poly=poly, grown=grown))
    return plate
if __name__ == "__main__":
    smalls = ["bracket", "shoe_L", "shoe_R", "camera_mount", "gauge_0", "gauge_tight_1"]
    sols = []
    for mask in range(2 ** len(smalls)):
        A = ["upper_arm"] + [s for i, s in enumerate(smalls) if mask >> i & 1]; B = ["forearm"] + [s for i, s in enumerate(smalls) if not mask >> i & 1]
        pa = pack(A)
        if pa is None: continue
        pb = pack(B)
        if pb is not None: sols.append((A, B)); print("TWO PLATES OK:", A, "|", B, flush=True); break
    print("two-plate solutions:", len(sols))
