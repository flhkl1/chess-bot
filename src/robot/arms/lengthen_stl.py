#!/usr/bin/env python3
"""Lengthen a stock SO-101 link plate (full-resolution STL from SO-ARM100) by cutting at the constant-section middle and moving the far end.

  python lengthen_stl.py --stl upper_arm_so101_v1.stl --which upper --extra 125 --out Upper_arm_ext125.stl
  python lengthen_stl.py --stl under_arm_so101_v1.stl --which fore  --extra 125 --out Under_arm_ext125.stl

Stock STL units are metres; the output keeps the unit and the part's frame, so the screw patterns and servo pockets stay where they were:
every vertex with x < CUT (mesh frame, mm) moves by -extra in x. CUT is 15 mm for the upper arm and 11 mm for the forearm (where the plate
section is constant); the shoulder end (+x) of the upper arm and the elbow end (+x) of the forearm do not move, the elbow / wrist end moves.
The same operation is what the MJCF/URDF models and the FEA use. Check: the longest dimension grows by exactly `extra`, volume grows by ~extra x section.
"""
import argparse
from pathlib import Path

import trimesh

CUT_MM = {"upper": 15.0, "fore": 11.0}


def lengthen(stl, which, extra_mm):
    m = trimesh.load(stl)
    v = m.vertices * 1000.0
    v[v[:, 0] < CUT_MM[which], 0] -= extra_mm
    m.vertices = v / 1000.0
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stl", required=True); ap.add_argument("--which", choices=["upper", "fore"], required=True)
    ap.add_argument("--extra", type=float, required=True, help="added length in mm beyond the STOCK plate"); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    src = trimesh.load(a.stl)
    m = lengthen(a.stl, a.which, a.extra)
    m.export(a.out)
    print(f"{Path(a.stl).name}: {src.extents.max()*1000:.1f} mm -> {m.extents.max()*1000:.1f} mm, watertight={m.is_watertight}, volume {src.volume*1e9:.0f} -> {m.volume*1e9:.0f} mm^3")


if __name__ == "__main__":
    main()
