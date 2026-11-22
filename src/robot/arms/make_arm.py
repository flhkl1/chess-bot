#!/usr/bin/env python3
"""Parametric SO-101 generator: MJCF + URDF for any upper-arm / forearm extension (link-length changes only).

  python make_arm.py --upper-ext 100 --fore-ext 125 [--name my_arm] [--out DIR]     # extensions in mm beyond the STOCK links
  python make_arm.py --preset short | long                                          # named presets (below)
  from make_arm import build, PRESETS; xml, urdf = build(*PRESETS["long"])           # from Python, returns the file paths

`short` is the stock SO-101 (the stable default); `long` = (140, 150) is the chosen 57 mm all-green arm: the smallest extension (dU + dF = 290 mm) that stays all-green
under a DESIGN board border of 51 mm (the USCF maximum) with +-10 mm of base-distance error and +-1 deg of board yaw (see RESULTS.md and src/robot/arms/VERIFICATION.md);
`long150` = (150, 150) has 15 mm of extra placement slack instead of 5 mm; `long125` = (125, 125) is enough only for borders up to ~32 mm.
Joint names, axes, limits, servo dynamics and the TCP site `gripperframe` are those of the stock model, so IK/FK, policies and the camera
module work unchanged on any generated arm; only the shoulder-elbow and elbow-wrist spans grow (116 + dU, 135 + dF mm), the plate meshes are
the stock plates cut at their constant-section middle and stretched (same operation as lengthen_stl.py), and link mass/inertia are corrected
at 0.5 g per mm of added plate.
Outputs go next to the meshes (src/robot/arms/, meshdir "assets") unless --out is given; then meshdir is made absolute so the files load anywhere.
`--dynamics-only` keeps the stock meshes (no stretched mesh files are written): enough for kinematics and torques, not for pictures or collisions.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build_variants as BV  # noqa: E402

# name: (upper extension mm, forearm extension mm) beyond the stock links
PRESETS = {"short": (0.0, 0.0), "extended": (50.0, 50.0), "long125": (125.0, 125.0), "long": (140.0, 150.0), "long150": (150.0, 150.0)}


def build(upper_ext: float, fore_ext: float, name: str | None = None, out_dir: Path | None = None, dynamics_only: bool = False):
    """Write so101_<name>.xml/.urdf and return (xml_path, urdf_path). Extensions in mm beyond the stock links."""
    out_dir = Path(out_dir) if out_dir else HERE
    name = name or f"u{upper_ext:g}_f{fore_ext:g}"
    spec = dict(ue=upper_ext / 1000.0, fe=fore_ext / 1000.0, roll=False, swap_meshes=not dynamics_only)
    if out_dir.resolve() != HERE:
        spec["meshdir"] = HERE / "assets"
    out_dir.mkdir(parents=True, exist_ok=True)
    if not dynamics_only:
        for stem, cut, ext in (("upper_arm_so101_v1", BV.CUTS["upper_arm_so101_v1"], spec["ue"]), ("under_arm_so101_v1", BV.CUTS["under_arm_so101_v1"], spec["fe"])):
            if ext > 0:
                dst = HERE / "assets" / f"{stem}_ext{round(ext * 1000)}_lp.stl"
                if not dst.exists():
                    BV.stretch_mesh(HERE / "assets" / f"{stem}_lp.stl", dst, cut, ext)
    xml = out_dir / f"so101_{name}.xml"; urdf = out_dir / f"so101_{name}.urdf"
    BV.build_mjcf(HERE / "so101_stock.xml", name, spec, xml)
    BV.build_urdf(HERE / "so101_stock.urdf", name, spec, urdf)
    return xml, urdf


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--upper-ext", type=float); ap.add_argument("--fore-ext", type=float); ap.add_argument("--preset", choices=sorted(PRESETS))
    ap.add_argument("--name"); ap.add_argument("--out"); ap.add_argument("--dynamics-only", action="store_true")
    ap.add_argument("--border", type=float, help="board border width in mm: print the layout (pan axis and tray distances) for it")
    a = ap.parse_args()
    if a.preset:
        du, df = PRESETS[a.preset]; name = a.name or a.preset
    else:
        if a.upper_ext is None or a.fore_ext is None:
            ap.error("give --preset or both --upper-ext and --fore-ext")
        du, df = a.upper_ext, a.fore_ext; name = a.name
    xml, urdf = build(du, df, name, a.out, a.dynamics_only)
    print(xml); print(urdf)
    if a.border is not None:
        import layout
        print(f"layout for a {a.border:g} mm border: pan axis >= {layout.near_gap(a.border):g} mm from the playing area, tray/clock >= {layout.tray_offset(a.border):g} mm")


if __name__ == "__main__":
    main()
