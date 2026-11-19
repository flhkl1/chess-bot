"""Render and save metrology cases (needs MuJoCo + EGL: run through dibs). python metrology_render.py OUTDIR SPEC [SPEC ...]
SPEC = set:style:border_mm:thick_mm:seed[:colours[:size_w[:wrist_squares comma separated[:n_displaced]]]]   e.g. fide_c02:walnut:25:20:1"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrology_sim as MS

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
for spec in sys.argv[2:]:
    f = spec.split(":")
    name, style, border, thick, seed = f[0], f[1], float(f[2]), float(f[3]), int(f[4])
    colours = f[5] if len(f) > 5 else "default"
    W = int(f[6]) if len(f) > 6 else 1280
    size = (W, W * 9 // 16)
    p = out / (spec.replace(":", "_") + ".pkl.gz")
    if p.exists():
        continue
    ws = tuple(x for x in f[7].split(",") if x) if len(f) > 7 else ()
    disp = (int(f[8]), 10.0) if len(f) > 8 and f[8] else None
    c = MS.build_case(name, style, border, thick, seed, size=size, piece_colours=colours, render_oracle=disp is None, wrist_squares=ws, displace=disp, offset_frac=0.03 if disp else 0.10)
    MS.save_case(c, p)
    print("saved", p, flush=True)
    del c
