"""Write Blender config JSONs for stills / animations.   python make_cfg.py still R hero out.png [samples] [w h]"""
import json, sys, os
import numpy as np
from pathlib import Path
R = os.environ.get("SIMUL_RENDER_OUT", os.path.expanduser("~/.cache/claude-scratch/render"))
REPO = os.environ.get("SIMUL_RENDER_REPO", str(Path(__file__).resolve().parents[2]))
import math
FILES = {"R": "layout_R_one_row.json", "B": "layout_B_two_rows.json", "Bminus": "layout_Bminus_two_rows_one_rail.json"}
STOPIDX = {"R": 2, "B": 5, "Bminus": 5}
_J = {v: json.load(open(f"{REPO}/hardware/simul_rail/{f}")) for v, f in FILES.items()}
CENTER, STOP_X, CLX, DIST, CHEYE, CHTGT = {}, {}, {}, {"R": 4.2, "B": 3.2, "Bminus": 3.2}, {}, {}
for _v, _j in _J.items():
    CENTER[_v] = ((min(t["x0"] for t in _j["tables"]) + max(t["x1"] for t in _j["tables"])) / 2000, (min(t["y0"] for t in _j["tables"]) + max(t["y1"] for t in _j["tables"])) / 2000)
    STOP_X[_v] = _j["carriage_stops"][STOPIDX[_v]]["x"] / 1000
    _bars = [c["x_centre"] for c in _j["cross_bars"]]
    CLX[_v] = _bars[len(_bars) // 2 - 1] / 1000
    _dc = _j["drag_chain"]; _xf = _dc["fixed_end_x"] / 1000
    if _v == "R":
        _L, _Rr, _d = 2.3, 0.028, STOP_X[_v] - _xf
        _at = min((abs(_d) + math.pi * _Rr - _L) / 2, 0.0)
        _xb = _xf - math.copysign(1.0, _d) * _at * -1 if False else _xf + (-math.copysign(1.0, _d)) * _at
        CHEYE[_v] = [_xb + 0.27, -0.60, 0.98]; CHTGT[_v] = [_xb, -0.06, 0.76]
    else:
        _L, _Rr, _d = 1.3, 0.028, STOP_X[_v] - _xf
        _at = min((abs(_d) + math.pi * _Rr - _L) / 2, 0.0)
        _xb = _xf + (-math.copysign(1.0, _d)) * _at
        CHEYE[_v] = [_xb + 0.25, 0.45, 1.10]; CHTGT[_v] = [_xb, 0.69, 0.84]


def shots(var):
    cx, cy = CENTER[var]; r = DIST[var]
    u = np.array([-0.35, -0.80, 0.28]); u /= np.linalg.norm(u)
    eye = np.array([cx, cy, 0.8]) + r * u
    sx = STOP_X[var]
    ypan = 0.16 if var == "R" else 0.762
    return {
        "hero": dict(eye=eye.tolist(), target=[cx, cy - 0.05, 0.50], lens=24 if var == "R" else 30),
        "hero2": dict(eye=[cx + 0.9, cy - r * 0.55, 1.55], target=[cx - 0.2, cy, 0.72], lens=30, fstop=8.0),
        "chain": dict(eye=CHEYE[var], target=CHTGT[var], lens=50, fstop=8.0),
        "feet": dict(eye=[CLX[var] + 0.30, 0.30, 0.80], target=[CLX[var], 0.06, 0.755], lens=70, fstop=8.0),
        "carriage": dict(eye=[sx + 0.55, ypan - 0.75, 1.15], target=[sx, ypan, 0.90], lens=45),
        "clamps": dict(eye=[CLX[var] + 0.55, -0.55 if var == "R" else -0.55, 0.98], target=[CLX[var], 0.0, 0.77], lens=50, fstop=8.0),
    }


def make(kind, var, shot, out, samples=128, res=(1920, 1080), t=0.0, extra=None):
    names = [f"{'R' if var == 'R' else 'B'}_s{i}" for i in range(8)]
    cfg = dict(repo=REPO, sim=os.environ.get("SIMDIR", f"{R}/sim2"), variant=var, mode=kind, out=out, res=list(res), samples=samples,
               boards=[dict(sim=n) for n in names], plies=[dict(board=STOPIDX[var] if var == "R" else 1 + 0, stop=STOPIDX[var], speed=1.0)],
               shots=shots(var), shot=shot, t=t, scene_center=list(CENTER[var]), floor_center=list(CENTER[var]), oidn=True)
    if var != "R":
        cfg["plies"] = [dict(board=1, stop=5, speed=1.0)]
    cfg.update(extra or {})
    if os.environ.get("CPU"): cfg["cpu"] = True; cfg["threads"] = 4
    if os.environ.get("BASE_MM"): cfg["base_mm"] = float(os.environ["BASE_MM"])
    return cfg


if __name__ == "__main__":
    kind, var, shot, out = sys.argv[1:5]
    samples = int(sys.argv[5]) if len(sys.argv) > 5 else 128
    res = (int(sys.argv[6]), int(sys.argv[7])) if len(sys.argv) > 7 else (1920, 1080)
    p = f"{R}/cfg_{var}_{shot}.json"
    json.dump(make(kind, var, shot, out, samples, res), open(p, "w"), indent=1)
    print(p)


def anim_cfg(var, plies, out, res=(1280, 720), samples=16, hop_scale=1.0, frames=None, sim="sim3", shot_schedule=None, extra=None):
    """plies: list of (board_index, sim_name, stop_index, speed). Static boards use {R|B}_t{i}."""
    pre = "R" if var == "R" else "B"
    boards = [dict(sim=f"{pre}_t{i}") for i in range(8)]
    pl = []
    for b, name, stop, speed in plies:
        boards[b] = dict(sim=name)
        pl.append(dict(board=b, stop=stop, speed=speed, hold=0.6))
    sx = STOP_X[var]
    cx, cy = CENTER[var]
    r = DIST[var]
    sh = shots(var)
    sh["wide"] = dict(eye=sh["hero"]["eye"], target=sh["hero"]["target"], lens=sh["hero"]["lens"], fstop=8.0)
    ypan = 0.16 if var == "R" else 0.762
    sh["follow"] = dict(eye=[0.75, ypan - 0.95, 1.2], target=[0.05, ypan + 0.10, 0.86], eye_end=[0.55, ypan - 0.80, 1.05], target_end=[0.05, ypan + 0.10, 0.84], duration=30.0, follow=1.0, lens=40, fstop=5.6)
    cfg = dict(repo=REPO, sim=f"{R}/{sim}", variant=var, mode="anim", out=out, res=list(res), samples=samples, boards=boards, plies=pl,
               shots=sh, shot="wide", shot_schedule=shot_schedule or [[0.0, "wide"]], hop_scale=hop_scale, scene_center=list(CENTER[var]),
               floor_center=list(CENTER[var]), oidn=False, base_mm=82.6, frames=frames or [1, 10])
    cfg.update(extra or {})
    return cfg


def bwood_cfg(shot, out, res=(1920, 1080), samples=128, x_mm=1300.0, variant="BwoodLean", sim="sim6"):
    boards = [dict(sim=("BwL_t" if variant == "BwoodLean" else "Bw_t") + str(i)) for i in range(8)]
    cx, cy = 1.219, 0.6096
    sx = x_mm / 1000
    sh = {
        "hero": dict(eye=[-0.55, -1.55, 1.75], target=[cx, cy, 0.62], lens=28),
        "hero2": dict(eye=[2.9, -0.9, 1.35], target=[1.1, 0.62, 0.78], lens=30, fstop=8.0),
        "carriage": dict(eye=[sx + 0.60, 0.05, 1.18], target=[sx, 0.61, 0.86], lens=45, fstop=5.6),
        "wheels": dict(eye=[sx + 0.16, 0.36, 0.95], target=[sx - 0.04, 0.565, 0.79], lens=45, fstop=11.0),
        "servo": dict(eye=[sx - 0.55, 0.28, 0.98], target=[sx - 0.15, 0.61, 0.80], lens=50, fstop=5.6),
        "boards": dict(eye=[1.2, -0.25, 1.15], target=[1.2, 0.42, 0.76], lens=32, fstop=8.0),
        "boards2": dict(eye=[1.2, 1.45, 1.15], target=[1.2, 0.80, 0.76], lens=32, fstop=8.0),
        "wood": dict(eye=[0.35, -0.55, 0.48], target=[0.55, 0.25, 0.68], lens=35, fstop=5.6),
        "under": dict(eye=[1.0, 0.25, 0.30], target=[1.25, 0.60, 0.69], lens=28, fstop=8.0),
    }
    cfg = dict(repo=REPO, sim=f"{R}/{sim}", variant=variant, mode="still", out=out, res=list(res), samples=samples, boards=boards,
               plies=[dict(board=1, x_mm=x_mm, speed=1.0)], shots=sh, shot=shot, t=0.0, scene_center=[cx, cy], floor_center=[cx, cy], oidn=True)
    return cfg


def lean_anim_cfg(plies, out, speed=1.0, res=(1920, 1080), samples=2, frames=None, sim="sim6", total=None):
    """Lean B-wood animation. plies: list of (board_index, sim_name, x_mm); boards not played use BwL_t{i}. Real time (speed 1)."""
    boards = [dict(sim=f"BwL_t{i}") for i in range(8)]
    pl = []
    for b, name, x in plies:
        boards[b] = dict(sim=name)
        pl.append(dict(board=b, x_mm=x, speed=speed, hold=0.6))
    cx, cy = 1.219, 0.6096
    x0 = plies[0][2] / 1000
    sh = {
        "wide": dict(eye=[x0 - 0.9, -1.55, 1.45], target=[x0 + 0.6, 0.60, 0.80], eye_end=[x0 - 0.3, -1.0, 1.25], target_end=[x0 + 0.1, 0.60, 0.84], duration=6.0, lens=28),
        "follow": dict(eye=[0.55, -0.30, 1.22], target=[0.05, 0.62, 0.84], eye_end=[0.70, -0.15, 1.12], target_end=[0.05, 0.62, 0.84], duration=(total or 40.0) - 10.0, follow=1.0, lens=40),
        "wheels": dict(eye=[0.06, 0.40, 0.815], target=[-0.02, 0.58, 0.785], eye_end=[0.20, 0.38, 0.83], target_end=[-0.05, 0.60, 0.79], duration=4.0, follow=1.0, lens=70),
    }
    cfg = dict(repo=REPO, sim=f"{R}/{sim}", variant="BwoodLean", mode="anim", out=out, res=list(res), samples=samples, boards=boards, plies=pl,
               shots=sh, shot="wide", scene_center=[cx, cy], floor_center=[cx, cy], oidn=False, hop_scale=1.0, frames=frames or [1, 10],
               eevee=True, taa=2, bake=True, fstop=5.6, ee_light_shadows=[True, False, False])
    return cfg
