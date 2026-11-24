"""Write Blender config JSONs for stills / animations.   python make_cfg.py still R hero out.png [samples] [w h]"""
import json, sys, os
import numpy as np
R = os.path.expanduser("~/.cache/claude-scratch/render")
REPO = os.path.expanduser("~/berkeley/cs180/final_project/chess-bot-render")
CENTER = {"R": (2.44, 0.38), "B": (1.22, 0.76), "Bminus": (1.22, 0.76)}
DIST = {"R": 5.7, "B": 3.2, "Bminus": 3.2}
STOP_X = {"R": 1.4972, "B": 0.998, "Bminus": 0.998}      # carriage at board 2 (R) / pair 1 stop 1 (B)
CLX = {"R": 1.7752, "B": 1.2192, "Bminus": 1.2192}
CHEYE = {"R": [3.35, -0.60, 0.98], "B": [1.95, 0.45, 1.10], "Bminus": [1.95, 0.45, 1.10]}
CHTGT = {"R": [3.08, -0.06, 0.76], "B": [1.70, 0.69, 0.84], "Bminus": [1.70, 0.69, 0.84]}
STOPIDX = {"R": 2, "B": 5, "Bminus": 5}


def shots(var):
    cx, cy = CENTER[var]; r = DIST[var]
    u = np.array([-0.35, -0.80, 0.28]); u /= np.linalg.norm(u)
    eye = np.array([cx, cy, 0.8]) + r * u
    sx = STOP_X[var]
    ypan = 0.16 if var == "R" else 0.762
    return {
        "hero": dict(eye=eye.tolist(), target=[cx, cy - 0.05, 0.50], lens=30),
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
