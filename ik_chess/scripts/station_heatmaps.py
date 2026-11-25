"""Top-down tilt heat maps (same colours and categories as results/arm_choice/feh/04-02_heat_topdown.png, #31) for each B-wood board at its off-centre station (dx -170 mm), long arm.
Each square shows the SMALLEST gripper tilt (deg from vertical) at which the arm grasps BOTH a pawn (its height) and a king (65% height) there, i.e. the worse of the two: dark green <= 2, light green <= 15,
yellow <= 30, orange <= 45, red <= 70, grey unreachable. Same IK check and grasp heights as scripts/reach_bwood.py. Also row 2 #0 with the board 15 mm nearer the rail (15 mm border trim).
Usage: python ik_chess/scripts/station_heatmaps.py OUTDIR [BOARD ...]   (PNGs + captions.txt)"""
import sys, json, gc, importlib.util as u
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.patches import Rectangle, Circle
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.reach import SEEDS
J = R.J
DX = -0.170
TILTS = [0.0, 2.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 55.0, 70.0]
SQS = [f + r for f in "abcdefgh" for r in "12345678"]
CM = ListedColormap(["#2ca02c", "#98df8a", "#ffdd57", "#ff9f40", "#d62728", "#7f7f7f"])
NORM = BoundaryNorm([0, 5, 17, 35, 47, 75, 100], CM.N)       # the 04-02 bins: <=2 | <=15 | <=30 | <=45 | <=70 | unreachable (shown as 90)


def min_tilt(kin, p):
    """Smallest |tilt| (deg) at which the arm can put the TCP at p, over both lean signs, all four jaw headings and the standard seeds; None = unreachable within 70 deg."""
    for t in TILTS:
        for sgn in ((1.0,) if t == 0.0 else (1.0, -1.0)):
            for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
                for sd in SEEDS:
                    q, e, te, he = kin.solve(p, yaw, sgn * t, sd, iters=60)
                    if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                        return t
    return None


def category(t):
    return 5 if t is None else (0 if t <= 2 else 1 if t <= 15 else 2 if t <= 30 else 3 if t <= 45 else 4)


def one(bi, outdir, dy=0.0, tag=""):
    w, L, bd = R.make(bi)
    from ik_chess.motion import Skills
    mo = Skills(w, 0, log=None)
    kin = w.kins[0]
    pan = np.asarray(mo.kin.pan_xy) + np.array([DX, 0.0])
    hh = [L.piece_height("pawn"), 0.65 * L.piece_height("king")]
    vals = {}
    for sq in SQS:
        xy = np.asarray(L.square_xy(sq), float) + np.array([0.0, dy])
        worst = 0.0
        for h in hh:
            t = min_tilt(kin, [xy[0] - DX, xy[1], L.board_top + h])
            if t is None:
                worst = None; break
            worst = max(worst, t)
        vals[sq] = worst
    cats = [category(vals[s]) for s in SQS]
    n_dark, n_light = cats.count(0), cats.count(1)
    n_other = 64 - n_dark - n_light
    dist = {s: float(np.linalg.norm(np.asarray(L.square_xy(s)) + np.array([0.0, dy]) - pan)) * 1000 for s in SQS}
    far = sorted(SQS, key=lambda s: -dist[s])[:8]
    margins = []
    for s in far:
        xy = np.asarray(L.square_xy(s), float) + np.array([0.0, dy]); d = (xy - pan) / np.linalg.norm(xy - pan)
        m = None
        for ext in range(0, 65, 5):
            p = [xy[0] + d[0] * ext / 1000.0 - DX, xy[1] + d[1] * ext / 1000.0, L.board_top + hh[0]]
            t = min_tilt(kin, p)
            if t is not None and t <= 15:
                m = ext
            else:
                break
        margins.append((s, m, round(dist[s])))
    # figure
    sqm = bd["square_mm"]
    fig, ax = plt.subplots(figsize=(9.5, 8.5))
    for s in SQS:
        xy = (np.asarray(L.square_xy(s), float) + np.array([0.0, dy])) * 1000
        v = vals[s]
        ax.add_patch(Rectangle((xy[0] - sqm / 2, xy[1] - sqm / 2), sqm, sqm, color=CM(NORM(90 if v is None else v)), ec="k", lw=0.5))
        ax.text(xy[0], xy[1] + sqm * 0.12, s, ha="center", va="center", fontsize=6)
        ax.text(xy[0], xy[1] - sqm * 0.22, "-" if v is None else f"{int(v)}", ha="center", va="center", fontsize=7, weight="bold")
    ax.plot(pan[0] * 1000, pan[1] * 1000, "k^", ms=13); ax.text(pan[0] * 1000 + 12, pan[1] * 1000 + 8, f"pan axis (station x {pan[0] * 1000:.0f} mm)", fontsize=8)
    ax.add_patch(Circle((pan[0] * 1000, pan[1] * 1000), 480, fill=False, ls="--", ec="0.4", lw=0.8))
    ax.text(pan[0] * 1000 + 340, pan[1] * 1000 + (-345 if bd["row"] == 1 else 345), "480 mm reach", fontsize=7, color="0.4")
    seam = J["table"]["y1"] / 2
    ax.axhspan(554.6, 664.6, color="0.8", alpha=0.7); ax.text(pan[0] * 1000 - 330, seam - 8, "beams / carriage channel (rail)", fontsize=7, color="0.35")
    k = next(c for c in J["clocks"] if c["board"] == f"row{bd['row']}_{bd['index']}")
    ax.add_patch(Rectangle((k["x"] - k["size_mm"][0] / 2, k["y"] - k["size_mm"][1] / 2), k["size_mm"][0], k["size_mm"][1], fc="#bbbbff", ec="k", lw=0.8)); ax.text(k["x"], k["y"], "clock", ha="center", fontsize=7)
    x0, x1 = pan[0] * 1000 - 400, pan[0] * 1000 + 700
    ax.set_xlim(x0, x1)
    ax.set_ylim((seam + 60, seam - 640) if False else ((0, seam + 60) if bd["row"] == 1 else (seam - 60, J["table"]["y1"])))
    ax.set_aspect("equal"); ax.set_xlabel("table x, mm (along the rail)"); ax.set_ylabel("table y, mm")
    ttl = f"B-wood row {bd['row']} #{bd['index']} ({bd['kind']}, {sqm} mm squares) at its station, dx {DX * 1000:.0f} mm from the board centre" + (f", board {abs(dy) * 1000:.0f} mm nearer the rail (border trimmed)" if dy else "")
    ax.set_title(ttl + f"\n{n_dark} dark green (<=2 deg), {n_light} light green (<=15), {n_other} other; number = smallest gripper tilt, deg (worse of pawn and king); - = unreachable", fontsize=9)
    cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=NORM, cmap=CM), ax=ax, ticks=[2.5, 11, 26, 41, 61, 87], shrink=0.5)
    cb.ax.set_yticklabels(["<=2 (vertical)", "<=15", "<=30", "<=45", "<=70", "unreachable"])
    name = f"{bi:02d}_row{bd['row']}_n{bd['index']}_{sqm}mm{tag}.png"
    fig.savefig(Path(outdir) / name, dpi=100); plt.close(fig)
    cap = (f"{name}: B-wood row {bd['row']} #{bd['index']} {bd['kind']} {sqm} mm{(' (board 15 mm nearer the rail, border trimmed)' if dy else '')}; station dx {DX * 1000:.0f} mm; {n_dark} dark green (<=2), {n_light} light green (<=15), {n_other} other"
           f" [{', '.join(s for s in SQS if cats[SQS.index(s)] >= 2)}]; far-rank reach margin (extra mm the 8 farthest squares allow at <=15 deg; distance from the pan axis): "
           + ", ".join(f"{s} {'unreachable' if m is None else str(m) + ' mm'} ({d} mm)" for s, m, d in margins)
           + f"; within 2 cm of the reach limit: {[s for s, m, d in margins if m is None or m < 20]}")
    print("HM", cap, flush=True)
    with open(Path(outdir) / "captions.txt", "a") as f:
        f.write(cap + "\n")
    del w, mo
    gc.collect()


if __name__ == "__main__":
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    boards = [int(a) for a in sys.argv[2:]] or list(range(8))
    for bi in boards:
        one(bi, out)
        if bi == 4:
            one(bi, out, dy=-0.015, tag="_trim15mm")
