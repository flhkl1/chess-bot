"""Release-shift diagnosis: for every release on the board, the piece's xy shift from just before the jaws open to 0.3 s after, against
(1) piece base height above the board when the jaws start to open, (2) the piece's tilt in the grasp, (3) the jaw-opening speed.
python release_diag.py TRACE.npz [TRACE.npz ...]   -> per-piece-type table + Spearman correlations"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.25, knight_tidy=True)
rows = []
for path in sys.argv[1:]:
    z = np.load(path, allow_pickle=True)
    q, plyarr, fp = z["q"], z["ply"], float(z["frame_period_s"])
    ev = json.loads(str(z["events"]))
    for e in ev:
        if e["type"] != "release" or not e["piece"] or str(e.get("sq", "")).startswith("tray"):
            continue
        f, n = e["frame"], e["piece"]
        k = int(e["arm"])
        ga = w.meta["robots"][k]["qadr"][5]
        a = w.qadr[n]
        g = q[max(0, f - 14):f + 1, ga]
        i0 = int(np.argmax(g > g[0] + 0.02)) if (g > g[0] + 0.02).any() else len(g) - 1
        fs = max(0, f - 14) + i0                                  # first frame of the opening
        fs = max(0, fs - 1)
        quat = q[fs][a + 3:a + 7]
        R22 = 1 - 2 * (quat[1] ** 2 + quat[2] ** 2)               # cos(tilt)
        tilt = float(np.degrees(np.arccos(np.clip(R22, -1, 1))))
        height = float(q[fs][a + 2] - w.L.board_top) * 1000
        speed = float(np.max(np.diff(g)) / fp) if len(g) > 1 else 0.0
        fe = min(f + 4, len(q) - 1)
        shift = float(np.linalg.norm(q[fs:fe + 1, a:a + 2] - q[fs][a:a + 2], axis=1).max() * 1000)
        rows.append((n.split("_")[1], shift, height, tilt, speed, path))
from scipy.stats import spearmanr
print(f"releases analysed: {len(rows)}")
print("| piece | n | shift median / p95 / max mm | height at opening median mm | tilt in the grasp median deg | opening speed median rad/s |")
print("|---|---|---|---|---|---|")
for t in "PNBRQK":
    r = [x for x in rows if x[0] == t]
    if not r:
        continue
    s = np.array([x[1] for x in r])
    print(f"| {t} | {len(r)} | {np.median(s):.2f} / {np.percentile(s, 95):.2f} / {s.max():.2f} | {np.median([x[2] for x in r]):.1f} | {np.median([x[3] for x in r]):.1f} | {np.median([x[4] for x in r]):.2f} |")
A = np.array([[x[1], x[2], x[3], x[4]] for x in rows])
for j, nm in ((1, "height above the board"), (2, "tilt in the grasp"), (3, "jaw-opening speed")):
    rho, p = spearmanr(A[:, 0], A[:, j])
    print(f"Spearman(shift, {nm}) = {rho:+.2f} (p={p:.3f}, n={len(A)})")
for t in "PNBRQK":
    r = np.array([[x[1], x[2], x[3], x[4]] for x in rows if x[0] == t])
    if len(r) > 6:
        print(t, " ".join(f"rho({nm})={spearmanr(r[:,0], r[:,j])[0]:+.2f}" for j, nm in ((1, "height"), (2, "tilt"), (3, "speed"))))
