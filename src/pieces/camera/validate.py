"""Validate the mask-painter occlusion against a brute-force ray-cast id buffer (trimesh) on a few scenes.
Run: python src/pieces/camera/validate.py results/pieces/camera/validate.json"""
import json
import sys
import time

import numpy as np

sys.path.insert(0, "src/pieces/camera")
from fit import place
from geom import F, H, K, W
from render import build_scene, occlusion


def zbuf(meshes_VF, cam, step=4):
    """Brute-force triangle z-buffer (per-pixel depth, id) at 1/step resolution. Independent of the mask painter."""
    w, h = W // step, H // step
    Ks = K.copy()
    Ks[:2] *= 1.0 / step
    depth = np.full((h, w), np.inf)
    ids = np.full((h, w), -1, int)
    for pid, (V, Fc) in enumerate(meshes_VF):
        p2, z = cam.proj(V, Ks)
        for tri in Fc:
            q, zz = p2[tri], z[tri]
            x0, x1 = int(max(np.floor(q[:, 0].min() - 0.5), 0)), int(min(np.ceil(q[:, 0].max() - 0.5), w - 1))
            y0, y1 = int(max(np.floor(q[:, 1].min() - 0.5), 0)), int(min(np.ceil(q[:, 1].max() - 0.5), h - 1))
            if x1 < x0 or y1 < y0:
                continue
            gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            d = (q[1, 1] - q[2, 1]) * (q[0, 0] - q[2, 0]) + (q[2, 0] - q[1, 0]) * (q[0, 1] - q[2, 1])
            if abs(d) < 1e-9:
                continue
            l0 = ((q[1, 1] - q[2, 1]) * (gx - q[2, 0]) + (q[2, 0] - q[1, 0]) * (gy - q[2, 1])) / d
            l1 = ((q[2, 1] - q[0, 1]) * (gx - q[2, 0]) + (q[0, 0] - q[2, 0]) * (gy - q[2, 1])) / d
            l2 = 1 - l0 - l1
            ins = (l0 >= 0) & (l1 >= 0) & (l2 >= 0)
            if not ins.any():
                continue
            zi = 1.0 / (l0 / zz[0] + l1 / zz[1] + l2 / zz[2])
            sub = depth[y0:y1 + 1, x0:x1 + 1]
            upd = ins & (zi < sub)
            sub[upd] = zi[upd]
            ids[y0:y1 + 1, x0:x1 + 1][upd] = pid
    return ids


def raycast_vis(items, cam, step=4):
    """Per-piece visible fraction = pixels it owns in the scene z-buffer / pixels it covers alone."""
    ids = zbuf([(it["V"], it["F"]) for it in items], cam, step)
    scene_cnt = np.bincount(ids[ids >= 0], minlength=len(items))
    alone = []
    for it in items:
        a_ids = zbuf([(it["V"], it["F"])], cam, step)
        alone.append((a_ids >= 0).sum())
    return scene_cnt / np.maximum(alone, 1)


if __name__ == "__main__":
    P = json.load(open("results/pieces/camera/positions.json"))
    rows = []
    for k, (idx, e, a) in enumerate([(0, 35, 180), (130, 55, 225), (250, 80, 0)]):
        pos = P[idx]
        items = build_scene([tuple(p) for p in pos["pieces"]])
        cam, d, ok = place(e, a)
        t = time.time()
        mine = np.array([r["vis"] for r in occlusion(items, cam, K)])
        t1 = time.time() - t
        t = time.time()
        ref = raycast_vis(items, cam)
        t2 = time.time() - t
        err = np.abs(mine - ref)
        print(f"scene {k} elev {e} az {a} n={len(items)} mean|diff|={err.mean():.3f} max={err.max():.3f} "
              f"mean vis mine {mine.mean():.3f} ref {ref.mean():.3f}  ({t1:.2f}s vs {t2:.0f}s)", flush=True)
        rows.append(dict(elev=e, az=a, fen=pos["fen"], mean_abs_diff=float(err.mean()), max_abs_diff=float(err.max()),
                         vis_mine=mine.tolist(), vis_ref=ref.tolist()))
    json.dump(rows, open(sys.argv[1], "w"))
