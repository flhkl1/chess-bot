#!/usr/bin/env python3
"""Measure link lengths of the two variant arms from rabhishek100/so101-6dof-and-extended-versions' STLs (mm).

  python measure_stls.py --variant-repo third_party/so101var --stock third_party/vla-chess/assets/so101/assets --out results/arm_choice

Method
 1. Link parts (`*_links_mod.stl`): split into connected components; the longest dimension of the upper-arm and forearm
    plates vs the stock STLs (assets/upper_arm_so101_v1.stl, under_arm_so101_v1.stl).
 2. Joint spans (`*_assembled_mod.stl`, ~1.2 M triangles, pose arbitrary): every STS3215 servo horn is a connected component of
    volume 823.28 mm^3; its centroid lies on the joint axis. Distances between horn centroids are pose independent.
    Extended: the lift, elbow and wrist-flex horns are all found. 6-DoF: the lift and wrist-flex horns are found; the elbow
    horn is fused into the plate, so the elbow axis is taken from the upper-arm plate (identical to stock, section 1)
    as lift + (-112.57 along the plate, +28 across) and cross-checked against the elbow servo case centroid.
 3. Stretch check: the stock plate cut at its constant-section middle and the distal half moved +50 mm is compared with the
    variant STL plate (symmetric Chamfer distance after ICP).
Writes measurements.json and two figures.
"""
import argparse
import itertools
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from trimesh.registration import icp

HORN_VOL = 823.28


def parts_of(path, min_faces=500):
    return [p for p in trimesh.load(path).split(only_watertight=False) if len(p.faces) >= min_faces]


def horns(parts):
    out = []
    for p in parts:
        if len(p.faces) > 3000 and p.is_watertight and abs(abs(p.volume) - HORN_VOL) < 1.0:
            out.append(p.centroid)
    return np.array(out)


def rot_candidates():
    rots = []
    for perm in itertools.permutations(range(3)):
        for sg in itertools.product([1, -1], repeat=3):
            R = np.zeros((3, 3))
            for i, j in enumerate(perm):
                R[i, j] = sg[i]
            if np.linalg.det(R) > 0:
                rots.append(R)
    return rots


def chamfer_after_icp(a: trimesh.Trimesh, b: trimesh.Trimesh):
    """Symmetric mean surface distance (mm) of a to b after the best of 24 axis-aligned PCA initialisations + ICP."""
    pa = a.sample(6000, seed=0) if False else trimesh.sample.sample_surface(a, 6000, seed=0)[0]
    pb = trimesh.sample.sample_surface(b, 6000, seed=1)[0]
    ca, cb = pa.mean(0), pb.mean(0)
    Ta = trimesh.bounds.oriented_bounds(a)[0]; Tb = trimesh.bounds.oriented_bounds(b)[0]
    best = None
    for R in rot_candidates():
        M = np.eye(4); M[:3, :3] = R
        init = np.linalg.inv(Tb) @ M @ Ta
        if np.linalg.det(init[:3, :3]) < 0:
            continue
        T, _, _ = icp(pa, pb, initial=init, max_iterations=50, scale=False)
        q = trimesh.transform_points(pa, T)
        d1 = cKDTree(pb).query(q)[0].mean(); d2 = cKDTree(q).query(pb)[0].mean()
        sc = 0.5 * (d1 + d2)
        if best is None or sc < best[0]:
            best = (sc, T)
    return best


def stretched(stock_stl, cut, extra=50.0):
    m = trimesh.load(stock_stl); m.apply_scale(1000)
    v = m.vertices.copy(); v[v[:, 0] > cut, 0] += extra; m.vertices = v
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant-repo", required=True)
    ap.add_argument("--stock", required=True, help="stock SO-101 assets dir (upper_arm_so101_v1.stl, ...)")
    ap.add_argument("--out", default="results/arm_choice")
    a = ap.parse_args()
    V = Path(a.variant_repo) / "stl_files"; S = Path(a.stock); out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    res = {}

    # 1. link parts
    stock = {}
    for n in ("upper_arm_so101_v1", "under_arm_so101_v1"):
        m = trimesh.load(S / f"{n}.stl"); m.apply_scale(1000); stock[n] = m
        res[f"stock_{n}_length_mm"] = round(float(m.extents.max()), 1)
    ext_parts = parts_of(V / "so101_extended/SO101_extended_links_mod.stl", 2000)
    six_parts = parts_of(V / "so101_6dof/SO101_dof6_modified_links_mod.stl", 2000)
    res["extended_links_part_lengths_mm"] = sorted(round(float(p.extents.max()), 1) for p in ext_parts)
    res["so6dof_links_part_extents_mm"] = [sorted(np.round(p.bounding_box_oriented.extents, 1).tolist()) for p in six_parts]

    # 3. stretch check on the extended plates
    chk = {}
    for n, cut in (("upper_arm_so101_v1", 15.0), ("under_arm_so101_v1", 11.0)):
        target = min(ext_parts, key=lambda p: abs(p.extents.max() - (stock[n].extents.max() + 50)))
        st = stretched(S / f"{n}.stl", cut)
        c_stretch, _ = chamfer_after_icp(st, target)
        c_stock, _ = chamfer_after_icp(stock[n], target)
        chk[n] = dict(chamfer_stretched_mm=round(float(c_stretch), 2), chamfer_unstretched_mm=round(float(c_stock), 2))
    res["stretch_check"] = chk
    # 6-DoF upper arm vs stock upper arm
    up6 = min(six_parts, key=lambda p: abs(p.bounding_box_oriented.extents.max() - 142.2))
    c6, _ = chamfer_after_icp(stock["upper_arm_so101_v1"], up6)
    res["so6dof_upper_arm_vs_stock_chamfer_mm"] = round(float(c6), 2)

    # 2. joint spans
    ext = parts_of(V / "so101_extended/S101_extended_assembled_mod.stl")
    he = horns(ext)  # x, y, z (arm plane = x-y)
    res["extended_horns_xyz"] = np.round(he, 1).tolist()
    lift = he[np.argmin(np.hypot(he[:, 0] - 45.5, he[:, 1] - 120.2))]
    elbow = he[np.argmin(np.hypot(he[:, 0] - 3.3, he[:, 1] - 279.8))]
    wrist = he[np.argmin(np.hypot(he[:, 0] - 142.7, he[:, 1] - 400.8))]
    res["extended_lift_elbow_mm"] = round(float(np.linalg.norm(lift[:2] - elbow[:2])), 1)
    res["extended_elbow_wrist_mm"] = round(float(np.linalg.norm(elbow[:2] - wrist[:2])), 1)

    six = parts_of(V / "so101_6dof/SO101_dof6_assembled_mod.stl")
    h6 = horns(six)  # arm plane = y-z
    res["so6dof_horns_xyz"] = np.round(h6, 1).tolist()
    lift6 = h6[np.argmin(np.hypot(h6[:, 1] - 119.4, h6[:, 2] - 151.4))]
    wrist6 = h6[np.argmin(np.hypot(h6[:, 1] - 152.1, h6[:, 2] - 173.2))]
    elbow6 = lift6[1:] + np.array([28.0, -112.57])   # plate along -z, stock elbow offset 28 across
    # elbow servo case (volume 34537 mm^3, 25 mm wide) centroid z as an independent check of the plate-derived elbow height
    case = [p for p in six if p.is_watertight and abs(abs(p.volume) - 34537) < 5 and p.centroid[2] < 60]
    res["so6dof_elbow_case_centroid_z_mm"] = [round(float(p.centroid[2]), 1) for p in case]
    res["so6dof_elbow_from_plate_yz"] = np.round(elbow6, 1).tolist()
    res["so6dof_lift_elbow_mm"] = round(float(np.hypot(*(lift6[1:] - elbow6))), 1)
    res["so6dof_elbow_wrist_mm"] = round(float(np.hypot(*(wrist6[1:] - elbow6))), 1)
    res["stock_lift_elbow_mm"] = round(float(np.hypot(0.11257, 0.028) * 1000), 1)
    res["stock_elbow_wrist_mm"] = round(float(np.hypot(0.1349, 0.0052) * 1000), 1)
    (out / "measurements.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))

    # ---------- figures
    fig, axs = plt.subplots(2, 2, figsize=(13, 7))
    for ax, n, ttl in ((axs[0, 0], "upper_arm_so101_v1", "Upper-arm plate"), (axs[1, 0], "under_arm_so101_v1", "Forearm plate")):
        st = stock[n]; strh = stretched(S / f"{n}.stl", 15.0 if n.startswith("upper") else 11.0)
        for m, c, lab in ((st, "tab:blue", f"stock {st.extents.max():.1f} mm"), (strh, "tab:red", f"stock stretched +50 mm = {strh.extents.max():.1f} mm")):
            p = trimesh.sample.sample_surface(m, 8000, seed=0)[0]
            ax.scatter(p[:, 0], p[:, 2] + (0 if c == "tab:blue" else -75), s=0.3, c=c, label=lab)
        ax.set_aspect("equal"); ax.set_title(ttl + ": stock (blue) and stock cut + distal half moved +50 mm (red, shifted down)", fontsize=9); ax.legend(markerscale=20, fontsize=8)
    for ax, n, cut in ((axs[0, 1], "upper_arm_so101_v1", 15.0), (axs[1, 1], "under_arm_so101_v1", 11.0)):
        target = min(ext_parts, key=lambda p: abs(p.extents.max() - (stock[n].extents.max() + 50)))
        _, T = chamfer_after_icp(stretched(S / f"{n}.stl", cut), target)
        al = stretched(S / f"{n}.stl", cut)
        pa = trimesh.transform_points(trimesh.sample.sample_surface(al, 8000, seed=0)[0], T)
        pt = trimesh.sample.sample_surface(target, 8000, seed=0)[0]
        ob = trimesh.bounds.oriented_bounds(target)[0]
        q_t = trimesh.transform_points(pt, ob); q_a = trimesh.transform_points(pa, ob)
        ax.scatter(q_a[:, 0], q_a[:, 1], s=0.3, c="tab:red", label="stretched stock (ICP-aligned)")
        ax.scatter(q_t[:, 0], q_t[:, 1], s=0.3, c="tab:green", label=f"variant-repo STL ({target.extents.max():.1f} mm)")
        ax.set_aspect("equal"); ax.legend(markerscale=20, fontsize=8)
        ax.set_title(f"overlay, Chamfer {chk[n]['chamfer_stretched_mm']} mm (unstretched stock: {chk[n]['chamfer_unstretched_mm']} mm)", fontsize=9)
    fig.suptitle("Extended links: variant STL vs stock STL (+50 mm each)")
    fig.tight_layout(); fig.savefig(out / "fig_links_stock_vs_extended.png", dpi=110); plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(13, 8))
    for ax, parts, (ia, ib), pts, title in (
            (axs[0], ext, (0, 1), dict(lift=lift[:2], elbow=elbow[:2], wrist=wrist[:2]), "Extended (assembly STL, view along z)"),
            (axs[1], six, (1, 2), dict(lift=lift6[1:], elbow=elbow6, wrist=wrist6[1:]), "6-DoF elbow roll (assembly STL, view along x)")):
        P = np.vstack([trimesh.sample.sample_surface(p, max(200, len(p.faces) // 40), seed=0)[0] for p in parts])
        ax.scatter(P[:, ia], P[:, ib], s=0.15, c="0.6")
        L, E_, W = pts["lift"], pts["elbow"], pts["wrist"]
        ax.plot(*zip(L, E_, W), "r-o", lw=2)
        for nm, pt in pts.items():
            ax.annotate(nm, pt, color="r", fontsize=9, xytext=(6, 6), textcoords="offset points")
        ax.set_aspect("equal"); ax.set_title(f"{title}\nshoulder-elbow {np.hypot(*(L - E_)):.0f} mm, elbow-wrist {np.hypot(*(E_ - W)):.0f} mm (stock 116 / 135)", fontsize=9)
        ax.grid(True, lw=0.3)
    fig.tight_layout(); fig.savefig(out / "fig_joint_spans.png", dpi=110); plt.close(fig)


if __name__ == "__main__":
    main()
