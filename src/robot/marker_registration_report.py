"""Tables and one figure from marker_registration_sim.py rows.  python marker_registration_report.py DIR [DIR ...] --out OUT
Error = far-corner error (mean of h8, a8, mm, 3-D) and |yaw| (deg); 'fail' = a needed camera saw < 4 tile points (no pose)."""
import argparse
import glob
import json
import os

import numpy as np


def load(dirs):
    rows = []
    for d in dirs:
        for f in glob.glob(os.path.join(d, "rows_*.json")):
            rows += json.load(open(f))
    return rows


def stat(rs):
    ok = [r for r in rs if not r.get("failed")]
    if not ok:
        return None
    far = np.array([r["far"] for r in ok])
    yaw = np.array([r["yaw"] for r in ok])
    return dict(n=len(rs), fail=1 - len(ok) / len(rs), far_med=float(np.median(far)), far_p90=float(np.percentile(far, 90)),
                yaw_med=float(np.median(yaw)), yaw_p90=float(np.percentile(yaw, 90)), z_med=float(np.median([r["z"] for r in ok])))


def fmt(name, s):
    if s is None:
        return f"| {name} | - | all fail | | | | |"
    return f"| {name} | {s['n']} | {100 * s['fail']:.0f}% | {s['far_med']:.1f} / {s['far_p90']:.1f} | {s['yaw_med']:.2f} / {s['yaw_p90']:.2f} | {s['z_med']:.1f} |"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    R = load(a.dirs)
    L = []
    hdr = "| config | trials | fail | far corner mm med / p90 | yaw deg med / p90 | z mm med |\n|---|---|---|---|---|---|"
    for views in ("two_view", "overhead_only", "diagonal_only"):
        L += [f"\n### {views}", hdr]
        for m in sorted({r["method"] for r in R if r["method"].startswith("fixed")}):
            L.append(fmt(m, stat([r for r in R if r["method"] == m and r["views"] == views])))
        for kind in ("aruco", "charuco"):
            for T in (80, 140, 200):
                for lay in ("2_mid", "3_triangle", "4_corners", "4_far+base", "6_sides", "8_all"):
                    rs = [r for r in R if r["method"] == "tiles" and r["views"] == views and r["kind"] == kind and r["T"] == T and r["layout"] == lay]
                    if rs:
                        L.append(fmt(f"tiles {kind} T={T} {lay}", stat(rs)))
    # camera distance: two_view, best layouts
    L += ["\n### camera distance (two_view, tiles aruco T=140 layout 6_sides; distance = mean camera-to-zone distance)", hdr]
    rs = [r for r in R if r["method"] == "tiles" and r["views"] == "two_view" and r["kind"] == "aruco" and r["T"] == 140 and r["layout"] == "6_sides"]
    d = np.array([np.mean(r["cam_dist"]) for r in rs])
    for lo, hi in ((0, 700), (700, 900), (900, 1200), (1200, 5000)):
        L.append(fmt(f"{lo}-{hi} mm", stat([r for r, x in zip(rs, d) if lo <= x < hi])))
    open(a.out, "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
