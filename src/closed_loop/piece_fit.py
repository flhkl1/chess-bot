"""Where a standing piece is, from PiecePose's base and top keypoints in several wrist frames whose camera poses are known (measured
from the board). The piece's axis is vertical: base (x, y, 0), top (x, y, h). Unknowns x, y, h; each frame gives the base and the top
pixel. Least squares on the reprojection error (pixels), the base weighted lower (from the wrist camera the base centre is hidden
under the piece and the model has to guess it; the top is in plain view), soft-L1 loss.

  fit(obs, K, w_base=0.5, h0=None) -> (xy, h, rms_px);  obs: list of (T_B_cam 4x4, base_px (2), top_px (2))

`python piece_fit.py RUN_DIR` compares, on a sim_pick.py run's logged reads (rotated model, measured camera poses):
  base     the base ray on the board plane, median over frames (what the controller did)
  top_h    the top ray on the plane at the true height (the height known from the piece type)
  fit      the vertical-axis fit over all of an episode's piece frames, height free
  fit_h    the same with the height known
"""
import json
import os
import sys

import numpy as np
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from perceive import project, ray_plane  # noqa: E402

FRAC = {"P": 0.6, "N": 0.45, "B": 0.55, "R": 0.6, "Q": 0.6, "K": 0.75}


def fit(obs, K, w_base=0.5, h0=0.04, h_known=None, w_top=1.0):
    def res(p):
        x, y = p[0], p[1]
        h = h_known if h_known is not None else p[2]
        r = []
        for T, b, t in obs:
            uv, _ = project(T, K, np.array([[x, y, 0.0], [x, y, h]]))
            r += list(w_base * (uv[0] - b)) + list(w_top * (uv[1] - t))
        return np.array(r)

    T0, b0, _ = obs[0]
    xy0, _ = ray_plane(T0, K, np.asarray(b0)[None])     # start from the base ray (within a few mm either way)
    p0 = np.r_[xy0[0], h0] if h_known is None else xy0[0]
    s = least_squares(res, p0, loss="soft_l1", f_scale=3.0)
    h = h_known if h_known is not None else s.x[2]
    f = s.fun.reshape(-1, 4)
    used = np.concatenate([c / w for c, w in ((f[:, :2], w_base), (f[:, 2:], w_top)) if w > 0], axis=1)
    return s.x[:2], h, float(np.sqrt(np.mean(used ** 2)))


def fuse(obs, K, h, letter, rms_max=4.0, rule="free"):
    """The controller's piece position from all reads so far (soft-L1 least squares over frames, the type's height known).
    TOP keypoint only, put down the axis by the known height: from the wrist camera the base centre is hidden under the piece
    and the model guesses it (single-frame error median 1.0-1.4 mm vs 0.5 for the top, sim v4/v5), and a joint fit lets the
    biased base pull the result (king ep0: 2.1 mm). BASE only for a knight (its 'top of the axis' label is a point in the air
    that the model puts on the head: 2-12 mm) or when the tops disagree (rms over rms_max px). -> xy, rms_px, which.
    2026-12-05, chosen on the seed-2 validation (bench_report.py, the frames the controller reads, non-knights, worst tier p90):
    rule "free" = base + top with the height FREE (fit, base weight 0.5) 1.61 mm, beats base alone 1.97 and the top-only rule
    ("top", the dev choice above, from ~16 frames) 2.22; with the close frames too: free 1.82, base 2.44, top 2.38."""
    if letter.upper() != "N":
        if rule == "free":
            xy, _, rms = fit(obs, K)
            if rms <= rms_max:
                return xy, rms, "free"
        else:
            xy, _, rms = fit(obs, K, h_known=h, w_base=0.0)
            if rms <= rms_max:
                return xy, rms, "top"
    xy, _, rms = fit(obs, K, h_known=h, w_top=0.0)
    return xy, rms, "base"


def top_on_plane(T, K, top_px, h):
    d = T[:3, :3] @ (np.linalg.inv(K) @ np.r_[top_px, 1.0])
    C = T[:3, 3]
    lam = (h - C[2]) / d[2]
    return (C + lam * d)[:2]


def main():
    run = sys.argv[1]
    a = json.load(open(os.path.join(run, "args.json")))
    K = np.array(json.load(open(os.path.join(os.path.expanduser("~/chess180"), a["intrinsics"])))["K"], float)
    K[0, 1] = 0.0
    K[1, 1] = K[0, 0]
    errs = {k: [] for k in ("base", "top_h", "fit", "fit_h", "fuse")}
    seen = set()
    for l in open(os.path.join(run, "episodes.jsonl")):
        r = json.loads(l)
        if r["cond"] != "loop" or r["episode"] in seen:
            continue
        seen.add(r["episode"])
        obs, truth = [], []
        for x in r["log"]:
            if "piece_px_rot" not in x:
                continue
            T = np.array(x["T_cam_meas"])
            b, t = np.array(x["piece_px_rot"][:2]), np.array(x["piece_px_rot"][2:])
            meas, _ = ray_plane(T, K, b[None])
            truth.append(meas[0] - np.array(x["piece_err_mm_rot"]) / 1000)
            obs.append((T, b, t))
        if not obs:
            continue
        xy_t = truth[0]
        h_t = r["z_g_mm"] / 1000 / FRAC[r["letter"].upper()]
        base = np.median([ray_plane(T, K, b[None])[0][0] for T, b, _ in obs], axis=0)
        top = np.median([top_on_plane(T, K, t, h_t) for T, _, t in obs], axis=0)
        f, h, rms = fit(obs, K)
        fh, _, _ = fit(obs, K, h_known=h_t)
        fz, _, _ = fuse(obs, K, h_t, r["letter"])
        row = {"base": base, "top_h": top, "fit": f, "fit_h": fh, "fuse": fz}
        print(f"ep {r['episode']:2d} {r['letter']} frames {len(obs)}  " + "  ".join(f"{k} {np.linalg.norm(v - xy_t) * 1000:4.1f}" for k, v in row.items())
              + f"  (fit h {h * 1000:.0f} vs {h_t * 1000:.0f} mm, rms {rms:.1f} px)")
        for k, v in row.items():
            errs[k].append(np.linalg.norm(v - xy_t) * 1000)
    print("median / p90 mm:  " + "  ".join(f"{k} {np.median(v):.2f} / {np.percentile(v, 90):.2f}" for k, v in errs.items() if v))


if __name__ == "__main__":
    main()
