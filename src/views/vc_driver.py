# ruff: noqa: SIM115, B905
"""ViewCrafter driver for the chess phase-1 sample views. Runs INSIDE the ViewCrafter repo directory with the py3.9 / torch 1.13.1 /
pytorch3d environment the Colab notebook sets up:   python vc_driver.py --inputs DIR --out DIR --model 25_512 --n_photos 6

For every input photo (16:9, JSON with FEN, a1/h1/h8/a8 corners and estimated elevation) it runs DUSt3R once and then one
ViewCrafter clip (25 frames) per target camera. Every frame is saved with the camera ViewCrafter used and the board labels:
  1. fit the board plane to the DUSt3R points inside the labelled quad (RANSAC; pieces are outliers),
  2. intersect the 4 corner rays of the reference camera with that plane -> 3D corners; bilinear 81 grid points on the plane,
  3. project them through every frame's camera (PyTorch3D convention X_cam = X R + T, pixel = c +- f X/Z; the two axis signs
     are calibrated on frame 0, which is the reference camera, so convention errors show up as a large `selfcheck_px`).
The generated frames are only as good as ViewCrafter's adherence to the requested cameras: labels from this projection must still
be checked against detected corners (done locally afterwards)."""

import argparse
import datetime
import glob
import json
import os
import sys
import time

import numpy as np

TARGETS = [  # (an input JSON may carry a "targets" list of these names or of {"name","d_theta","d_phi","d_r"} dicts) name -> (d_theta [deg, negative = camera moves up, i.e. higher elevation], d_phi [deg, positive = camera moves right])
    ("elev_p20", (-20.0, 0.0)),
    ("elev_to80", None),  # theta = -(80 - e) clipped to [-45, 0]
    ("elev_m15", (15.0, 0.0)),
    ("az_p45", (0.0, 45.0)),
    ("az_m45", (0.0, -45.0)),
    ("az_p90", (0.0, 90.0)),
    ("az_m90", (0.0, -90.0)),
]


# ----------------------------------------------------------------------------- pure numpy helpers (unit-tested locally)
def fit_plane_ransac(P, iters=800, thr_frac=0.01, seed=0):
    """P (n,3). Returns (normal, d, inlier_mask) with normal . x = d. thr = thr_frac * median |P - median(P)|."""
    rng = np.random.default_rng(seed)
    P = np.asarray(P, float)
    scale = np.median(np.linalg.norm(P - np.median(P, 0), axis=1)) + 1e-9
    thr = thr_frac * scale * 10
    best, bm = -1, None
    for _ in range(iters):
        i = rng.choice(len(P), 3, replace=False)
        n = np.cross(P[i[1]] - P[i[0]], P[i[2]] - P[i[0]])
        if np.linalg.norm(n) < 1e-12:
            continue
        n = n / np.linalg.norm(n)
        m = np.abs((P - P[i[0]]) @ n) < thr
        if m.sum() > best:
            best, bm = m.sum(), m
    Q = P[bm]
    c = Q.mean(0)
    n = np.linalg.svd(Q - c)[2][-1]
    return n, float(n @ c), np.abs(P @ n - n @ c) < thr


def corners_on_plane(pcd, corners_px, cam_centre, quad_mask_px, scale=0.5):
    """pcd (H,W,3) points in the clip's world frame; corners_px (4,2) a1,h1,h8,a8 in the 1024x576 input px; cam_centre (3,)
    reference camera centre; returns (corners3d (4,3), plane (n,d), n_inliers)."""
    H, W = pcd.shape[:2]
    inside = quad_mask_px(W, H)
    P = pcd[inside].reshape(-1, 3)
    n, d, inl = fit_plane_ransac(P[:: max(1, len(P) // 20000)])
    out = []
    for (x, y) in np.asarray(corners_px, float) * scale:
        xi, yi = int(np.clip(round(x), 0, W - 1)), int(np.clip(round(y), 0, H - 1))
        ray = pcd[yi, xi] - cam_centre
        ray = ray / (np.linalg.norm(ray) + 1e-12)
        t = (d - n @ cam_centre) / (n @ ray)
        out.append(cam_centre + t * ray)
    return np.array(out), (n, d), int(inl.sum())


def lattice_from_corners3d(c3):
    """81 3D grid points (index j*9+i, i = file line, j = rank line) bilinear on the plane quad a1,h1,h8,a8."""
    a1, h1, h8, a8 = c3
    pts = []
    for j in range(9):
        for i in range(9):
            u, v = i / 8.0, j / 8.0
            pts.append((1 - v) * ((1 - u) * a1 + u * h1) + v * ((1 - u) * a8 + u * h8))
    return np.array(pts)


def project(Xw, R, T, f, c, sx, sy):
    """PyTorch3D row convention X_cam = X R + T; pixel = c + (sx*fx*Xc/Zc, sy*fy*Yc/Zc). Returns (n,2), z."""
    Xc = Xw @ R + T
    z = Xc[:, 2]
    return np.stack([c[0] + sx * f[0] * Xc[:, 0] / z, c[1] + sy * f[1] * Xc[:, 1] / z], 1), z


def calibrate_signs(c3, R0, T0, f, c, ref_px):
    """Pick (sx, sy) in {+-1}^2 so that frame 0 (the reference camera) projects the 3D corners onto the labelled pixels."""
    best = None
    for sx in (1, -1):
        for sy in (1, -1):
            uv, z = project(c3, R0, T0, f, c, sx, sy)
            e = np.linalg.norm(uv - ref_px, axis=1).max() if (z > 0).all() else 1e9
            if best is None or e < best[0]:
                best = (e, sx, sy)
    return best  # (max px error, sx, sy)


def selftest():
    """Synthetic check of plane fit, ray intersection, lattice and sign calibration (no torch needed)."""
    rng = np.random.default_rng(1)
    # a plane z = 0.2 x + 0.1 y + 5 seen by a camera at origin, with some 'pieces' above it
    H, W = 60, 100
    f, cx, cy = 80.0, 50.0, 30.0
    ys, xs = np.mgrid[0:H, 0:W]
    ray = np.stack([(xs - cx) / f, (ys - cy) / f, np.ones_like(xs, float)], -1)
    n0 = np.array([0.2, 0.1, -1.0])
    n0 /= np.linalg.norm(n0)
    zpl = (-5.0 / np.sqrt(1 + 0.05)) / (ray @ n0)  # plane n0.x = d0 with d0 = -5/sqrt(1.05)
    d0 = -5.0 / np.sqrt(1.05)
    z = d0 / (ray @ n0)
    pcd = ray * z[..., None]
    pcd[20:30, 40:60] *= 0.8  # pieces in front
    quad = np.array([[20, 20], [80, 20], [80, 50], [20, 50]], float) * 2  # in 'input px' (scale 0.5)
    from functools import partial  # noqa: F401

    def qm(W_, H_):
        m = np.zeros((H_, W_), np.uint8)
        import cv2

        cv2.fillPoly(m, [np.round(quad * 0.5).astype(np.int32)], 1)
        return m.astype(bool)

    c3, (n, d), ninl = corners_on_plane(pcd, quad, np.zeros(3), qm)
    gt = np.array([ray[int(y), int(x)] * (d0 / (ray[int(y), int(x)] @ n0)) for x, y in quad * 0.5])
    assert np.abs(c3 - gt).max() < 0.05 * np.abs(gt).max(), (c3, gt)
    L = lattice_from_corners3d(c3)
    assert L.shape == (81, 3) and np.allclose(L[0], c3[0]) and np.allclose(L[8], c3[1]) and np.allclose(L[80], c3[2]) and np.allclose(L[72], c3[3])
    R0, T0 = np.eye(3), np.zeros(3)
    ref = np.array([[cx + 1 * f * p[0] / p[2], cy - 1 * f * p[1] / p[2]] for p in c3])  # simulate sx=+1, sy=-1
    e, sx, sy = calibrate_signs(c3, R0, T0, (f, f), (cx, cy), ref)
    assert (sx, sy) == (1, -1) and e < 1e-6, (e, sx, sy)
    print("selftest ok: plane inliers", ninl, "corner err", float(np.abs(c3 - gt).max()))


# ----------------------------------------------------------------------------- main (needs the ViewCrafter env)
def now():
    return datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def log(path, msg):
    with open(path, "a") as f:
        f.write(f"{now()} {msg}\n")
    print(msg, flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--inputs", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--model", default="25_512", choices=["25_512", "25"])
    ap.add_argument("--n_photos", type=int, default=6)
    ap.add_argument("--ckpt", default="./checkpoints/model.ckpt")
    ap.add_argument("--seed", type=int, default=123)
    ap.add_argument("--ddim_steps", type=int, default=50)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    import cv2
    import torch

    sys.path.insert(0, ".")
    import viewcrafter as vcmod
    from configs.infer_config import get_parser

    prog = os.path.join(a.out, "progress.txt")
    os.makedirs(a.out, exist_ok=True)
    big = a.model == "25"
    H_OUT, W_OUT = (576, 1024) if big else (320, 512)
    CAP = {}
    _g = vcmod.generate_traj_txt

    def gtt(c2ws, H, W, fs, c, *args, **kw):
        kw["viz_traj"] = False  # skip the trajectory-visualisation video
        cams, n = _g(c2ws, H, W, fs, c, *args, **kw)
        CAP.update(c2w=c2ws.detach().cpu().numpy(), H=H, W=W, fs=fs.detach().cpu().numpy(), c=c.detach().cpu().numpy(), cams=cams)
        return cams, n

    vcmod.generate_traj_txt = gtt
    # videos are not needed (frames are saved below) and torchvision/av write_video breaks on some installs: no-op them
    vcmod.save_video = lambda *args, **kw: None
    _rr = vcmod.ViewCrafter.run_render

    def rr(self, pcd, imgs, masks, H, W, camera_traj, num_views, nbv=False):
        CAP["pcd"] = pcd[0].detach().cpu().numpy()
        return _rr(self, pcd, imgs, masks, H, W, camera_traj, num_views, nbv)

    vcmod.ViewCrafter.run_render = rr

    order = {"lao_elev": 0, "lao_az": 1, "full": 2}
    metas = sorted(glob.glob(os.path.join(a.inputs, "*.json")), key=lambda m: (order.get(json.load(open(m)).get("group"), 9), m))[: a.n_photos]
    pvd = None  # models are loaded ONCE (the DUSt3R + diffusion load costs ~60 s); per photo only the images and DUSt3R are redone
    log(prog, f"START model={a.model} photos={len(metas)} out={a.out} torch={torch.__version__}")
    for mp in metas:
        meta = json.load(open(mp))
        iid = meta["id"]
        img_path = os.path.join(a.inputs, meta["image"])
        names = [(t if isinstance(t, str) else t["name"]) for t in (meta.get("targets") or [n for n, _ in TARGETS])]
        if all(os.path.exists(os.path.join(a.out, f"p{iid}", n, "labels.json")) for n in names):
            log(prog, f"photo {iid}: all clips exist, skipped")
            continue
        try:
            argv = ["--image_dir", img_path, "--out_dir", a.out, "--mode", "single_view_txt", "--traj_txt", "traj.txt", "--elevation", str(meta["elev"]),
                    "--seed", str(a.seed), "--ckpt_path", a.ckpt, "--config", "configs/inference_pvd_1024.yaml" if big else "configs/inference_pvd_512.yaml",
                    "--ddim_steps", str(a.ddim_steps), "--video_length", "25", "--device", "cuda:0", "--height", str(H_OUT), "--width", str(W_OUT),
                    "--model_path", "./checkpoints/DUSt3R_ViTLarge_BaseDecoder_512_dpt.pth", "--exp_name", f"p{iid}"]
            opts = get_parser().parse_args(argv)
            opts.save_dir = os.path.join(a.out, f"p{iid}")
            os.makedirs(opts.save_dir, exist_ok=True)
            t0 = time.time()
            if pvd is None:
                pvd = vcmod.ViewCrafter(opts)
            else:
                pvd.opts = opts
                pvd.images, pvd.img_ori = pvd.load_initial_images(image_dir=img_path)
                pvd.run_dust3r(input_images=pvd.images)
            log(prog, f"photo {iid}: setup (DUSt3R) done in {time.time() - t0:.0f}s")
        except Exception as e:  # noqa: BLE001
            import traceback

            log(prog, f"photo {iid}: SETUP FAILED {e!r}\n{traceback.format_exc()}")
            continue
        quad = np.array(meta["corners_a1_h1_h8_a8"], float)

        def quad_mask(W_, H_, quad=quad):
            m = np.zeros((H_, W_), np.uint8)
            cc = quad.mean(0)
            q = (cc + (quad - cc) * 0.85) * (W_ / 1024.0)  # shrunk quad: avoid the board edge and fringe pieces
            cv2.fillPoly(m, [np.round(q).astype(np.int32)], 1)
            return m.astype(bool)

        table = dict(TARGETS)
        todo = []
        for t in meta.get("targets") or [n for n, _ in TARGETS]:
            if isinstance(t, dict):
                todo.append((t["name"], (float(t["d_theta"]), float(t["d_phi"])), float(t.get("d_r", 0.0))))
            else:
                todo.append((t, table[t], 0.0))
        for name, tgt, d_r in todo:
            t0 = time.time()
            if os.path.exists(os.path.join(a.out, f"p{iid}", name, "labels.json")):
                log(prog, f"clip photo={iid} traj={name} SKIPPED (labels.json exists)")
                continue
            try:
                dth, dph = tgt if tgt else (-float(np.clip(80.0 - meta["elev"], 0, 45)), 0.0)
                with open("traj.txt", "w") as f:
                    f.write(f"0 {dph}\n0 {dth}\n0 {d_r}\n")
                opts.save_dir = os.path.join(a.out, f"p{iid}", name)
                os.makedirs(opts.save_dir, exist_ok=True)
                CAP.clear()
                res = pvd.nvs_single_view()  # (25,H,W,3) in [-1,1]
                frames = ((res.float().cpu().numpy() + 1) / 2 * 255).clip(0, 255).astype(np.uint8)
                cams = CAP["cams"]
                R, T = cams.R.detach().cpu().numpy(), cams.T.detach().cpu().numpy()
                f = np.array(CAP["fs"]).reshape(-1)[:2]
                f = np.array([f[0], f[-1]])
                c = np.array(CAP["c"]).reshape(-1)[:2]
                Hr, Wr = CAP["H"], CAP["W"]
                cam_centre = CAP["c2w"][0][:3, 3]
                c3, (n, d), ninl = corners_on_plane(CAP["pcd"], quad, cam_centre, quad_mask)
                lat = lattice_from_corners3d(c3)
                ref_px = quad * (Wr / 1024.0)
                e0, sx, sy = calibrate_signs(c3, R[0], T[0], f, c, ref_px)
                sxo, syo = frames.shape[2] / Wr, frames.shape[1] / Hr
                out = {"id": iid, "target": name, "d_theta": dth, "d_phi": dph, "fen": meta["fen"], "model": a.model, "seed": a.seed,
                       "render_size_hw": [Hr, Wr], "frame_size_hw": [int(frames.shape[1]), int(frames.shape[2])], "f": f.tolist(), "c": c.tolist(),
                       "signs": [sx, sy], "selfcheck_px_render": float(e0), "plane": {"n": n.tolist(), "d": d, "inliers": ninl}, "corners3d": c3.tolist(),
                       "input_elev": meta["elev"], "input_az": meta["az"], "frames": []}
                for k in range(len(frames)):
                    uv, z = project(lat, R[k], T[k], f, c, sx, sy)
                    uv = uv * [sxo, syo]
                    grid = uv.reshape(9, 9, 2)
                    cv2.imwrite(os.path.join(opts.save_dir, f"frame_{k:02d}.png"), cv2.cvtColor(frames[k], cv2.COLOR_RGB2BGR))
                    out["frames"].append({"k": k, "grid": grid.tolist(), "corners_a1_h1_h8_a8": [grid[0, 0].tolist(), grid[0, 8].tolist(), grid[8, 8].tolist(), grid[8, 0].tolist()],
                                          "in_front": bool((z > 0).all()), "R": R[k].tolist(), "T": T[k].tolist()})
                json.dump(out, open(os.path.join(opts.save_dir, "labels.json"), "w"))
                log(prog, f"clip photo={iid} traj={name} theta={dth:.0f} phi={dph:.0f} sec={time.time() - t0:.0f} peakVRAM_GB={torch.cuda.max_memory_allocated() / 2**30:.1f} selfcheck_px={e0:.2f} signs={sx},{sy} plane_inliers={ninl}")
            except Exception as e:  # noqa: BLE001
                import traceback

                log(prog, f"clip photo={iid} traj={name} FAILED {e!r}\n{traceback.format_exc()}")
            torch.cuda.empty_cache()
        torch.cuda.empty_cache()
    log(prog, "DONE")


if __name__ == "__main__":
    main()
