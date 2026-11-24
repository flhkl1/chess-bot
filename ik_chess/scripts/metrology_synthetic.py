"""Closed-loop test of the silhouette fit without MuJoCo: the ground-truth lathe silhouettes of a library set are rasterised (binary, like a
segmentation mask) in two synthetic cameras of a given resolution and fed to the pipeline with perfect colour classification.
Isolates the geometric accuracy limit of the fit: resolution, mask edge noise, calibration error.
python metrology_synthetic.py OUT.json SET [--width 1280] [--edge-noise 0.0] [--cal rot_deg,trans_mm] [--seed 0] [--outer 3]"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src" / "robot"))
from board_geometry import Camera, fit_board                      # noqa: E402
from ik_chess import piece_sets as PS                              # noqa: E402
from scene_metrology import estimate as E, pieces as PC            # noqa: E402
from scene_metrology.lathe import FastCam, draw_head, draw_piece   # noqa: E402

HEAD_GT = (0.32, 0.11, 0.42, 0.88)      # synthetic knight head: length, half-width, z0, z1 as fractions of the knight height


LAST = {}


def lookat(eye, look, f, W, H, name):
    eye, look = np.array(eye, float), np.array(look, float)
    z = look - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.stack([x, y, z], 1), eye
    return Camera(name, [[f, 0, W / 2 - .5], [0, f, H / 2 - .5], [0, 0, 1]], np.zeros(5), T)


def perturb(cam, rng, rot, trans):
    ax = rng.normal(size=3); ax /= np.linalg.norm(ax)
    th = np.deg2rad(rot) * rng.uniform(0.5, 1)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    dR = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
    d = rng.normal(size=3); d = d / np.linalg.norm(d) * trans * rng.uniform(0.5, 1)
    T = cam.T_rc.copy(); T[:3, :3] = T[:3, :3] @ dR; T[:3, 3] += d
    return Camera(cam.name, cam.K, cam.dist, T)


def gt_r(g, z):
    zz = np.concatenate([[0], (np.arange(len(g["slice_radii_m"])) + .5) * g["dz_m"] * 1000, [g["height_m"] * 1000]])
    rr = np.concatenate([[g["slice_radii_m"][0] * 1000], np.array(g["slice_radii_m"]) * 1000, [g["slice_radii_m"][-1] * 1000]])
    return np.interp(z, zz, rr)


def run(name, width=1280, edge_noise=0.0, cal=(0.0, 0.0), seed=0, outer=3, border=25.0, thick=20.0):
    W = width
    H = W * 9 // 16
    rng = np.random.default_rng(seed)
    c = np.array([0, 262, thick])
    f = 0.5 * H / np.tan(np.deg2rad(45.5) / 2)
    cams = {"overhead": lookat(c + [100, -300, 330], c - [0, 0, thick], f, W, H, "overhead"), "diag": lookat(c + [350, -100, 170], c - [0, 0, thick], f, W, H, "diag")}
    s = PS.set_square(name) * 1000
    gt = PS.ground_truth(name)
    a1 = c + np.array([4 * s, 4 * s, 0])
    corners = {"a1": a1, "h1": a1 + [-8 * s, 0, 0], "h8": a1 + [-8 * s, -8 * s, 0], "a8": a1 + [0, -8 * s, 0]}
    px = {v: cams[v].project(np.array([corners[k] for k in ("a1", "h1", "h8", "a8")]), distort=False) + rng.normal(0, 0.4, (4, 2)) for v in cams}
    est = {v: perturb(cams[v], rng, *cal) if cal[0] or cal[1] else cams[v] for v in cams}
    bm_true = fit_board([(cams[v], px[v]) for v in cams], z_prior_mm=thick)
    pcs = E.start_pieces(bm_true)
    masks, truth = {}, {}
    for p in pcs:
        ctr = p.c0[:2] + rng.uniform(-3, 3, 2)
        g = gt["pieces"][p.letter]
        r = np.array(g["slice_radii_m"]) * 1000
        h = g["height_m"] * 1000
        zs = np.concatenate([[0], (np.arange(len(r)) + .5) * g["dz_m"] * 1000, [h]])
        rs = np.concatenate([[r[0]], r, [r[-1]]])
        phi = rng.uniform(0, 2 * np.pi)
        truth[p.square] = phi
        for v in cams:
            cv = np.zeros((H, W), np.uint8)
            draw_piece(cv, FastCam(cams[v], (W, H)), ctr[0], ctr[1], bm_true.top_surface_z_mm, zs, rs)
            if p.letter == "N":
                draw_head(cv, FastCam(cams[v], (W, H)), ctr[0], ctr[1], bm_true.top_surface_z_mm, phi, HEAD_GT[0] * h, HEAD_GT[1] * h, HEAD_GT[2] * h, HEAD_GT[3] * h)
            m = cv > 127
            if edge_noise > 0:                                   # random 1-pixel boundary flips: segmentation edge noise
                edge = m ^ cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
                flip = edge & (rng.random(m.shape) < edge_noise)
                m = m ^ flip
            masks[(v, p.square)] = m
    imgs = {v: np.zeros((H, W, 3), np.uint8) for v in cams}
    t0 = time.time()
    info = E.estimate_scene(imgs, est, px, (W, H), oracle_masks=masks, z_prior=thick, outer=outer)
    out = dict(set=name, width=W, edge_noise=edge_noise, cal=cal, time_s=time.time() - t0, types={})
    for t in PC.LETTERS:
        g = gt["pieces"][t]
        h, r = info["params"][t]
        zs, rs = PC.profile_zr(h, r)
        zz = np.arange(0, min(h, g["height_m"] * 1000), 2.0)
        e = np.interp(zz, zs, rs) - gt_r(g, zz)
        up = zz >= 0.62 * g["height_m"] * 1000
        out["types"][t] = dict(h_err=h - g["height_m"] * 1000, r_rms=float(np.sqrt(np.mean(e ** 2))), r_mean=float(e.mean()), r_max=float(np.abs(e).max()),
                               crown_err=float(rs[zs >= 0.62 * h].max() - gt_r(g, zz[up]).max()) if up.any() else None)
    LAST["info"] = info
    fit = info["fit"]
    gh = gt["pieces"]["N"]["height_m"] * 1000
    dphi = [((np.degrees(fit.phi[i] - truth[fit.pieces[i].square]) + 180) % 360) - 180 for i in fit.types["N"]]
    out["knight_head"] = dict(length_err=fit.head[0] - HEAD_GT[0] * gh, half_width_err=fit.head[1] - HEAD_GT[1] * gh, z0_err=fit.head[2] - HEAD_GT[2] * gh,
                              z1_err=min(fit.head[3], info["params"]["N"][0]) - HEAD_GT[3] * gh, heading_err_deg=dphi)
    return out


if __name__ == "__main__":
    a = sys.argv[1:]
    g = lambda k, d: type(d)(a[a.index(k) + 1]) if k in a else d
    cal = tuple(float(x) for x in a[a.index("--cal") + 1].split(",")) if "--cal" in a else (0.0, 0.0)
    res = run(a[1], g("--width", 1280), g("--edge-noise", 0.0), cal, g("--seed", 0), g("--outer", 3))
    json.dump(res, open(a[0], "w"), indent=1)
    print(json.dumps({t: (round(v["h_err"], 2), round(v["r_rms"], 2)) for t, v in res["types"].items()}), flush=True)
