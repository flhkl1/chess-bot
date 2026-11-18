"""MuJoCo render of both cameras over a board with pieces (CPU osmesa), corner detection from the render, board_geometry fit.
MUJOCO_GL=osmesa python board_geometry_render.py --n 40 --out results/board_geometry"""
import argparse, json, os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path
import cv2, mujoco, numpy as np
from board_geometry import corners_from_params, fit_board, Camera
from board_geometry_sim import random_board, perturb_extrinsics
from run_geometry_mc import rig, THICK

W, H = 1280, 720
HEIGHTS = {"p": .85, "r": 1.0, "n": 1.2, "b": 1.35, "q": 1.55, "k": 1.7}
RADII = {"p": .26, "r": .30, "n": .30, "b": .30, "q": .33, "k": .33}


def build_xml(p, rng, border=12.0, n_pieces=24):
    c, yaw, S = p[:3], p[3], p[6]
    sq = S / 8
    mm = 1e-3
    g = []
    h = THICK
    g.append(f'<geom name="table" type="plane" size="2 2 .1" rgba=".2 .5 .25 1"/>')
    g.append(f'<body pos="{c[0]*mm} {c[1]*mm} {(c[2]-h/2)*mm}" euler="0 0 {np.degrees(yaw)}">')
    g.append(f'<geom name="slab" type="box" size="{(S/2+border)*mm} {(S/2+border)*mm} {h/2*mm}" rgba=".25 .13 .08 1"/>')
    for f in range(8):
        for r in range(8):
            x, y = (f + .5) * sq - S / 2, (r + .5) * sq - S / 2
            col = ".93 .85 .65 1" if (f + r) % 2 == 1 else ".5 .32 .18 1"
            g.append(f'<geom name="sq_{f}{r}" type="box" pos="{x*mm} {y*mm} {(h/2+.05)*mm}" size="{sq/2*mm} {sq/2*mm} {.05*mm}" rgba="{col}"/>')
    sqs = rng.permutation(64)[:n_pieces]
    for i, s in enumerate(sqs):
        f, r = s // 8, s % 8
        t = "pnbrqk"[rng.integers(0, 6)]
        white = rng.random() < .5
        col = ".95 .95 1 1" if white else ".07 .07 .1 1"
        x, y = (f + .5) * sq - S / 2, (r + .5) * sq - S / 2
        ph = HEIGHTS[t] * sq
        rad = RADII[t] * sq
        g.append(f'<geom type="cylinder" pos="{x*mm} {y*mm} {(h/2+ph/2)*mm}" size="{rad*mm} {ph/2*mm}" rgba="{col}"/>')
        g.append(f'<geom type="sphere" pos="{x*mm} {y*mm} {(h/2+ph)*mm}" size="{rad*0.85*mm}" rgba="{col}"/>')
    g.append("</body>")
    return ('<mujoco><visual><global offwidth="1700" offheight="1000"/><headlight ambient=".5 .5 .5" diffuse=".6 .6 .6" specular="0 0 0"/></visual>'
            '<worldbody><light pos="0 0 2" dir="0 0 -1" diffuse=".3 .3 .3" specular="0 0 0"/>'
            + "".join(g) + '<camera name="cam"/></worldbody></mujoco>')


def render_view(model, data, cam, wide=0.6):
    """Render camera `cam` (with its distortion) -> (rgb, geom id image) at 1280x720."""
    f = cam.f * wide
    Wd, Hd = W, H
    fovy = 2 * np.degrees(np.arctan(Hd / 2 / f))
    model.cam_fovy[0] = fovy
    R_mj = cam.T_rc[:3, :3] @ np.diag([1, -1, -1])
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R_mj.ravel())
    model.cam_pos[0] = cam.center * 1e-3
    model.cam_quat[0] = q
    mujoco.mj_forward(model, data)
    r = mujoco.Renderer(model, Hd, Wd)
    r.update_scene(data, camera="cam")
    rgb = r.render().copy()
    r.enable_segmentation_rendering()
    r.update_scene(data, camera="cam")
    seg = r.render()[:, :, 0].astype(np.int32).copy()  # channel 0 = object id
    r.close()
    # source image has K' = f * I, centre (W/2, H/2); sample it at the distorted pixels of `cam`
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    xy = cv2.undistortPoints(np.c_[uu.ravel(), vv.ravel()].reshape(-1, 1, 2).astype(np.float64), cam.K, cam.dist).reshape(-1, 2)
    mx = (xy[:, 0] * f + Wd / 2).reshape(H, W).astype(np.float32)
    my = (xy[:, 1] * f + Hd / 2).reshape(H, W).astype(np.float32)
    rgb = cv2.remap(rgb, mx, my, cv2.INTER_LINEAR)
    seg = cv2.remap(seg.astype(np.float32), mx, my, cv2.INTER_NEAREST).astype(np.int32)
    return rgb, seg


def detect_corners(model, seg, truth_uv):
    """Playing-area mask = pixels of the 64 square geoms; corners = 4-vertex polygon of its convex hull, labelled by the
    nearest true corner (orientation is resolved upstream in the real pipeline). Pieces that hide edge squares shrink the
    hull: that is the realistic failure mode."""
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"sq_{f}{r}") for f in range(8) for r in range(8)]
    mask = np.isin(seg, ids).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        return None
    hull = cv2.convexHull(max(cs, key=cv2.contourArea))
    peri = cv2.arcLength(hull, True)
    quad = None
    for eps in np.linspace(0.005, 0.2, 80):
        ap = cv2.approxPolyDP(hull, eps * peri, True)
        if len(ap) == 4:
            quad = ap.reshape(4, 2).astype(float)
            break
    if quad is None:
        return None
    # refine each vertex: intersect the least-squares lines of the hull points near the two adjacent edges
    pts = hull.reshape(-1, 2).astype(float)
    lines = []
    for i in range(4):
        a, b = quad[i], quad[(i + 1) % 4]
        d = (b - a) / np.linalg.norm(b - a)
        nrm = np.array([-d[1], d[0]])
        s = (pts - a) @ d
        m = (np.abs((pts - a) @ nrm) < 3) & (s > 0.1 * np.linalg.norm(b - a)) & (s < 0.9 * np.linalg.norm(b - a))
        if m.sum() < 5:
            lines.append((a, d))
            continue
        P = pts[m]
        c0 = P.mean(0)
        u, sv, vt = np.linalg.svd(P - c0)
        lines.append((c0, vt[0]))
    out = []
    for i in range(4):
        (p1, d1), (p2, d2) = lines[i - 1], lines[i]
        A = np.array([d1, -d2]).T
        try:
            t = np.linalg.solve(A, p2 - p1)
            out.append(p1 + t[0] * d1)
        except np.linalg.LinAlgError:
            out.append(quad[i])
    out = np.array(out)
    lab = np.zeros((4, 2))
    for k in range(4):
        lab[k] = out[np.argmin(np.linalg.norm(out - truth_uv[k], axis=1))]
    return lab


def detect_lattice(model, model_empty, seg, seg_empty, cam, truth_uv, min_frac=0.97):
    """Emulates the lattice-refinement detector: use only squares that are (almost) fully visible, take their mask
    centroids, fit the board->image homography in undistorted coordinates and read the 4 outer corners from it."""
    src, dst = [], []
    for f in range(8):
        for r in range(8):
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"sq_{f}{r}")
            m0 = seg_empty == gid
            m = seg == gid
            if m0.sum() < 20 or m.sum() < min_frac * m0.sum():
                continue
            ys, xs = np.nonzero(m)
            c = np.array([xs.mean() + .5, ys.mean() + .5])
            src.append((f + .5, r + .5))
            dst.append(cam.normalized(c[None])[0])
    if len(src) < 6:
        return None
    Hm, inl = cv2.findHomography(np.array(src), np.array(dst), cv2.RANSAC, 0.002 / (cam.f / 1000))
    if Hm is None:
        return None
    cn = cv2.perspectiveTransform(np.array([[[0, 0], [8, 0], [8, 8], [0, 8]]], np.float64), Hm).reshape(-1, 2)
    X = np.c_[cn, np.ones(4)]
    return cv2.projectPoints(X, np.zeros(3), np.zeros(3), cam.K, cam.dist)[0].reshape(-1, 2)


def overlay(img, model_corners, cam, true_uv, det_uv, label):
    from board_geometry import BoardModel
    im = img.copy()
    C = np.array([model_corners[c] for c in ("a1", "h1", "h8", "a8")])
    o, e, n = C[0], C[1] - C[0], C[3] - C[0]
    for i in range(9):
        for a, b in ((o + n * i / 8, o + n * i / 8 + e), (o + e * i / 8, o + e * i / 8 + n)):
            pr = cam.project(np.array([a + 0 * a, b])).astype(int)
            pr = cam.project(np.linspace(a, b, 20)).astype(np.int32)
            cv2.polylines(im, [pr.reshape(-1, 1, 2)], False, (0, 255, 0), 1, cv2.LINE_AA)
    for t in true_uv:
        cv2.circle(im, tuple(np.int32(t)), 6, (255, 0, 0), 1)
    if det_uv is not None:
        for t in det_uv:
            cv2.drawMarker(im, tuple(np.int32(t)), (255, 255, 0), cv2.MARKER_CROSS, 12, 1)
    cv2.putText(im, label, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2)
    return im


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--out", default="results/board_geometry")
    ap.add_argument("--save", type=int, default=3)
    a = ap.parse_args()
    rng = np.random.default_rng(1)
    out = Path(a.out)
    (out / "renders").mkdir(parents=True, exist_ok=True)
    rows = []
    for sq in (30.9, 45.0, 50.0, 57.0):
        ov, dg = rig(sq)
        k = 0
        while k < a.n:
            p = random_board(rng, sq, spread=(60, 40), thick=THICK)
            X = corners_from_params(p)
            if not all(np.all((c.project(X) > 15) & (c.project(X) < [W - 15, H - 15])) for c in (ov, dg)):
                continue
            model = mujoco.MjModel.from_xml_string(build_xml(p, rng))
            data = mujoco.MjData(model)
            imgs, dets_h, dets_l, truths = [], [], [], []
            model_e = mujoco.MjModel.from_xml_string(build_xml(p, rng, n_pieces=0))
            data_e = mujoco.MjData(model_e)
            for c in (ov, dg):
                rgb, seg = render_view(model, data, c)
                _, seg_e = render_view(model_e, data_e, c)
                tu = c.project(X)
                dets_h.append(detect_corners(model, seg, tu))
                dets_l.append(detect_lattice(model, model_e, seg, seg_e, c, tu))
                imgs.append(rgb)
                truths.append(tu)
            if any(d is None for d in dets_h + dets_l):
                continue
            k += 1
            res = {}
            for det_name, dets in (("hull", dets_h), ("lattice", dets_l)):
              for name, idx in (("two_view", [0, 1]), ("overhead_only", [0]), ("diagonal_only", [1])):
                m = fit_board([((ov, dg)[i], dets[i]) for i in idx], z_prior_mm=THICK)
                Xe = np.array([m.corners_mm[c] for c in ("a1", "h1", "h8", "a8")])
                name = f"{det_name}/{name}"
                res[name] = dict(corner=float(np.mean(np.linalg.norm(Xe - X, axis=1))), sq=m.square_mm - sq,
                                 yaw=float(((m.yaw_deg - np.degrees(p[3]) + 180) % 360) - 180), z=m.top_surface_z_mm - THICK)
                if name == "lattice/two_view" and k <= a.save:
                    for i, c in enumerate((ov, dg)):
                        cv2.imwrite(str(out / "renders" / f"sq{sq:g}_{k}_{c.name}.jpg"),
                                    cv2.cvtColor(overlay(imgs[i], m.corners_mm, c, truths[i], dets_l[i],
                                                         f"{c.name} sq={sq:g} mm  err {res[name]['corner']:.1f} mm"), cv2.COLOR_RGB2BGR))
            det_px = {n: [float(np.mean(np.linalg.norm(d - t, axis=1))) for d, t in zip(ds, truths)] for n, ds in (("hull", dets_h), ("lattice", dets_l))}
            rows.append(dict(sq=sq, det_px=det_px, **res))
        print(sq, "done", flush=True)
    json.dump(rows, open(out / "render_rows.json", "w"))
