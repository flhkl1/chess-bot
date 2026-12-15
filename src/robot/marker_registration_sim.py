"""Marker-tile registration study (#429, percep): can fixed-on-the-table ArUco / ChArUco tiles replace pre-calibrated cameras?

Idea: 3-8 printed tiles lie on the table (or the arm's base plate) around the placement zone. Their corners are known in the robot frame
(touched once with the gripper, docs/board_geometry.md A.3). Each game every camera finds the tiles (cv2.aruco), solves its own pose
T_rc by PnP, and the existing board finder + two-view fit (board_geometry.fit_board) gives the board in the robot frame.

This module renders MuJoCo scenes (board + pieces + textured tiles, CPU osmesa, 1280x720, same cameras / distortion model as
board_geometry_render.py), detects the tiles and the board lattice from the render, and compares four registrations of the same views:
  tiles   : camera poses from the tiles (the proposal)
  fixed   : the cameras' true pose plus the calibration error of run_geometry_mc.CAL ('good' / 'typical'): the pre-calibrated camera that never moved
Ground truth = the scene. Units mm, robot frame (base at the origin, +Y toward the board, table z = 0).
Run: MUJOCO_GL=osmesa python marker_registration_sim.py --n 20 --sq 57 --out DIR   (CPU heavy: through dibs)."""
import argparse
import json
import os
import time

os.environ.setdefault("MUJOCO_GL", "osmesa")
import cv2
import mujoco
import numpy as np

import board_geometry_render as bgr
from board_geometry import Camera, camera_pose_from_points, corners_from_params, fit_board
from board_geometry_sim import look_at, make_cam, perturb_extrinsics, random_board
from run_geometry_mc import CAL, THICK, rig

W, H = bgr.W, bgr.H
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
TILE_T = 0.6  # tile thickness mm (paper plus tape), top at z = TILE_T


# ----------------------------------------------------------------------------------------------- tiles
def tile_image(kind, idx, px=640):
    """Printable tile image (white quiet zone included). kind 'aruco': one AprilTag 36h11 id idx, 1 module quiet zone.
    kind 'charuco': 5x4 ChArUco board (ids from idx*12). Returns (gray image, corner function tile-frame mm for side T)."""
    if kind == "aruco":
        m = cv2.aruco.generateImageMarker(DICT, idx, px * 8 // 10)  # 6 modules of marker + borders: marker spans 80% of the tile
        pad = (px - m.shape[0]) // 2
        return cv2.copyMakeBorder(m, pad, px - m.shape[0] - pad, pad, px - m.shape[1] - pad, cv2.BORDER_CONSTANT, value=255)
    board = charuco_board(idx)
    img = board.generateImage((px * 4 // 5, px * 3 // 5), marginSize=0, borderBits=1)
    out = np.full((px, px), 255, np.uint8)
    y0, x0 = (px - img.shape[0]) // 2, (px - img.shape[1]) // 2
    out[y0:y0 + img.shape[0], x0:x0 + img.shape[1]] = img
    return out


def charuco_board(idx):
    ids = np.arange(idx * 6, idx * 6 + 6).astype(np.int32)  # 4x3 board has 6 markers
    return cv2.aruco.CharucoBoard((4, 3), 1.0, 0.8, DICT, ids)


def tile_object_points(kind, T):
    """Known corner geometry in the TILE frame (mm, origin tile centre, x right, y UP in the printed image, z up)."""
    if kind == "aruco":
        s = T * 0.8 / 2
        return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], float)  # TL, TR, BR, BL of the marker
    return None  # charuco corners are derived per id in charuco_points


def charuco_points(T, idx_corner):
    """Interior ChArUco corner `idx_corner` (0..5, row-major 2 rows x 3 cols) of the 4x3-square board (square = T/5) in the tile frame."""
    q = T / 5
    r, c = divmod(idx_corner, 3)
    return np.array([(c + 1 - 2) * q, (1.5 - (r + 1)) * q, 0.0])


def tile_world(centre, yaw_deg, local):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return np.array([centre[0], centre[1], TILE_T]) + np.atleast_2d(local) @ R.T


def tiles_xml(tiles):
    """tiles: list of dict(kind, id, centre(x,y), yaw_deg, T). Returns (asset_xml, geoms_xml, assets dict name->png bytes)."""
    assets, a_xml, g_xml = {}, [], []
    mm = 1e-3
    for i, t in enumerate(tiles):
        img = tile_image(t["kind"], t["id"])
        # MuJoCo box top-face texture: image x -> +x, image y (down) -> -y (checked by tile_mapping_check)
        name = f"tile{i}"
        ok, buf = cv2.imencode(".png", cv2.cvtColor(img, cv2.COLOR_GRAY2RGB))
        assets[name + ".png"] = buf.tobytes()
        a_xml.append(f'<texture name="{name}" type="2d" file="{name}.png"/>')
        a_xml.append(f'<material name="m{name}" texture="{name}" specular="0" shininess="0" reflectance="0"/>')
        T = t["T"]
        g_xml.append(f'<geom name="{name}" type="box" pos="{t["centre"][0]*mm} {t["centre"][1]*mm} {TILE_T/2*mm}" euler="0 0 {t["yaw_deg"]}" '
                     f'size="{T/2*mm} {T/2*mm} {TILE_T/2*mm}" material="m{name}"/>')
    return "<asset>" + "".join(a_xml) + "</asset>", "".join(g_xml), assets


def render_rgb(model, data, cam, wide=0.6):
    """Like board_geometry_render.render_view without the segmentation pass: rgb as seen through `cam` (with its distortion)."""
    f = cam.f * wide
    model.cam_fovy[0] = 2 * np.degrees(np.arctan(H / 2 / f))
    R_mj = cam.T_rc[:3, :3] @ np.diag([1, -1, -1])
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R_mj.ravel())
    model.cam_pos[0] = cam.center * 1e-3
    model.cam_quat[0] = q
    mujoco.mj_forward(model, data)
    r = mujoco.Renderer(model, H, W)
    r.update_scene(data, camera="cam")
    rgb = r.render().copy()
    r.close()
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    xy = cv2.undistortPoints(np.c_[uu.ravel(), vv.ravel()].reshape(-1, 1, 2).astype(np.float64), cam.K, cam.dist).reshape(-1, 2)
    mx = (xy[:, 0] * f + W / 2).reshape(H, W).astype(np.float32)
    my = (xy[:, 1] * f + H / 2).reshape(H, W).astype(np.float32)
    return cv2.remap(rgb, mx, my, cv2.INTER_LINEAR)


def scene_xml(p, rng, tiles):
    """board_geometry_render.build_xml plus the tiles."""
    xml = bgr.build_xml(p, rng)
    a, g, assets = tiles_xml(tiles)
    xml = xml.replace("<worldbody>", a + "<worldbody>", 1).replace('<camera name="cam"/>', g + '<camera name="cam"/>')
    return xml, assets


# ----------------------------------------------------------------------------------------------- detection and pose
def detect_tile_points(rgb, tiles):
    """Detect the tiles in an image. Returns (world_pts (N,3), px (N,2), n_tiles_found). World points are the tiles' TRUE corner
    positions (the arm touch calibration noise is added by the caller)."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    wp, px, found = [], [], 0
    byid = {(t["kind"], t["id"]): t for t in tiles}
    ar = [t for t in tiles if t["kind"] == "aruco"]
    if ar:
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        det = cv2.aruco.ArucoDetector(DICT, p)
        corners, ids, _ = det.detectMarkers(gray)
        for c, i in zip(corners, [] if ids is None else ids.ravel()):
            t = byid.get(("aruco", int(i)))
            if t is None:
                continue
            found += 1
            wp.append(tile_world(t["centre"], t["yaw_deg"], tile_object_points("aruco", t["T"])))
            px.append(c.reshape(4, 2))
    for t in [t for t in tiles if t["kind"] == "charuco"]:
        board = charuco_board(t["id"])
        cd = cv2.aruco.CharucoDetector(board)
        cc, cid, _, _ = cd.detectBoard(gray)
        if cc is None or len(cc) < 4:  # PnP needs >= 4 points
            continue
        found += 1
        for c, i in zip(cc.reshape(-1, 2), cid.ravel()):
            wp.append(tile_world(t["centre"], t["yaw_deg"], charuco_points(t["T"], int(i))))
            px.append(c[None])
    if not wp:
        return np.zeros((0, 3)), np.zeros((0, 2)), 0
    return np.vstack(wp), np.vstack(px), found


# ----------------------------------------------------------------------------------------------- the study
LAYOUTS = {  # slot indices: 0-2 left (near, mid, far), 3-5 right (near, mid, far), 6-7 base plate (left, right)
    "2_mid": [1, 4], "3_triangle": [0, 2, 4], "4_corners": [0, 2, 3, 5], "4_far+base": [2, 5, 6, 7],
    "6_sides": [0, 1, 2, 3, 4, 5], "8_all": list(range(8)),
}
SIZES = (80, 140, 200)  # tile side in mm (letter paper is 216 x 279; 200 is the largest square that fits)
KINDS = ("aruco", "charuco")
BASE_Y = -60.0  # base-plate tiles: just in front of the arm (overhead sees y >= about -90)


def slots(sq, T, centre=(116.0, 238.0)):
    S = 8 * sq
    xr = S * 0.612 + 40 + 12 + T / 2 + 10  # zone: board centre +-40 x 30 mm, yaw +-15 deg (tape outline)
    ys = [centre[1] - 0.3 * S, centre[1], centre[1] + 0.3 * S]
    out = [(centre[0] - xr, y) for y in ys] + [(centre[0] + xr, y) for y in ys]
    return out + [(centre[0] - 150.0, BASE_Y), (centre[0] + 150.0, BASE_Y)]


def make_tiles(kind, T, sq, rng):
    return [dict(kind=kind, id=i, centre=c, yaw_deg=float(rng.uniform(-15, 15)), T=T) for i, c in enumerate(slots(sq, T))]


def random_cams(sq, rng, dist_scale=None):
    k = max(1.0, sq / 30.9)
    s = dist_scale if dist_scale is not None else rng.uniform(0.75, 1.6)
    ov = make_cam("overhead", (116 + rng.uniform(-60, 60), 31 + rng.uniform(-60, 60), 392 * k * s),
                  (116 + rng.uniform(-40, 40), 220 + rng.uniform(-40, 40), 0), 74.9, dist=(-0.44, 0.2, 0, 0, 0))
    a = np.radians(rng.uniform(-35, 35))
    side = (np.cos(a) - -1 * np.sin(a) * 0, 0)
    d0 = np.array([1.0, -1.0]) / np.sqrt(2)
    d = np.array([np.cos(a) * d0[0] - np.sin(a) * d0[1], np.sin(a) * d0[0] + np.cos(a) * d0[1]])
    dist_mm = 450 * k * s * rng.uniform(0.8, 1.2)
    elev = rng.uniform(35, 55)
    eye = np.r_[np.array([116.0, 238.0]) + d * dist_mm, dist_mm * np.tan(np.radians(elev))]
    dg = make_cam("diagonal", eye, (116, 238, 0), 80, dist=(-0.12, 0.03, 0, 0, 0))
    return ov, dg


def visible_all(cam, X, margin=15):
    uv = cam.project(X)
    return np.all((uv[:, 0] > margin) & (uv[:, 0] < W - margin) & (uv[:, 1] > margin) & (uv[:, 1] < H - margin))


def degrade(rgb, rng, blur=1.0, noise=3.0):
    """Sensor realism: Gaussian blur (lens/AF softness) and read noise; the C920 is not a perfect pinhole renderer."""
    im = cv2.GaussianBlur(rgb, (0, 0), blur) if blur > 0 else rgb
    return np.clip(im.astype(np.float32) + rng.normal(0, noise, im.shape), 0, 255).astype(np.uint8)


def touch_calibrate(tiles, sigma, rng):
    """Arm-touch calibration of each tile: touch its 4 outer marker corners with `sigma` mm noise (3-D), Kabsch against the
    nominal corners; returns per tile a 4x4 rigid transform to apply to all of that tile's points (a persistent calibration error)."""
    from board_geometry import rigid_fit
    out = {}
    for t in tiles:
        sx, sy = t["T"] * 0.4, t["T"] * (0.4 if t["kind"] == "aruco" else 0.3)  # outer extent of the printed pattern
        loc = np.array([[-sx, sy, 0], [sx, sy, 0], [sx, -sy, 0], [-sx, -sy, 0]], float)
        P = tile_world(t["centre"], t["yaw_deg"], loc)
        out[t["id"]] = rigid_fit(P, P + rng.normal(0, sigma, P.shape))
    return out


def tile_points_by_id(rgb, tiles):
    """detect_tile_points split per tile id: {id: (world (n,3), px (n,2))}."""
    res = {}
    for t in tiles:
        wp, px, n = detect_tile_points(rgb, [t])
        if n:
            res[t["id"]] = (wp, px)
    return res


def pose_from_tiles(cam_true, per_tile, ids, Tcal):
    P, p = [], []
    for i in ids:
        if i in per_tile:
            wp, px = per_tile[i]
            P.append((np.c_[wp, np.ones(len(wp))] @ Tcal[i].T)[:, :3])
            p.append(px)
    if not P:
        return None, 0
    P, p = np.vstack(P), np.vstack(p)
    if len(P) < 4:
        return None, len(P)
    try:
        T, rms = camera_pose_from_points(cam_true.K, cam_true.dist, P, p)
    except cv2.error:
        return None, len(P)
    return Camera(cam_true.name, cam_true.K, cam_true.dist, T, 1.0), len(P)


def err_row(m, p, sq):
    X = corners_from_params(p)
    Xe = np.array([m.corners_mm[c] for c in ("a1", "h1", "h8", "a8")])
    e = np.linalg.norm(Xe - X, axis=1)
    return dict(corner=float(e.mean()), far=float(np.mean(e[2:4])), yaw=float(abs((m.yaw_deg - np.degrees(p[3]) + 180) % 360 - 180)),
                z=float(abs(m.top_surface_z_mm - p[2])), sq=float(abs(m.square_mm - p[6] / 8)))


def trial(sq, rng, sigma_touch=1.5, dist_scale=None, kinds=KINDS, sizes=SIZES, save_dir=None, idx=0):
    while True:
        p = random_board(rng, sq, spread=(40, 30), yaw_spread=15, thick=THICK)
        ov, dg = random_cams(sq, rng, dist_scale)
        X = corners_from_params(p)
        if visible_all(ov, X) and visible_all(dg, X):
            break
    cams = [ov, dg]
    # board detection from the render (lattice detector, emulating the real finder): independent of the tiles
    model = mujoco.MjModel.from_xml_string(bgr.build_xml(p, rng))
    data = mujoco.MjData(model)
    me = mujoco.MjModel.from_xml_string(bgr.build_xml(p, rng, n_pieces=0))
    de = mujoco.MjData(me)
    uvs = []
    for c in cams:
        _, seg = bgr.render_view(model, data, c)
        _, seg_e = bgr.render_view(me, de, c)
        uvs.append(bgr.detect_lattice(model, me, seg, seg_e, c, c.project(X)))
    if any(u is None for u in uvs):
        return None
    zm = THICK + rng.normal(0, 1.0)
    rows = []
    base = dict(sq=sq, sigma_touch=sigma_touch, cam_dist=[float(np.linalg.norm(c.center - np.array([116, 238, 0]))) for c in cams])

    def fit(cs, idx_views):
        try:
            m = fit_board([(cs[i], uvs[i]) for i in idx_views], z_prior_mm=zm, z_sigma_mm=2.0)
        except Exception:
            return None
        return err_row(m, p, sq)

    # fixed pre-calibrated cameras (never moved): true pose + the calibration error of run_geometry_mc.CAL
    for cal in list(CAL)[1:3]:
        crd, ctm, rd, tm, fr = CAL[cal]
        from board_geometry_sim import common_perturb
        fc = common_perturb([perturb_extrinsics(c, rd, tm, rng, fr) for c in cams], crd, ctm, rng)
        for name, iv in (("two_view", [0, 1]), ("overhead_only", [0]), ("diagonal_only", [1])):
            r = fit(fc, iv)
            if r:
                rows.append(dict(base, method="fixed " + cal.split(" ")[0], views=name, kind="-", T=0, layout="-", ntiles=0, **r))
    for kind in kinds:
        for T in sizes:
            tiles = make_tiles(kind, T, sq, rng)
            xml, assets = scene_xml(p, rng, tiles)
            model_t = mujoco.MjModel.from_xml_string(xml, assets=assets)
            data_t = mujoco.MjData(model_t)
            per = [tile_points_by_id(degrade(render_rgb(model_t, data_t, c), rng), tiles) for c in cams]
            Tcal = touch_calibrate(tiles, sigma_touch, rng)
            for lname, ids in LAYOUTS.items():
                ec = []
                for i, c in enumerate(cams):
                    ce, npts = pose_from_tiles(c, per[i], ids, Tcal)
                    ec.append(ce)
                    seen = sum(j in per[i] for j in ids)
                    base_c = dict(base)
                    base_c[f"seen{i}"] = seen
                for name, iv in (("two_view", [0, 1]), ("overhead_only", [0]), ("diagonal_only", [1])):
                    if any(ec[i] is None for i in iv):
                        rows.append(dict(base, method="tiles", views=name, kind=kind, T=T, layout=lname, ntiles=len(ids), failed=True,
                                         seen=[sum(j in per[i] for j in ids) for i in range(2)]))
                        continue
                    r = fit(ec, iv)
                    if r:
                        rows.append(dict(base, method="tiles", views=name, kind=kind, T=T, layout=lname, ntiles=len(ids), failed=False,
                                         seen=[sum(j in per[i] for j in ids) for i in range(2)], **r))
            if save_dir and idx < 2 and kind == "aruco" and T == 140:
                for i, c in enumerate(cams):
                    cv2.imwrite(os.path.join(save_dir, f"tile_render_{idx}_{c.name}.jpg"), cv2.cvtColor(render_rgb(model_t, data_t, c), cv2.COLOR_RGB2BGR))
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--sq", type=float, default=57.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--sigma_touch", type=float, default=1.5)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    allrows, t0 = [], time.time()
    for k in range(a.n):
        r = trial(a.sq, rng, a.sigma_touch, save_dir=a.out, idx=k)
        if r:
            allrows += r
        print(k, len(allrows), f"{time.time() - t0:.0f}s", flush=True)
        json.dump(allrows, open(os.path.join(a.out, f"rows_sq{a.sq:g}_s{a.seed}.json"), "w"))
