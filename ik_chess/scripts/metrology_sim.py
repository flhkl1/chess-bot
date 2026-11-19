"""Test bed for on-scene metrology (issue #90): builds a scene (piece set x board x lighting x calibration error), renders the
overhead and diagonal cameras with sensor noise, and hands the pipeline ONLY what a real robot has: images, ESTIMATED camera
calibrations, the start-position FEN and the (noisy) board-corner pixels. Ground truth stays in `case.gt` for scoring.

SIM SHORTCUTS (flagged): (1) board corner pixels = true corners projected + Gaussian noise (the BoardNet lattice finder of
#35 needs a trained checkpoint and real photos); (2) 'oracle' piece masks come from the MuJoCo segmentation render and are
used only in the diagnostic runs, the real pipeline uses its own colour segmentation."""
from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path

import chess
import cv2
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "robot"))

from ik_chess import piece_sets as PS                      # noqa: E402
from ik_chess import scene as SC                           # noqa: E402
from ik_chess.world import SimWorld                        # noqa: E402
from board_geometry import Camera                          # noqa: E402

# diverse boards: light square, dark square, frame (rgba); the table is the scene's floor (0.55, 0.52, 0.47)
BOARD_STYLES = {
    "walnut": SC.STYLES["walnut"],
    "green": SC.STYLES["green"],
    "blue": SC.STYLES["blue"],
    "grey_blackframe": SC.STYLES["grey"],
    "tan_sameframe": dict(light=[0.88, 0.80, 0.62, 1], dark=[0.55, 0.45, 0.30, 1], slab=[0.52, 0.49, 0.43, 1]),   # frame nearly the table colour
    "black_vinyl": dict(light=[0.80, 0.80, 0.74, 1], dark=[0.12, 0.14, 0.13, 1], slab=[0.06, 0.06, 0.06, 1]),     # dark squares and a black frame
    "red_tournament": dict(light=[0.93, 0.90, 0.82, 1], dark=[0.62, 0.20, 0.18, 1], slab=[0.30, 0.10, 0.10, 1]),
}
SC.STYLES.update(BOARD_STYLES)

# optional piece colours (white side, black side)
PIECE_COLOURS = {"default": ([0.93, 0.92, 0.88, 1], [0.12, 0.11, 0.11, 1]),
                 "boxwood_ebony": ([0.80, 0.62, 0.36, 1], [0.20, 0.12, 0.08, 1]),
                 "ivory_red": ([0.90, 0.86, 0.74, 1], [0.55, 0.12, 0.10, 1])}


@dataclass
class Case:
    set_name: str
    style: str
    border_mm: float
    thick_mm: float
    seed: int
    size: tuple                       # (W, H) of the rendered images
    world: SimWorld = None
    L: object = None
    gt: dict = field(default_factory=dict)
    cams_true: dict = field(default_factory=dict)      # name -> Camera (true calibration)
    cams_est: dict = field(default_factory=dict)       # name -> Camera (calibration with error, what the robot knows)
    images: dict = field(default_factory=dict)
    masks_oracle: dict = field(default_factory=dict)   # (cam, piece name) -> bool mask (diagnostic only)
    corners_px: dict = field(default_factory=dict)
    wrist: dict = field(default_factory=dict)          # square -> dict(image, cam_true, cam_est, q, score): wrist close-ups (metrology_sim.render_wrist_views)


def mj_camera(world, name, size) -> Camera:
    """board_geometry.Camera (mm, OpenCV axes, pixel centres at integer coordinates) from a MuJoCo camera."""
    cid = world.m.camera(name).id
    R = world.d.cam_xmat[cid].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
    t = world.d.cam_xpos[cid] * 1000.0
    W, H = size
    f = 0.5 * H / np.tan(np.deg2rad(world.m.cam_fovy[cid]) / 2)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return Camera(name, [[f, 0, W / 2 - 0.5], [0, f, H / 2 - 0.5], [0, 0, 1]], np.zeros(5), T, sigma_px=0.5)


def perturb_camera(cam: Camera, rng, rot_deg=0.5, trans_mm=1.5, f_rel=0.003) -> Camera:
    """Calibration error: rotation (<= rot_deg, random axis), translation (<= trans_mm), focal length (+- f_rel)."""
    ax = rng.normal(size=3)
    ax /= np.linalg.norm(ax)
    th = np.deg2rad(rot_deg) * rng.uniform(0.5, 1.0)
    Kx = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    dR = np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx
    d = rng.normal(size=3)
    d = d / np.linalg.norm(d) * trans_mm * rng.uniform(0.5, 1.0)
    T = cam.T_rc.copy()
    T[:3, :3] = T[:3, :3] @ dR
    T[:3, 3] = T[:3, 3] + d
    K = cam.K.copy()
    K[0, 0] *= 1 + rng.uniform(-f_rel, f_rel)
    K[1, 1] = K[0, 0]
    return Camera(cam.name, K, cam.dist, T, cam.sigma_px)


def vary_lighting(m, rng, strength=1.0):
    """Scale / tilt the two lights and the ambient term (lighting variation between sessions)."""
    for i in range(m.nlight):
        m.light_diffuse[i] *= 1 + strength * rng.uniform(-0.3, 0.3)
        d = m.light_dir[i] + strength * rng.normal(0, 0.18, 3)
        m.light_dir[i] = d / np.linalg.norm(d)
    m.vis.headlight.ambient[:] = np.clip(0.10 + strength * rng.uniform(-0.05, 0.12), 0.02, 0.3)


def sensor(img, rng, sigma=2.5, blur=0.6, gain=None):
    """Sensor model: lens blur, gain/offset, Gaussian read noise (8-bit)."""
    x = img.astype(np.float32)
    if blur > 0:
        x = cv2.GaussianBlur(x, (0, 0), blur)
    g = 1.0 if gain is None else gain
    x = x * g + rng.normal(0, sigma, x.shape).astype(np.float32)
    return np.clip(x, 0, 255).astype(np.uint8)


def true_corners_mm(L):
    """Playing-area corners a1,h1,h8,a8 (world mm, at the board surface), exactly as board_geometry labels them."""
    bm = L.to_board_model(0)
    return {k: np.array(v, float) for k, v in bm["corners_mm"].items()}


def build_case(set_name, style="walnut", border_mm=25.0, thick_mm=20.0, seed=0, size=(1280, 720), square_mm=None,
               piece_colours="default", light=1.0, cal_rot_deg=0.5, cal_trans_mm=1.5, noise_sigma=2.5, offset_frac=0.10,
               corner_noise_px=0.4, render_oracle=False, arm="long", two_robots=True, wrist_squares=(), wrist_err=(0.7, 2.0), displace=None) -> Case:
    rng = np.random.default_rng(1000 + seed)
    L = PS.layout_for_set(set_name, arm, square_mm=square_mm, border=border_mm * 1e-3, two_robots=two_robots)
    L = L.with_(board_thick=thick_mm * 1e-3)
    case = Case(set_name, style, border_mm, thick_mm, seed, size)
    case.L = L
    w = SimWorld(L, seed=seed, arm=arm, cam_w=size[0], cam_h=size[1], style=style, offset_frac=offset_frac)
    w.setup(chess.Board())
    w.reset_arms()
    mujoco.mj_forward(w.m, w.d)
    case.world = w
    if displace:                                         # periodic-check bench: push `n` random pieces up to `max_mm` off their square centre (no base overlap)
        nsel, maxmm = displace
        rngd = np.random.default_rng(5000 + seed)
        names = [n for n in w.names if w.meta["piece_start"][n]]
        gtS = PS.ground_truth(set_name)
        rad = {n: gtS["pieces"][w.typ[n]]["slice_radii_m"][0] * 1000 for n in names}
        pos = {n: w.pos(n)[:2] * 1000 for n in names}
        for n in list(rngd.permutation(names))[:nsel]:
            for _ in range(80):
                mag, ang = rngd.uniform(0, maxmm), rngd.uniform(0, 2 * np.pi)
                new = pos[n] + mag * np.array([np.cos(ang), np.sin(ang)])
                if all(np.linalg.norm(new - pos[m]) >= rad[n] + rad[m] + 1.0 for m in names if m != n):
                    break
            else:
                continue
            yaw = float(np.arctan2(w.mat(n)[1, 0], w.mat(n)[0, 0]))
            w.put(n, new / 1000.0, yaw)
            pos[n] = new
        mujoco.mj_forward(w.m, w.d)
    wc, bc = PIECE_COLOURS[piece_colours]
    w.m.mat_rgba[w.m.material("m_white").id] = wc
    w.m.mat_rgba[w.m.material("m_black").id] = bc
    vary_lighting(w.m, rng, light)
    case.gt = dict(set=PS.ground_truth(set_name), square_mm=L.square * 1000, border_mm=L.border * 1000, thick_mm=L.board_thick * 1000,
                   top_z_mm=L.board_top * 1000, corners_mm=true_corners_mm(L),
                   pieces={n: dict(pos_mm=w.pos(n) * 1000, letter=w.typ[n], white=w.white[n], square=w.meta["piece_start"][n],
                                   yaw_rad=float(np.arctan2(w.mat(n)[1, 0], w.mat(n)[0, 0]))) for n in w.names})
    try:                                                     # true knight head of this set (warped Poly Haven mesh): reach from the axis, back, height range of the head
        from ik_chess.geometry import PIECE_SETS
        v, _ = PS._warped_mesh(PS.SPECS[set_name], "N", L.piece_scale, PIECE_SETS[set_name]["knight"]["h"])
        v = v * 1000.0
        head = v[v[:, 0] > 0.5 * v[:, 0].max()]
        case.gt["knight_head"] = dict(length_mm=float(v[:, 0].max()), back_mm=float(-v[:, 0].min()), half_width_mm=float(np.abs(head[:, 1]).max()),
                                      z0_mm=float(head[:, 2].min()), z1_mm=float(head[:, 2].max()))
    except Exception as e:                                   # noqa: BLE001
        case.gt["knight_head"] = dict(error=str(e))
    case.gt["true_offsets_mm"] = {w.meta["piece_start"][n]: (w.pos(n)[:2] * 1000 - L.square_xy(w.meta["piece_start"][n]) * 1000).tolist() for n in w.names if w.meta["piece_start"][n]}
    r = mujoco.Renderer(w.m, size[1], size[0])
    for cn in ("overhead", "diag"):
        ct = mj_camera(w, cn, size)
        case.cams_true[cn] = ct
        case.cams_est[cn] = perturb_camera(ct, rng, cal_rot_deg, cal_trans_mm)
        r.update_scene(w.d, camera=cn)
        im = r.render().copy()
        case.images[cn] = sensor(im, rng, noise_sigma)
        cs = case.gt["corners_mm"]
        px = ct.project(np.array([cs[k] for k in ("a1", "h1", "h8", "a8")]), distort=False)
        case.corners_px[cn] = px + rng.normal(0, corner_noise_px, px.shape)
    if render_oracle:
        r.enable_segmentation_rendering()
        vis = {n: [g for g in range(w.m.ngeom) if w.m.geom_bodyid[g] == w.bid[n] and w.m.geom_group[g] != 3] for n in w.names}
        for cn in ("overhead", "diag"):
            r.update_scene(w.d, camera=cn)
            seg = r.render()
            gid = np.where(seg[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM), seg[:, :, 0], -1)
            for n, gs in vis.items():
                if w.meta["piece_start"][n]:
                    case.masks_oracle[(cn, w.meta["piece_start"][n])] = np.isin(gid, gs)
    if wrist_squares:
        r.close()
        render_wrist_views(case, wrist_squares, rng, wrist_err)
        return case
    r.close()
    return case


# ---------------------------------------------------------------------------------------------------------- persistence
def save_case(case: Case, path):
    """Pickle everything except the MuJoCo world (images / oracle masks bit-packed) so the estimation runs without MuJoCo."""
    import pickle
    d = dict(set_name=case.set_name, style=case.style, border_mm=case.border_mm, thick_mm=case.thick_mm, seed=case.seed, size=case.size,
             gt=case.gt, cams_true={k: v.to_dict() for k, v in case.cams_true.items()}, cams_est={k: v.to_dict() for k, v in case.cams_est.items()},
             images=case.images, corners_px=case.corners_px, layout=case.L, wrist=case.wrist,
             masks_oracle={k: (np.packbits(v), v.shape) for k, v in case.masks_oracle.items()})
    import gzip
    with gzip.open(path, "wb", compresslevel=3) as f:
        pickle.dump(d, f, protocol=4)


def load_case(path) -> Case:
    import pickle
    import gzip
    d = pickle.load(gzip.open(path, "rb"))
    c = Case(d["set_name"], d["style"], d["border_mm"], d["thick_mm"], d["seed"], d["size"])
    c.gt, c.images, c.corners_px, c.L = d["gt"], d["images"], d["corners_px"], d["layout"]
    c.wrist = d.get("wrist", {})
    c.cams_true = {k: Camera.from_dict(v) for k, v in d["cams_true"].items()}
    c.cams_est = {k: Camera.from_dict(v) for k, v in d["cams_est"].items()}
    c.masks_oracle = {k: np.unpackbits(b)[:int(np.prod(s))].reshape(s).astype(bool) for k, (b, s) in d["masks_oracle"].items()}
    return c


# ---------------------------------------------------------------------------------------------------------- wrist close-ups
def _arm_bodies(m, base_id):
    ids = set()
    for b in range(m.nbody):
        x = b
        while x > 0:
            if x == base_id:
                ids.add(b)
                break
            x = m.body_parentid[x]
    return ids


def render_wrist_views(case: Case, squares, rng, err=(0.7, 2.0), n_samples=40000, wsize=(640, 360)):
    """For each square: search the arm's joint space for a pose whose wrist camera sees the whole piece from the side (view_score), reject
    poses in contact with anything, render the wrist camera, and store the image with the TRUE and the ERRONEOUS wrist-camera pose (hand-eye /
    FK error `err` = (deg, mm)). The search stands in for the IK view planner (a real robot plans the look with its IK)."""
    from ik_chess import arm as ARM
    from scene_metrology.lathe import FastCam
    from scene_metrology.wrist import view_score
    w, L = case.world, case.L
    m = w.m
    r = mujoco.Renderer(m, wsize[1], wsize[0])
    for sq in squares:
        c = L.square_xy(sq) * 1000.0
        letter = case.gt["pieces"][[n for n, p in case.gt["pieces"].items() if p["square"] == sq][0]]["letter"]
        hprior = {"K": 100.0, "Q": 90.0, "R": 60.0, "B": 75.0, "N": 65.0, "P": 55.0}[letter]
        kr = min(range(w.nrob), key=lambda k: np.linalg.norm(c / 1000.0 - L.robot_pan_axis(k)))
        rb = w.meta["robots"][kr]
        cid = m.camera(rb["cam"]).id
        arm_b = _arm_bodies(m, rb["base"])
        d = mujoco.MjData(m)
        d.qpos[:] = w.d.qpos
        best = []
        stats = {}
        from scipy.optimize import least_squares
        pan_xy = L.robot_pan_axis(kr)
        pan0 = np.arctan2(c[0] - pan_xy[0] * 1000, c[1] - pan_xy[1] * 1000)
        mid = np.array([c[0] * 1e-3, c[1] * 1e-3, L.board_top + 0.5 * hprior * 1e-3])
        out_dir = (pan_xy - mid[:2]) / max(np.linalg.norm(pan_xy - mid[:2]), 1e-6)       # from the piece toward the robot
        qadr = rb["qadr"][:5]

        def cam_state(q):
            for a_, v_ in zip(qadr, q):
                d.qpos[a_] = v_
            mujoco.mj_kinematics(m, d)
            mujoco.mj_camlight(m, d)
            return d.cam_xpos[cid].copy(), d.cam_xmat[cid].reshape(3, 3).copy()

        def to_cam(R_, p_):
            T_ = np.eye(4)
            T_[:3, :3], T_[:3, 3] = R_ @ np.diag([1.0, -1.0, -1.0]), p_ * 1000.0
            f_ = 0.5 * wsize[1] / np.tan(np.deg2rad(m.cam_fovy[cid]) / 2)
            return Camera("wrist", [[f_, 0, wsize[0] / 2 - 0.5], [0, f_, wsize[1] / 2 - 0.5], [0, 0, 1]], np.zeros(5), T_)

        # inverse kinematics of the VIEW (a 5-joint arm cannot hit an arbitrary 6-DoF camera pose, so only what the look needs is constrained): the piece's
        # mid-height point on the optical axis (2 residuals), at 14-25 cm (1), image vertical vertical (1), camera not looking down steeper than 28 deg (1)
        for dist_ in (0.16, 0.20, 0.25):
            def res(q, dist_=dist_):
                p_, R_ = cam_state(q)
                pc = R_.T @ (mid - p_)                       # MuJoCo camera frame: x right, y up, z backward
                d_ = -pc[2]
                el = np.arctan2(mid[2] - p_[2], np.linalg.norm(mid[:2] - p_[:2]))        # > 0: the camera is below the point (looks up)
                steep = max(0.0, -el - np.deg2rad(55.0))
                return np.r_[5.0 * pc[0] / max(d_, 0.02), 5.0 * pc[1] / max(d_, 0.02), 25.0 * (d_ - dist_), 3.0 * R_[2, 0], 6.0 * steep]
            for _ in range(25):
                q0 = rng.uniform(ARM.LO, ARM.HI)
                q0[0] = np.clip(pan0 + rng.normal(0, 0.3), ARM.LO[0], ARM.HI[0])
                try:
                    sol = least_squares(res, q0, bounds=(ARM.LO, ARM.HI), max_nfev=60)
                except Exception:      # noqa: BLE001
                    continue
                if sol.cost < stats.get("min_cost", 1e9):
                    stats["min_cost"] = float(sol.cost)
                    stats["best_res"] = [round(float(x), 2) for x in res(sol.x)]
                    stats["best_q"] = [round(float(x), 2) for x in sol.x]
                if sol.cost < 0.15:
                    stats["n_sol"] = stats.get("n_sol", 0) + 1
                    p_, R_ = cam_state(sol.x)
                    scv = view_score(FastCam(to_cam(R_, p_), wsize), c[:2], L.board_top * 1000.0, hprior)
                    if np.isfinite(scv):
                        best.append((scv, sol.x.copy()))
        # fallback: random joint samples scored by view_score
        for _ in range(0 if best else n_samples // 4):
            q = rng.uniform(ARM.LO, ARM.HI)
            q[0] = np.clip(pan0 + rng.normal(0, 0.5), ARM.LO[0], ARM.HI[0])
            p_, R_ = cam_state(q)
            sc = view_score(FastCam(to_cam(R_, p_), wsize), c[:2], L.board_top * 1000.0, hprior)
            if np.isfinite(sc):
                best.append((sc, q.copy()))
        best.sort(key=lambda a: -a[0])
        print(f"wrist {sq}: {len(best)} candidate views from the view IK / random search; IK stats {stats}", flush=True)
        chosen = None
        tname = next(n for n, p_ in case.gt["pieces"].items() if p_["square"] == sq)
        tbody = w.bid[tname]
        for sc, q in best[:400]:
            w.servos[kr].set_pose(np.append(q, 0.3))
            mujoco.mj_forward(m, w.d)
            bad = False
            # the target must be the first thing the camera sees along its axis at 3 heights (neighbours and the arm's own jaws must not hide it)
            eye = w.d.cam_xpos[cid].copy()
            gid = np.zeros(1, dtype=np.int32)
            for zf in (0.12, 0.5, 0.9):
                tgt = np.array([c[0] * 1e-3, c[1] * 1e-3, L.board_top + zf * hprior * 1e-3])
                vec = tgt - eye
                dd = mujoco.mj_ray(m, w.d, eye, vec / np.linalg.norm(vec), None, 1, -1, gid)
                if gid[0] < 0 or m.geom_bodyid[gid[0]] != tbody:
                    bad = True
                    break
            if bad:
                continue
            for i in range(w.d.ncon):
                ct_ = w.d.contact[i]
                b1, b2 = m.geom_bodyid[ct_.geom1], m.geom_bodyid[ct_.geom2]
                if ((b1 in arm_b) != (b2 in arm_b)) and ct_.dist < 0.004:
                    bad = True
                    break
            if not bad:
                chosen = (sc, q)
                break
        if chosen is None:
            print(f"wrist {sq}: no view passes the line-of-sight / contact checks", flush=True)
            continue
        sc, q = chosen
        w.servos[kr].set_pose(np.append(q, 0.3))
        mujoco.mj_forward(m, w.d)
        r.update_scene(w.d, camera=rb["cam"])
        im = sensor(r.render().copy(), rng, 2.5)
        ctrue = mj_camera(w, rb["cam"], wsize)
        cest = perturb_camera(ctrue, rng, err[0], err[1], f_rel=0.002)
        case.wrist[sq] = dict(image=im, cam_true=ctrue.to_dict(), cam_est=cest.to_dict(), q=q, score=sc, robot=kr)
        w.reset_arms()
    r.close()
