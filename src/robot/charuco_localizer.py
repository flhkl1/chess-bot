"""Table localiser: where is the rail platform, and where is every marker tile / chess board, in the TABLE frame.

Table frame (mm): x along the 8 ft side, y across, z up from the table top; rail line at y = 609.6.
Platform frame: origin at the platform center at table-top height, +x along the rail, +y left, +z up.
Camera frame: OpenCV (x right, y down, z forward). T_a_b maps b-coordinates to a-coordinates (4x4).
Tile frame: OpenCV ChArUco board frame (origin top-left corner of the 90 x 180 mm tile, x right, y down, z into the
paper). Layout and ids come from tools/simul_charuco/charuco_table.py (docs/SIMUL_CHARUCO.md).

Public interface (railctl calls this):
    loc = CharucoTableLocalizer(tile_map, rig)          # implements table_localizer.TableLocalizer (railctl, #481)
    pose = loc.platform_pose(frames)                    # PlatformPose(x_mm, y_mm, yaw_rad, cov)     # frames: {cam_name: gray image}; cov 3x3 (x, y, yaw)
    T = loc.board_pose("N2")                                  # chess board pose, 4x4 in the table frame
    tm = build_map(shots, nominal=TileMap.nominal(), planar=True)   # mapping step (bundle adjustment)
    scale_check(tm, [(tile_a, corner_a, tile_b, corner_b, tape_mm), ...])  # tape distances vs the map
Raises LocalizationError when fewer than MIN_CORNERS table corners are seen (the caller must then hold the rail).
"""
from __future__ import annotations

import importlib.util
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

_spec = importlib.util.spec_from_file_location(
    "charuco_table", Path(__file__).resolve().parents[2] / "tools" / "simul_charuco" / "charuco_table.py")
ct = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ct)

MIN_CORNERS = 8          # table corners over all cameras needed for a pose
R_FLIP = np.diag([1.0, -1.0, -1.0])


from table_localizer import LocalizationError, PlatformPose   # the interface owned by railctl (#481)


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def se3(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    return T


def inv(T):
    return se3(T[:3, :3].T, -T[:3, :3].T @ T[:3, 3])


def tile_T(x, y, z, yaw):
    return se3(rz(yaw) @ R_FLIP, [x, y, z])


@dataclass
class Cam:
    K: np.ndarray
    T_plat_cam: np.ndarray
    dist: np.ndarray = field(default_factory=lambda: np.zeros(5))


def look_at(p, target, up=(0, 0, 1.0)):
    """T_parent_cam for a camera at p looking at target (level roll)."""
    p, target = np.asarray(p, float), np.asarray(target, float)
    f = target - p; f /= np.linalg.norm(f)
    right = np.cross(f, up); right /= np.linalg.norm(right)
    down = np.cross(f, right)
    return se3(np.column_stack([right, down, f]), p)


def default_rig(row=(1, -1), w=1920, h=1080, hfov=ct.HFOV):
    """Option C mast: 2 cameras per row, behind the platform at x = -365 / -215, y = +-75, z = 700, aimed at the board middle."""
    f = (w / 2) / math.tan(math.radians(hfov / 2))
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    rig = {}
    for r in row:
        for i, dx in enumerate(ct.CAM_DX):
            rig[f"{'N' if r > 0 else 'S'}{i}"] = Cam(K, look_at([dx, r * ct.CAM_DY, ct.CAM_Z], [0, r * (ct.STRIP + ct.BOARD / 2), 0]))
    return rig


# ----------------------------------------------------------------------------------------------- tile map
class TileMap:
    """tile name -> T_table_tile (4x4); chess board name -> T_table_board; plus the tile geometry."""

    def __init__(self, tiles: dict, boards: dict | None = None):
        self.tiles = {k: np.array(v, float) for k, v in tiles.items()}
        self.boards = {k: np.array(v, float) for k, v in (boards or {}).items()}

    @staticmethod
    def nominal():
        tiles = {}
        for pan in ct.panels():
            for k, t in enumerate(pan["tiles"]):
                c = ct.tile_corners_world(pan, k)
                if c is None: continue
                tiles[t["name"]] = tile_T(c[0][0], c[2][1], 0.0, 0.0)   # origin = top-left = (x_left, y_max)
        boards = {}
        for row, s in (("N", 1), ("S", -1)):
            for i in range(4):
                boards[f"{row}{i+1}"] = se3(np.eye(3), [ct.board_cx(i), ct.RAIL_Y + s * (ct.STRIP + ct.BOARD / 2), 0])
        return TileMap(tiles, boards)

    def save(self, path):
        Path(path).write_text(json.dumps(dict(tiles={k: v.tolist() for k, v in self.tiles.items()},
                                              boards={k: v.tolist() for k, v in self.boards.items()}), indent=1))

    def with_side_table(self, x_mm, y_mid_mm, spacing_mm=300.0, z=0.0):
        """Add T1, T2 (two panels of two tiles, vertical, spacing_mm apart center to center, centered on (x_mm, y_mid)).
        Use only as the starting layout: the real positions come from build_map once the tiles are seen."""
        tiles = dict(self.tiles)
        for i, nm in enumerate(("T1", "T2")):
            xc = x_mm + (i - 0.5) * spacing_mm
            for k, s in enumerate("ab"):
                y0 = y_mid_mm - (2 * ct.TILE_L + 5) / 2 + k * (ct.TILE_L + 5)
                tiles[f"{nm}{s}"] = tile_T(xc - ct.TILE_W / 2, y0 + ct.TILE_L, z, 0.0)
        return TileMap(tiles, self.boards)

    @staticmethod
    def load(path):
        d = json.loads(Path(path).read_text()); return TileMap(d["tiles"], d["boards"])

    def corner_world(self, tile, corner_id):
        return (self.tiles[tile] @ np.append(_board(tile).getChessboardCorners()[corner_id] * 1000.0, 1))[:3]


_BOARDS = {}
_TILE_OF_ID = {}


def _board(tile):
    if not _BOARDS:
        for pan in ct.panels():
            for t in pan["tiles"]:
                _BOARDS[t["name"]] = ct.make_board(t)
                for i in t["ids"]: _TILE_OF_ID[i] = t["name"]
    return _BOARDS[tile]


def tile_obj_mm(tile, ids):
    return _board(tile).getChessboardCorners()[np.asarray(ids).ravel()].astype(float) * 1000.0


# ------------------------------------------------------------------------------------------------ detection
_DET = {}


def detect_corners(img, cam: Cam):
    """-> {tile: (corner_ids (n,), uv (n,2) undistorted pixels)} for every tile with >= 4 ChArUco corners."""
    if "aruco" not in _DET:
        p = cv2.aruco.DetectorParameters(); p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.errorCorrectionRate = 0.3   # tight: a wrong id is worse than a missed one (table ids are the only ones accepted)
        _DET["aruco"] = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ct.DICT), p)
    mc, mi, _ = _DET["aruco"].detectMarkers(img)
    out = {}
    if mi is None or len(mi) == 0: return out
    mi = mi.ravel()
    by_tile = {}
    for c, i in zip(mc, mi):
        t = _TILE_OF_ID.get(int(i)) if _BOARDS else None
        if t is None:
            _board("N1a"); t = _TILE_OF_ID.get(int(i))
        if t is not None: by_tile.setdefault(t, []).append((c, i))
    for t, items in by_tile.items():
        if len(items) < 2: continue   # one marker alone is too easy to be a false id
        if t not in _DET:
            _DET[t] = cv2.aruco.CharucoDetector(_board(t))
        c = [a for a, _ in items]; ids = np.array([[b] for _, b in items], dtype=np.int32)
        cc, ci, _, _ = _DET[t].detectBoard(img, markerCorners=c, markerIds=ids)
        if ci is None or len(ci) < 4: continue
        uv = cc.reshape(-1, 2)
        if np.any(cam.dist):
            uv = cv2.undistortPoints(uv.reshape(-1, 1, 2), cam.K, cam.dist, P=cam.K).reshape(-1, 2)
        out[t] = (ci.ravel(), uv)
    return out


# ---------------------------------------------------------------------------------------------- geometry
def _project(K, T_table_cam, Xw):
    Xc = (Xw - T_table_cam[:3, 3]) @ T_table_cam[:3, :3]
    return (Xc[:, :2] / Xc[:, 2:3]) @ np.diag([K[0, 0], K[1, 1]]) + K[:2, 2]


def _init_rig_pose(dets_by_cam, rig, tmap):
    """6-DOF T_table_plat from the camera that sees the most corners of one tile (IPPE), nominal map."""
    best = None
    for cn, dets in dets_by_cam.items():
        for t, (ids, uv) in dets.items():
            if t not in tmap.tiles: continue
            if best is None or len(ids) > best[0]: best = (len(ids), cn, t, ids, uv)
    if best is None: return None
    _, cn, t, ids, uv = best
    cam = rig[cn]
    ok, rv, tv = cv2.solvePnP(tile_obj_mm(t, ids), uv, cam.K, None, flags=cv2.SOLVEPNP_IPPE)
    if not ok: return None
    T_cam_tile = se3(cv2.Rodrigues(rv)[0], tv.ravel())
    return tmap.tiles[t] @ inv(T_cam_tile) @ inv(cam.T_plat_cam)


class CharucoTableLocalizer:
    def __init__(self, tile_map: TileMap, rig: dict, sigma_px=0.3, map_sigma_mm=0.5):
        self.map, self.rig, self.sigma_px, self.map_sigma_mm = tile_map, rig, sigma_px, map_sigma_mm
        self.last_detections = {}

    def platform_pose(self, frames, plat_z=0.0, prior=None) -> PlatformPose:
        """PlatformPose(x_mm, y_mm, yaw_rad, cov3x3). Platform assumed level (z = plat_z, no roll/pitch): 3 free parameters."""
        dets = {cn: detect_corners(img, self.rig[cn]) for cn, img in frames.items()}
        self.last_detections = dets
        n = sum(len(v[0]) for d in dets.values() for t, v in d.items() if t in self.map.tiles)
        if n < MIN_CORNERS: raise LocalizationError(f"only {n} table corners visible (need {MIN_CORNERS})")
        T0 = prior if prior is not None else _init_rig_pose(dets, self.rig, self.map)
        if T0 is None: raise LocalizationError("no tile could be solved")
        x0 = np.array([T0[0, 3], T0[1, 3], math.atan2(T0[1, 0], T0[0, 0])])
        blocks = [(self.rig[cn], t, ids, uv) for cn, d in dets.items() for t, (ids, uv) in d.items() if t in self.map.tiles]
        Xw = [(self.map.tiles[t] @ np.vstack([tile_obj_mm(t, ids).T, np.ones(len(ids))]))[:3].T for _, t, ids, _ in blocks]

        def res(p):
            Tp = se3(rz(p[2]), [p[0], p[1], plat_z])
            r = []
            for (cam, t, ids, uv), X in zip(blocks, Xw):
                r.append((_project(cam.K, Tp @ cam.T_plat_cam, X) - uv).ravel())
            return np.concatenate(r)
        sol = least_squares(res, x0, loss="huber", f_scale=1.0, x_scale=[10, 10, 0.01])
        # re-solve once with the inlier set (huber residuals < 3 px) for a clean covariance
        sol = least_squares(res, sol.x, x_scale=[10, 10, 0.01]) if np.all(np.abs(sol.fun) < 3) else sol
        J = sol.jac; rms = max(math.sqrt(np.mean(sol.fun ** 2)), self.sigma_px)
        cov = rms ** 2 * np.linalg.pinv(J.T @ J)
        cov = cov + np.diag([self.map_sigma_mm ** 2, self.map_sigma_mm ** 2, (self.map_sigma_mm / 300.0) ** 2])  # map error floor
        self.last_rms_px = rms
        return PlatformPose(float(sol.x[0]), float(sol.x[1]), float(sol.x[2]), cov)

    def board_pose(self, board_id):
        return self.map.boards[board_id].copy()

    def wrist_pose(self, frame, cam: Cam, prior=None):
        """Full 6-DOF pose of a free camera (the wrist camera) from any table tiles in view, including the side-table
        tiles T1/T2 once they are in the map. -> (T_table_cam 4x4, cov 6x6 over (rotvec, t) of the camera pose, mm and rad).
        prior: optional T_table_cam guess (arm FK) used as the starting point. Raises LocalizationError below MIN_CORNERS."""
        dets = detect_corners(frame, cam)
        blocks = [(t, ids, uv) for t, (ids, uv) in dets.items() if t in self.map.tiles]
        n = sum(len(b[1]) for b in blocks)
        if n < MIN_CORNERS: raise LocalizationError(f"wrist camera sees only {n} table corners (need {MIN_CORNERS})")
        X = np.vstack([(self.map.tiles[t] @ np.vstack([tile_obj_mm(t, ids).T, np.ones(len(ids))]))[:3].T for t, ids, _ in blocks])
        uv = np.vstack([b[2] for b in blocks])
        if prior is not None:
            Tc = inv(prior); rv0 = cv2.Rodrigues(Tc[:3, :3])[0]; tv0 = Tc[:3, 3:4]
            ok, rv, tv = cv2.solvePnP(X, uv, cam.K, None, rv0, tv0, True, cv2.SOLVEPNP_ITERATIVE)
        else:
            ok, rv, tv = cv2.solvePnP(X, uv, cam.K, None, flags=cv2.SOLVEPNP_SQPNP)
        if not ok: raise LocalizationError("wrist PnP failed")
        T0 = inv(se3(cv2.Rodrigues(rv)[0], tv.ravel()))
        p0 = np.concatenate([cv2.Rodrigues(T0[:3, :3])[0].ravel(), T0[:3, 3]])

        def res(p):
            return (_project(cam.K, se3(cv2.Rodrigues(p[:3])[0], p[3:]), X) - uv).ravel()
        sol = least_squares(res, p0, loss="huber", f_scale=1.0, x_scale=[0.01] * 3 + [10] * 3)
        rms = max(math.sqrt(np.mean(sol.fun ** 2)), self.sigma_px)
        cov = rms ** 2 * np.linalg.pinv(sol.jac.T @ sol.jac)
        cov[3:, 3:] += np.eye(3) * self.map_sigma_mm ** 2
        self.last_rms_px = rms
        return se3(cv2.Rodrigues(sol.x[:3])[0], sol.x[3:]), cov


# ----------------------------------------------------------------------------------------------- mapping
@dataclass
class Shot:
    """one placement of a camera rig: images (or ready detections) per camera. cams: {name: Cam} with T_plat_cam
    relative to the shot frame (the platform for the rail rig; identity for a handheld camera)."""
    cams: dict
    detections: dict            # {cam_name: {tile: (ids, uv)}}
    T_init: np.ndarray | None = None


def build_map(shots, nominal: TileMap, planar=True, ref_tile=None, verbose=0):
    """Bundle adjustment of tile poses and shot poses.
    Unknowns: every shot's 6-DOF pose; every tile's (x, y, z, yaw) when planar (flat on a level table), else 6-DOF.
    Gauge: the reference tile is held at its nominal pose. Scale comes from the known square size (30 mm); check it
    against tape distances with scale_check(). Returns (TileMap, report dict)."""
    tiles_seen = sorted({t for s in shots for d in s.detections.values() for t in d})
    ref = ref_tile or next(t for t in tiles_seen if t in nominal.tiles)
    tm = TileMap(dict(nominal.tiles), nominal.boards)
    # shot init
    for s in shots:
        if s.T_init is None:
            s.T_init = _init_rig_pose(s.detections, s.cams, tm)
    shots = [s for s in shots if s.T_init is not None]
    # unknown tiles: init from the first shot that sees them
    for t in tiles_seen:
        if t in tm.tiles: continue
        for s in shots:
            for cn, d in s.detections.items():
                if t in d and t not in tm.tiles:
                    ids, uv = d[t]; cam = s.cams[cn]
                    ok, rv, tv = cv2.solvePnP(tile_obj_mm(t, ids), uv, cam.K, None, flags=cv2.SOLVEPNP_IPPE)
                    if ok: tm.tiles[t] = s.T_init @ cam.T_plat_cam @ se3(cv2.Rodrigues(rv)[0], tv.ravel())
    free_tiles = [t for t in tiles_seen if t != ref and t in tm.tiles]
    npt = 4 if planar else 6
    shot_p0 = np.concatenate([np.concatenate([cv2.Rodrigues(s.T_init[:3, :3])[0].ravel(), s.T_init[:3, 3]]) for s in shots])
    def tp(t):
        T = tm.tiles[t]; yaw = math.atan2(T[1, 0], T[0, 0])
        return [T[0, 3], T[1, 3], T[2, 3], yaw] if planar else list(cv2.Rodrigues(T[:3, :3])[0].ravel()) + list(T[:3, 3])
    tile_p0 = np.concatenate([tp(t) for t in free_tiles]) if free_tiles else np.zeros(0)
    p0 = np.concatenate([shot_p0, tile_p0])
    nS = 6 * len(shots)
    tidx = {t: nS + npt * i for i, t in enumerate(free_tiles)}

    def tile_pose(p, t):
        if t == ref: return nominal.tiles[t]
        q = p[tidx[t]:tidx[t] + npt]
        return tile_T(q[0], q[1], q[2], q[3]) if planar else se3(cv2.Rodrigues(q[:3])[0], q[3:])
    obs = []   # (shot idx, cam, tile, obj mm, uv)
    for si, s in enumerate(shots):
        for cn, d in s.detections.items():
            for t, (ids, uv) in d.items():
                if t in tm.tiles: obs.append((si, s.cams[cn], t, tile_obj_mm(t, ids), uv))
    sizes = [2 * len(o[4]) for o in obs]; offs = np.concatenate([[0], np.cumsum(sizes)])

    def res(p):
        out = np.empty(offs[-1])
        poses = {}
        for k, (si, cam, t, X, uv) in enumerate(obs):
            if si not in poses:
                poses[si] = se3(cv2.Rodrigues(p[6 * si:6 * si + 3])[0], p[6 * si + 3:6 * si + 6])
            Tt = tile_pose(p, t)
            Xw = (Tt[:3, :3] @ X.T).T + Tt[:3, 3]
            out[offs[k]:offs[k + 1]] = (_project(cam.K, poses[si] @ cam.T_plat_cam, Xw) - uv).ravel()
        return out
    S = lil_matrix((offs[-1], len(p0)), dtype=int)
    for k, (si, cam, t, X, uv) in enumerate(obs):
        S[offs[k]:offs[k + 1], 6 * si:6 * si + 6] = 1
        if t in tidx: S[offs[k]:offs[k + 1], tidx[t]:tidx[t] + npt] = 1
    sol = least_squares(res, p0, jac_sparsity=S, loss="huber", f_scale=1.0, x_scale="jac", verbose=verbose, max_nfev=60)
    for t in free_tiles: tm.tiles[t] = tile_pose(sol.x, t)
    r = sol.fun
    rep = dict(n_shots=len(shots), n_tiles=len(tiles_seen), n_obs_corners=int(len(r) // 2), rms_px=float(math.sqrt(np.mean(r ** 2))),
               max_px=float(np.abs(r).max()), ref_tile=ref, shot_poses=[
                   se3(cv2.Rodrigues(sol.x[6 * i:6 * i + 3])[0], sol.x[6 * i + 3:6 * i + 6]) for i in range(len(shots))])
    return tm, rep


def scale_check(tm: TileMap, pairs):
    """pairs: (tile_a, corner_a, tile_b, corner_b, tape_mm). Returns (list of (map_mm, tape_mm, ratio), mean ratio).
    A mean ratio away from 1 means the printed squares are not 30.00 mm (ruler bar!): rescale with rescale_map()."""
    out = []
    for ta, ca, tb, cb, tape in pairs:
        d = float(np.linalg.norm(tm.corner_world(ta, ca) - tm.corner_world(tb, cb)))
        out.append((d, tape, tape / d))
    return out, float(np.mean([o[2] for o in out]))


def rescale_map(tm: TileMap, s, about_ref="N1a"):
    """Scale the map positions by s about the reference tile origin (tile sizes follow the print-scale measurement)."""
    o = tm.tiles[about_ref][:3, 3].copy()
    new = {}
    for k, T in tm.tiles.items():
        T = T.copy(); T[:3, 3] = o + s * (T[:3, 3] - o); new[k] = T
    return TileMap(new, tm.boards)
