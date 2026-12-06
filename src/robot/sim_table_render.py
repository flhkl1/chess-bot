"""Software render of the ChArUco table for the localiser sim test: every tile is a textured plane on the table,
projected into a pinhole camera by its exact homography (a planar texture needs no ray tracer), then blur, noise and
an optional occluder. Not MuJoCo: the MuJoCo scene (ik_chess) does not model the table markers yet."""
import cv2
import numpy as np

from charuco_localizer import ct, _board, tile_obj_mm, inv

PX_PER_MM = 2.0
_TEX = {}


def _tex(tile):
    if tile not in _TEX:
        b = _board(tile)
        _TEX[tile] = b.generateImage((int(ct.TILE_W * PX_PER_MM), int(ct.TILE_L * PX_PER_MM)), marginSize=0, borderBits=1)
    return _TEX[tile]


def render(tile_map, cam, T_table_cam, size=(1920, 1080), noise=2.0, blur=0.7, table_grey=150, occluders=(), seed=0, ss=2):
    """tile_map: the TRUE map. occluders: list of polygons in image pixels painted dark (an arm link)."""
    rng = np.random.default_rng(seed)
    out_size = size
    size = (size[0] * ss, size[1] * ss)               # render supersampled, then area-average (anti-aliased)
    Kss = np.diag([ss, ss, 1.0]) @ cam.K
    img = np.full((size[1], size[0]), table_grey, np.float32)
    T_cam_table = inv(T_table_cam)
    order = sorted(tile_map.tiles, key=lambda t: 0)
    for t in order:
        tex = _tex(t)
        # tile plane points (mm, board frame) -> camera pixel: x_cam = K (R (T_tile X) + t)
        T = T_cam_table @ tile_map.tiles[t]
        Hm = Kss @ T[:3, [0, 1, 3]]                       # board mm (x, y, 1) -> pixel
        S = np.diag([1 / PX_PER_MM, 1 / PX_PER_MM, 1.0])    # texture px -> board mm
        H = Hm @ S
        pc = (T @ np.array([[0, 0, 0, 1], [ct.TILE_W, 0, 0, 1], [ct.TILE_W, ct.TILE_L, 0, 1], [0, ct.TILE_L, 0, 1]]).T)
        if np.any(pc[2] <= 10): continue                    # behind the camera
        warped = cv2.warpPerspective(tex, H, size, flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(np.full(tex.shape, 255, np.uint8), H, size, flags=cv2.INTER_NEAREST) > 0
        img[mask] = warped[mask]
    for poly in occluders:
        cv2.fillPoly(img, [np.asarray(poly, np.int32) * ss], 25)
    img = cv2.resize(img, out_size, interpolation=cv2.INTER_AREA)
    if blur: img = cv2.GaussianBlur(img, (0, 0), blur)
    img += rng.normal(0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def box_silhouette(cam, T_table_cam, T_table_frame, lo, hi):
    """Convex image polygon of an axis-aligned box [lo, hi] (mm, in the frame of T_table_frame), for the occluders list."""
    c = np.array([[x, y, z, 1.0] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    Xw = (T_table_frame @ c.T).T[:, :3]
    Xc = (inv(T_table_cam) @ np.c_[Xw, np.ones(8)].T).T[:, :3]
    if np.any(Xc[:, 2] < 20): Xc = Xc[Xc[:, 2] >= 20]
    if len(Xc) < 3: return None
    uv = (Xc[:, :2] / Xc[:, 2:3]) @ np.diag([cam.K[0, 0], cam.K[1, 1]]) + cam.K[:2, 2]
    return cv2.convexHull(uv.astype(np.float32)).reshape(-1, 2)


def arm_boxes(pose, base=(40.0, 0.0)):
    """Crude arm + platform silhouette in the platform frame, as (lo, hi) boxes. pose: 'park' (folded, 140 wide, 350 tall)
    or ('reach', heading_deg, length_mm): a 70 mm wide link at 62..300 mm from the base, 0 deg = along the rail, 90 = toward +y row.
    The platform plate (450 x 150 x 62) is always there."""
    boxes = [((-225, -75, 0), (225, 75, 62))]
    if pose == "park":
        boxes.append(((-5, -70, 62), (140, 70, 350)))
    else:
        _, hd, L = pose
        a = np.radians(hd); d = np.array([np.cos(a), np.sin(a)]); n = np.array([-d[1], d[0]])
        pts = [np.array(base) + t * d + s * 35 * n for t in (0, L) for s in (-1, 1)]
        boxes.append(((min(p[0] for p in pts), min(p[1] for p in pts), 62), (max(p[0] for p in pts), max(p[1] for p in pts), 300)))
        boxes.append(((base[0] - 50, base[1] - 50, 62), (base[0] + 50, base[1] + 50, 350)))
    return boxes
