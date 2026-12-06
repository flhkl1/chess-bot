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
