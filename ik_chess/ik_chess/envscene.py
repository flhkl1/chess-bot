"""Scenery for the sim (issue #101): a polished studio look instead of a black void and a grey floor.

Light oak table with real grain, a cream studio backdrop (a tone-mapped CC0 HDRI baked into a skybox, the floor fading into cream fog),
a board of veneer squares (per-square wood patches, so no two squares are alike) with a cherry frame carrying the file letters and rank
numbers, lacquered boxwood / ebony pieces, felt-lined trays, and a key / key2 / fill / rim light set (two close shadow-casting keys give a soft
penumbra). Assets: ik_chess/assets/env (CC0, Poly Haven; `scripts/make_env_assets.py`).

Everything here only changes appearance (materials, lights, visual-only geoms); nothing collides. Set IK_SCENERY=0 to build the old look
(used for the perception before/after comparison). `apply(spec, L)` is called at the end of `scene.build`."""
from __future__ import annotations

import os
from pathlib import Path

import cv2
import mujoco
import numpy as np

ENV = Path(__file__).resolve().parent / "assets" / "env"
N_PATCH = 6


def enabled() -> bool:
    return os.environ.get("IK_SCENERY", "1") != "0" and (ENV / "table_oak.jpg").exists()


def _tex2d(spec, name, img):
    tmax = int(os.environ.get("IK_TEX_MAX", "0"))                 # IK_TEX_MAX=1024: downscale big textures (demo videos: VRAM)
    if tmax and max(img.shape[:2]) > tmax:
        import cv2
        k = tmax / max(img.shape[:2])
        img = cv2.resize(img, (int(img.shape[1] * k), int(img.shape[0] * k)), interpolation=cv2.INTER_AREA)
    h, w = img.shape[:2]
    t = spec.add_texture(name=name, type=mujoco.mjtTexture.mjTEXTURE_2D, width=w, height=h, nchannel=3)
    t.data = np.ascontiguousarray(img[:, :, ::-1] if img.shape[2] == 3 else img, np.uint8).tobytes()      # cv2 BGR -> RGB
    return name


def _set_mat(spec, name, tex=None, **kw):
    m = next((x for x in spec.materials if x.name == name), None)
    if m is None:                       # e.g. no pieces in this build
        return None
    if tex:
        m.textures = ["", tex, "", "", "", "", "", "", "", ""]
    for k, v in kw.items():
        setattr(m, k, v)
    return m


def _patches(src, n, target_bgr, rng, size=256, crop=170):
    """n wood patches cropped at random from `src`, rotated 0/90 deg, graded to a target mean colour (+-5 %)."""
    H, W = src.shape[:2]
    out = []
    mean0 = src.reshape(-1, 3).mean(0)
    for i in range(n):
        y, x = rng.integers(0, H - crop), rng.integers(0, W - crop)
        p = cv2.resize(src[y:y + crop, x:x + crop], (size, size), interpolation=cv2.INTER_CUBIC).astype(np.float32)
        if rng.random() < 0.5:
            p = p.transpose(1, 0, 2)
        gain = np.array(target_bgr, np.float32) / np.maximum(mean0, 1) * rng.uniform(0.95, 1.05)
        out.append(np.clip(p * gain, 0, 255).astype(np.uint8))
    return out


def _border_texture(L, src, size=2048):
    """Top face of the frame: cherry veneer with file letters (upright for the nearest robot), rank numbers and the inner line.
    Local board axes: file a at +x, rank 1 at +y (see scene.build); image u -> +x, image v (down) -> -y."""
    half = 4 * L.square + L.border
    ppm = size / (2 * half)
    H, W = src.shape[:2]
    base = cv2.resize(src[:min(H, W), :min(H, W)], (size, size), interpolation=cv2.INTER_AREA).astype(np.float32)
    base = np.clip(base * (np.array([60.0, 78.0, 112.0]) / np.maximum(base.reshape(-1, 3).mean(0), 1)), 0, 255).astype(np.uint8)
    img = base.copy()
    cream = (150, 205, 235)
    fs = max(0.4, L.border * ppm * 0.62 / 22.0)
    th = max(1, int(round(fs * 1.6)))

    def put(txt, cx, cy, rot):
        (tw, tgh), bl = cv2.getTextSize(txt, cv2.FONT_HERSHEY_DUPLEX, fs, th)
        pad = 6
        tile = np.zeros((tgh + bl + 2 * pad, tw + 2 * pad), np.uint8)
        cv2.putText(tile, txt, (pad, pad + tgh), cv2.FONT_HERSHEY_DUPLEX, fs, 255, th, cv2.LINE_AA)
        tile = np.rot90(tile, rot)
        h, w = tile.shape
        x0, y0 = int(cx - w / 2), int(cy - h / 2)
        xa, ya, xb, yb = max(x0, 0), max(y0, 0), min(x0 + w, size), min(y0 + h, size)       # clip at the image edge
        if xb <= xa or yb <= ya:
            return
        a = (tile[ya - y0:yb - y0, xa - x0:xb - x0].astype(np.float32) / 255)[..., None]
        img[ya:yb, xa:xb] = (img[ya:yb, xa:xb] * (1 - a) + np.array(cream, np.float32) * a).astype(np.uint8)

    bm = L.border / 2 + 4 * L.square
    labels = L.border >= 0.012                                   # no room for coordinates on a hairline border
    for i, f in enumerate("abcdefgh" if labels else ""):
        xm = (3.5 - i) * L.square
        put(f, size / 2 + xm * ppm, size / 2 + bm * ppm, 0)        # image v down = -y: near strip (y<0) is at the bottom of the image
        put(f, size / 2 + xm * ppm, size / 2 - bm * ppm, 2)
    for r in range(8 if labels else 0):
        ym = (3.5 - r) * L.square                              # rank 1 at +y
        for xs, rot in ((-1, 1), (1, 1)):
            put(str(r + 1), size / 2 + xs * bm * ppm, size / 2 - ym * ppm, rot)
    for k, c in ((0.0, (25, 38, 58)),):                        # thin dark inner line around the playing area
        e = 4 * L.square * ppm
        cv2.rectangle(img, (int(size / 2 - e - 2), int(size / 2 - e - 2)), (int(size / 2 + e + 2), int(size / 2 + e + 2)), c, 3, cv2.LINE_AA)
    return img


def apply(spec, L, seed=11):
    rng = np.random.default_rng(seed)
    rd = lambda fn: cv2.imread(str(ENV / fn))
    # ---- table: light oak to the horizon, polished (a soft reflection of the pieces) --------------------------------
    _tex2d(spec, "tex_oak", rd("table_oak.jpg"))
    _set_mat(spec, "m_floor", "tex_oak", rgba=[0.93, 0.91, 0.89, 1], texuniform=True, texrepeat=[2.2, 2.2], specular=0.30, shininess=0.5,
             reflectance=0.0)
    for g in spec.geoms:
        if g.name == "floor":
            g.size = [10.0, 10.0, 0.1]
    # ---- backdrop: studio skybox, floor fades into cream fog ----------------------------------------------------------
    faces = [str(ENV / f"sky_{n}.png") for n in ("right", "left", "up", "down", "front", "back")]
    sk = spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, cubefiles=faces)
    sk.content_type = "image/png"
    spec.visual.rgba.fog = [0.93, 0.89, 0.80, 1.0]
    spec.visual.map.fogstart, spec.visual.map.fogend = 0.7, 2.3
    spec.visual.headlight.ambient = [0.27, 0.265, 0.255]
    spec.visual.headlight.diffuse = [0.16, 0.16, 0.155]
    spec.visual.headlight.specular = [0.05, 0.05, 0.05]
    # ---- board: veneer squares, cherry frame with coordinates ---------------------------------------------------------
    light_src, dark_src = rd("square_light.jpg"), rd("square_dark.jpg")
    pl = _patches(light_src, N_PATCH, (112, 168, 212), rng)           # BGR means: maple / boxwood veneer
    pd = _patches(dark_src, N_PATCH, (58, 80, 112), rng)               # walnut / cherry veneer
    names = {"l": [], "d": []}
    for kind, pp in (("l", pl), ("d", pd)):
        for i, p in enumerate(pp):
            tn = _tex2d(spec, f"tex_sq_{kind}{i}", p)
            mn = f"m_sq_{kind}{i}"
            spec.add_material(name=mn, textures=["", tn, "", "", "", "", "", "", "", ""], rgba=[1, 1, 1, 1], specular=0.18, shininess=0.4)
            names[kind].append(mn)
    k = 0
    for g in spec.geoms:
        if g.name.startswith("sq_"):
            light = g.material == "m_light"
            g.material = names["l" if light else "d"][int(rng.integers(0, N_PATCH))]
            k += 1
    tb = _border_texture(L, dark_src)
    _tex2d(spec, "tex_frame_top", tb)
    spec.add_material(name="m_frame_top", textures=["", "tex_frame_top", "", "", "", "", "", "", "", ""], rgba=[1, 1, 1, 1], specular=0.5, shininess=0.7,
                      reflectance=0.04)
    _tex2d(spec, "tex_frame", cv2.resize(dark_src, (1024, 1024), interpolation=cv2.INTER_AREA))
    _set_mat(spec, "m_slab", "tex_frame", rgba=[0.75, 0.62, 0.52, 1], specular=0.5, shininess=0.7, reflectance=0.03)
    half = 4 * L.square + L.border
    board = next(b for b in spec.bodies if b.name == "board")
    board.add_geom(name="frame_top", type=mujoco.mjtGeom.mjGEOM_BOX, size=[half, half, 0.00015], pos=[0, 0, L.board_thick + 0.00015],
                   material="m_frame_top", contype=0, conaffinity=0)
    # ---- pieces: lacquered boxwood / ebony (white kept near-neutral: the wrist locator masks pieces by chroma) ---------
    _set_mat(spec, "m_white", rgba=[0.94, 0.935, 0.925, 1], specular=0.6, shininess=0.8, reflectance=0.02)
    _set_mat(spec, "m_black", rgba=[0.075, 0.07, 0.065, 1], specular=0.9, shininess=0.9, reflectance=0.05)
    # ---- trays, clock --------------------------------------------------------------------------------------------------
    _set_mat(spec, "m_tray", rgba=[0.15, 0.25, 0.21, 1], specular=0.05, shininess=0.1)
    _set_mat(spec, "m_slot", rgba=[0.11, 0.19, 0.16, 1], specular=0.05, shininess=0.1)
    # ---- lights: soft key (two close shadow casters), fill, rim ---------------------------------------------------------
    for l in spec.lights:
        l.active = False
    c = np.array([L.center[0], L.center[1], 0.0])
    W = spec.worldbody

    def light(name, pos, shadow, diffuse, specular=0.2, ambient=(0, 0, 0), cutoff=70, typ=mujoco.mjtLightType.mjLIGHT_SPOT):
        tgt = c + [0, 0, 0.03]
        d = tgt - np.array(pos)
        W.add_light(name=name, pos=list(pos), dir=list(d / np.linalg.norm(d)), type=typ, cutoff=cutoff, exponent=2.0, diffuse=list(diffuse),
                    specular=[specular] * 3, ambient=list(ambient), castshadow=shadow)

    light("env_key_a", c + [-0.30, -0.35, 1.85], True, [0.35, 0.34, 0.328], 0.30)
    light("env_key_b", c + [-0.42, -0.25, 1.85], True, [0.35, 0.34, 0.328], 0.30)
    light("env_fill", c + [0.65, -0.1, 0.9], False, [0.20, 0.21, 0.23], 0.1, cutoff=90)
    light("env_rim", c + [0.45, 0.75, 0.55], False, [0.24, 0.228, 0.21], 0.3, cutoff=80)
