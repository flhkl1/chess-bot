"""Cheap physical-board check for a frame + board quad (4 corners, px): rectify to 8x8 squares of 64 px and measure the texture of the square CORNER patches
(pieces rarely cover the corners): flat = median over the 64x4 corner patches of the grayscale std-dev (12x12 px, inset 6 px from the corner).
Digital overlay boards have flat, uniform squares (flat close to 0, JPEG noise only); physical boards have grain, shading, gloss (clearly higher). Threshold set on probe frames."""
import cv2, numpy as np
def flatness(im, corners):
    c = np.asarray(corners, np.float32)
    H = cv2.getPerspectiveTransform(c, np.float32([[0, 0], [512, 0], [512, 512], [0, 512]]))
    g = cv2.cvtColor(cv2.warpPerspective(im, H, (512, 512)), cv2.COLOR_BGR2GRAY).astype(np.float32)
    s = []
    for r in range(8):
        for f in range(8):
            for dy, dx in ((6, 6), (6, 46), (46, 6), (46, 46)):
                s.append(g[r * 64 + dy:r * 64 + dy + 12, f * 64 + dx:f * 64 + dx + 12].std())
    return float(np.median(s))


def uniformity(im, corners):
    """(mad, contrast) of the per-square border-ring medians after rectifying to 8x8: mad = pooled median-absolute-deviation of same-colour squares (shading/grain makes it large on a physical board,
    a screen capture of a digital board has identical squares so it is near 0), contrast = |median(dark) - median(light)|. Calibrated on 28 frames (5 digital-board videos, 5 physical-board videos):
    digital mad 0.0-2.9 (or contrast < 20 on grey themes), physical mad 3.25-10.75 with contrast 84-153."""
    c = np.asarray(corners, np.float32)
    H = cv2.getPerspectiveTransform(c, np.float32([[0, 0], [256, 0], [256, 256], [0, 256]]))
    g = cv2.cvtColor(cv2.warpPerspective(im, H, (256, 256)), cv2.COLOR_BGR2GRAY).astype(np.float32); v = np.zeros((8, 8))
    for r in range(8):
        for f in range(8):
            sq = g[r * 32:(r + 1) * 32, f * 32:(f + 1) * 32]
            v[r, f] = np.median(np.concatenate([sq[2:6].ravel(), sq[26:30].ravel(), sq[:, 2:6].ravel(), sq[:, 26:30].ravel()]))
    par = (np.add.outer(np.arange(8), np.arange(8)) % 2).astype(bool); a, b = v[par], v[~par]
    return float((np.median(np.abs(a - np.median(a))) + np.median(np.abs(b - np.median(b)))) / 2), float(abs(np.median(a) - np.median(b)))


def is_physical(im, corners, min_mad=3.0, min_contrast=40.0):
    """False for a digital / screen-recorded board (identical squares or very low contrast), True for a physical board."""
    m, d = uniformity(im, corners)
    return m >= min_mad and d >= min_contrast
