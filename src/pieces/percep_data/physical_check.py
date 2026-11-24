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
