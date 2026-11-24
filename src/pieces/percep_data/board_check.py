"""Cheap automatic 'is this a chess board' check on a fitted quad: alternation SNR of the 64 squares.
Rectify to 8x8 squares (32 px), take the median grey of each square's border ring (pieces sit in the middle), then
 snr = |median(even-parity squares) - median(odd-parity squares)| / (MAD of the squares inside each parity group, pooled)
A chess board alternates strictly (high SNR); a mat with printed lines, a xiangqi board or a tiled floor does not. Threshold set on the labelled queues; the eye check stays."""
import cv2, numpy as np
def alternation_snr(im, corners):
    c = np.asarray(corners, np.float32)
    H = cv2.getPerspectiveTransform(c, np.float32([[0, 0], [256, 0], [256, 256], [0, 256]]))
    g = cv2.cvtColor(cv2.warpPerspective(im, H, (256, 256)), cv2.COLOR_BGR2GRAY).astype(np.float32)
    v = np.zeros((8, 8))
    for r in range(8):
        for f in range(8):
            sq = g[r * 32:(r + 1) * 32, f * 32:(f + 1) * 32]; ring = np.concatenate([sq[2:6].ravel(), sq[26:30].ravel(), sq[:, 2:6].ravel(), sq[:, 26:30].ravel()]); v[r, f] = np.median(ring)
    par = (np.add.outer(np.arange(8), np.arange(8)) % 2).astype(bool)
    a, b = v[par], v[~par]
    mad = (np.median(np.abs(a - np.median(a))) + np.median(np.abs(b - np.median(b)))) / 2 + 1.0
    return float(abs(np.median(a) - np.median(b)) / mad)
