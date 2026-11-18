"""Fenit labels. Each .txt line (YOLO-pose): class cx cy w h then 4 keypoints (x y v), all normalised to the photo (after EXIF rotation).
class 0 = Board (keypoints = the 4 board corners), classes 1-12 = pieces (names in data.yaml: 1 WK 2 WP 3 BP 4 BK 5 WQ 6 WB 7 WN 8 WR 9 BB 10 BR 11 BN 12 BQ).
Ground truth per photo = the FEN in the file name (piece placement, '_' for '/'), valid for White at the bottom of the FEN diagram; the photo can show the board in any
orientation, so the orientation is recovered from the pieces' boxes: for each of the 4 rotations of the board keypoints, assign every piece box (its base point) to a
square and count agreement with the FEN; the rotation (reflections excluded) with the highest agreement defines a1. A photo is KEPT only if that agreement is 100% of
the pieces and the FEN has >= 3 pieces; otherwise it is dropped and listed with the reason (consistency check)."""
import json
import os

import cv2
import numpy as np

D = "data/pieces/stress/fenit"
CLS = {1: "K", 2: "P", 3: "p", 4: "k", 5: "Q", 6: "B", 7: "N", 8: "R", 9: "b", 10: "r", 11: "n", 12: "q"}
CHESS13 = {c: i + 1 for i, c in enumerate("PNBRQKpnbrqk")}  # our class index (1-6 white PNBRQK, 7-12 black)
OUTER = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32)  # a1 h1 h8 a8 in board units (file x, rank y)


def parse_fen(stem):
    rows = stem.replace("-", "_").rsplit(" ", 1)[0].split("_")
    y = np.zeros(64, int)
    for k, row in enumerate(rows):  # k=0 is rank 8
        f = 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                y[(7 - k) * 8 + f] = CHESS13[ch]
                f += 1
    return y


def parse_txt(path, W, H):
    board, pieces = None, []
    for ln in open(path).read().strip().splitlines():
        v = ln.split()
        c = int(v[0])
        a = np.array(v[1:], float)
        cx, cy, w, h = a[0] * W, a[1] * H, a[2] * W, a[3] * H
        kp = a[4:].reshape(4, 3)[:, :2] * [W, H]
        if c == 0:
            board = kp
        else:
            pieces.append({"cls": CLS[c], "box": (cx, cy, w, h), "kp": kp})
    return board, pieces


def base_point(p):
    cx, cy, w, h = p["box"]
    return np.array([cx, cy + 0.38 * h])  # base of the piece (lower part of its box)


def assign(board_rot, pieces):
    """board_rot (4,2) = corners in the a1,h1,h8,a8 order of this rotation; returns {square: class} (later piece wins on conflicts)."""
    Hm = cv2.getPerspectiveTransform(np.asarray(board_rot, np.float32), OUTER)  # image -> board
    out = {}
    for p in pieces:
        b = cv2.perspectiveTransform(base_point(p).reshape(1, 1, 2).astype(np.float32), Hm).reshape(2)
        f, r = int(np.floor(b[0])), int(np.floor(b[1]))
        if 0 <= f < 8 and 0 <= r < 8:
            out[r * 8 + f] = p["cls"]
    return out


def shoelace(c):
    return float(np.sum(c[:, 0] * np.roll(c[:, 1], -1) - np.roll(c[:, 0], -1) * c[:, 1]))


def orient(board, pieces, y):
    """a1,h1,h8,a8 must wind with NEGATIVE shoelace area in image coordinates (y down) for an unmirrored photo of a real board; the keypoint order is made so first."""
    if shoelace(board) > 0:
        board = board[::-1].copy()
    best = None
    for k in range(4):
        rot = np.roll(board, -k, axis=0)
        # orientation-preserving only: corners must wind as a1->h1->h8 with the board on the left (area sign), else the labelling is mirrored
        a = assign(rot, pieces)
        n_ok = sum(CHESS13[c] == y[s] for s, c in a.items())
        if best is None or n_ok > best[0]:
            best = (n_ok, k, rot)
    return best
