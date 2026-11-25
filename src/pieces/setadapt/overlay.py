"""Draw a board grid (corners a1,h1,h8,a8) and optional FEN piece letters on an image, to verify hand labels.
  python overlay.py IMG OUT --corners x1,y1,...,x4,y4 [--fen PLACEMENT] [--crop x0,y0,x1,y1 --scale 2]"""
import argparse
import cv2, numpy as np

PIECE = "PNBRQK"


def fen_to_labels(fen):
    m = {c: i + 1 for i, c in enumerate("PNBRQK")}
    m.update({c.lower(): i + 7 for i, c in enumerate("PNBRQK")})
    out = []
    for row in fen.split()[0].split("/")[::-1]:
        for ch in row:
            out += [0] * int(ch) if ch.isdigit() else [m[ch]]
    assert len(out) == 64, len(out)
    return out


def homography(corners):
    # board unit square: a1=(0,0), h1=(8,0), h8=(8,8), a8=(0,8); file x, rank y
    src = np.float32([[0, 0], [8, 0], [8, 8], [0, 8]])
    return cv2.getPerspectiveTransform(src, np.float32(corners).reshape(4, 2))


def corners_from_centres(c):
    """c: the base centres of the four corner-square pieces in order a1,h1,h8,a8 -> outer board corners (perspective-consistent)."""
    src = np.float32([[0.5, 0.5], [7.5, 0.5], [7.5, 7.5], [0.5, 7.5]])
    H = cv2.getPerspectiveTransform(src, np.float32(c).reshape(4, 2))
    pts = np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts, H).reshape(4, 2)


def draw(im, corners, fen=None, thick=1, names=False):
    H = homography(corners)
    P = lambda x, y: tuple(int(v) for v in (H @ np.array([x, y, 1.0]))[:2] / (H @ np.array([x, y, 1.0]))[2])
    for i in range(9):
        cv2.line(im, P(i, 0), P(i, 8), (0, 255, 0), thick)
        cv2.line(im, P(0, i), P(8, i), (0, 255, 0), thick)
    for name, (x, y) in {"a1": (0.5, 0.5), "h1": (7.5, 0.5), "h8": (7.5, 7.5), "a8": (0.5, 7.5)}.items():
        cv2.putText(im, name, P(x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
    if names:
        for sq in range(64):
            x, y = P(sq % 8 + 0.5, sq // 8 + 0.5)
            cv2.putText(im, "abcdefgh"[sq % 8] + str(sq // 8 + 1), (x - 14, y + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    if fen:
        lab = fen_to_labels(fen)
        for s, l in enumerate(lab):
            if l:
                f, r = s % 8, s // 8
                ch = PIECE[(l - 1) % 6]
                col = (255, 0, 0) if l <= 6 else (0, 0, 255)
                x, y = P(f + 0.5, r + 0.5)
                cv2.putText(im, ch if l <= 6 else ch.lower(), (x - 8, y + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 4)
                cv2.putText(im, ch if l <= 6 else ch.lower(), (x - 8, y + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
    return im


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("img"); ap.add_argument("out")
    ap.add_argument("--corners", default=None); ap.add_argument("--centres", default=None, help="base centres of the a1,h1,h8,a8 corner pieces"); ap.add_argument("--fen", default=None)
    ap.add_argument("--names", action="store_true"); ap.add_argument("--crop", default=None); ap.add_argument("--scale", type=float, default=1.0)
    a = ap.parse_args()
    im = cv2.imread(a.img)
    if a.centres:
        c = corners_from_centres(np.array([float(v) for v in a.centres.split(",")]).reshape(4, 2))
        print("corners", ",".join(f"{v:.0f}" for v in c.ravel()))
    else:
        c = np.array([float(v) for v in a.corners.split(",")]).reshape(4, 2)
    im = draw(im, c, a.fen, 1, a.names)
    if a.crop:
        x0, y0, x1, y1 = (int(v) for v in a.crop.split(","))
        im = im[y0:y1, x0:x1]
    if a.scale != 1:
        im = cv2.resize(im, None, fx=a.scale, fy=a.scale, interpolation=cv2.INTER_CUBIC)
    cv2.imwrite(a.out, im)
