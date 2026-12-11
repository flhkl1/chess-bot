"""Side camera -> pieces on squares (type and colour), 2026-12-08.
Board grid: Yuan's lattice finder (src/board/lattice.py) on the frame itself, so no camera pose is needed; its 4 outer corners are named
a1/h1/h8/a8 from where the camera stands (Jack's side camera at the h1 corner: the corner nearest the camera, lowest in the image, is h1).
Pieces: the PiecePose model (YOLO pose: a box, a class, keypoints base + top); a piece's BASE keypoint lies on the board plane, so the
grid's homography maps it straight to board coordinates (squares)."""
import sys, json, cv2, numpy as np
sys.path.insert(0, "/home/jack/Desktop/chess/yuan-closed-loop/src/board")
import lattice  # noqa: E402

FILES = "abcdefgh"


def grid(img, camera_corner="h1"):
    """-> (H_img_from_board, corners dict) or (None, why). Board coords: squares, origin a1's outer corner, x a->h, y 1->8."""
    r = lattice.find(img)
    if not r.get("ok"):
        return None, r.get("why")
    C = np.asarray(r["corners"], float)                      # 4 x 2, in lattice order (a cycle around the playing area)
    near = int(np.argmax(C[:, 1]))                            # lowest in the image = nearest the camera
    order = [(near + k) % 4 for k in range(4)]                # walk the cycle from the near corner
    # name the cycle: camera at h1 -> near = h1; its two neighbours are a1 (along rank 1) and h8 (along the h-file); the one to the
    # LEFT in the image is a1 when the camera looks from h1 across the board (rank 1 runs to the left, toward the person's laptop)
    nb1, nb2 = C[order[1]], C[order[3]]
    if nb1[0] < nb2[0]:
        a1, h8 = order[1], order[3]
    else:
        a1, h8 = order[3], order[1]
    a8 = order[2]
    src = np.float32([[8, 0], [0, 0], [8, 8], [0, 8]])         # h1, a1, h8, a8 in board squares (outer corners)
    dst = np.float32([C[near], C[a1], C[h8], C[a8]])
    H = cv2.getPerspectiveTransform(src, dst)
    return H, {"h1": C[near].tolist(), "a1": C[a1].tolist(), "h8": C[h8].tolist(), "a8": C[a8].tolist()}


def pieces(img, H, model, conf=0.25, imgsz=1280):
    """-> [dict(sq, letter, conf, base_px, xy)] one per detected piece whose base falls on the board."""
    res = model.predict(img, imgsz=imgsz, conf=conf, iou=0.6, verbose=False, max_det=80)[0]
    names = res.names
    out = []
    if res.keypoints is None or len(res.boxes) == 0:
        return out
    kp = res.keypoints.xy.cpu().numpy()                       # N x K x 2 (K = 2: base, top)
    cls = res.boxes.cls.cpu().numpy().astype(int)
    cf = res.boxes.conf.cpu().numpy()
    Hinv = np.linalg.inv(H)
    for i in range(len(cls)):
        b = kp[i, 0]
        xy = cv2.perspectiveTransform(np.float32([[b]]), Hinv)[0, 0]
        f, r = int(np.floor(xy[0])), int(np.floor(xy[1]))
        if 0 <= f < 8 and 0 <= r < 8:
            out.append(dict(sq=f"{FILES[f]}{r + 1}", letter=names[int(cls[i])], conf=round(float(cf[i]), 2), base_px=b.round(1).tolist(),
                            xy=xy.round(2).tolist()))
    return out


if __name__ == "__main__":
    from ultralytics import YOLO
    img = cv2.imread(sys.argv[1])
    H, info = grid(img)
    print("grid:", info if H is not None else f"NOT FOUND ({info})")
    for w in sys.argv[2:]:
        m = YOLO(w)
        P = pieces(img, H, m)
        print(f"\nmodel {w.split('/')[-1]}: {len(P)} pieces on the board; classes {m.names}")
        board = {}
        for p in sorted(P, key=lambda p: -p["conf"]):
            board.setdefault(p["sq"], p)
        rows = []
        for r in range(8, 0, -1):
            rows.append(f"  {r} " + " ".join(board[f'{f}{r}']["letter"] if f"{f}{r}" in board else "." for f in FILES))
        print("\n".join(rows) + "\n    a b c d e f g h")
