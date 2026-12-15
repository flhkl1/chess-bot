"""PiecePose on saved frames, as they are and after a white balance + brightness normalisation.  piece_dbg.py CLOSED_LOOP_DIR OUT.jpg IMG..."""
import json
import sys

sys.path.insert(0, sys.argv[1])
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from perceive import Perception  # noqa: E402

K = np.array(json.load(open("calib/camera_intrinsics_wrist.json"))["K"], float)
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "weights/piecepose-v1/pose_v1_mix.pt", K, 0.042, dev="cpu", yolo_base="yolo11s-pose.yaml")


def balance(img):
    """grey-world white balance, then the median brightness to 120 (gamma), then a mild local contrast (CLAHE on L)."""
    f = img.astype(np.float32)
    f *= f.mean() / f.reshape(-1, 3).mean(0)
    f = np.clip(f, 0, 255)
    g = np.log(120 / 255) / np.log(max(np.median(f), 1) / 255)
    f = 255 * (f / 255) ** np.clip(g, 0.4, 2.5)
    lab = cv2.cvtColor(f.astype(np.uint8), cv2.COLOR_BGR2LAB)
    lab[..., 0] = cv2.createCLAHE(2.0, (8, 8)).apply(lab[..., 0])
    return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)


tiles = []
for f in sys.argv[3:]:
    img = cv2.imread(f)
    row = []
    for name, im in (("as is", img), ("balanced", balance(img))):
        kp, cls, conf = per.keypoints(im, conf=0.10)
        print(f"{f.split('/')[-1]} [{name}]: " + (", ".join(f"{c} {p:.2f} at ({int(b[0])},{int(b[1])})" for (b, t), c, p in zip(kp, cls, conf)) or "nothing"))
        v = im.copy()
        for (b, t), c, p in zip(kp, cls, conf):
            cv2.line(v, (int(b[0]), int(b[1])), (int(t[0]), int(t[1])), (0, 200, 255), 3, cv2.LINE_AA)
            cv2.circle(v, (int(b[0]), int(b[1])), 7, (0, 0, 255), -1, cv2.LINE_AA)
            cv2.putText(v, f"{c} {p:.2f}", (int(t[0]) + 6, int(t[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(v, name, (14, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 0, 255), 3)
        row.append(cv2.resize(v, (640, 360)))
    tiles.append(np.hstack(row))
cv2.imwrite(sys.argv[2], np.vstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 78])
