"""Turn PiecePose's YOLO confidences into probabilities for the runner's rules layer (ik_chess/real/piecepose.py).

  python calib_conf.py --weights W.pt [--set chessred_val] [--device 0]

Per square of every board (base decoder, model confidence threshold 0.05 as the runner uses it): the strongest
detection whose base point falls in the square. Fits, on a VALIDATION set (never a test set):
  P(piece on the square | strongest confidence c) = sigmoid(a * logit(c) + b)   (logistic regression, squares with a detection)
  EMPTY = P(piece | no detection on the square)
  FLOOR = 1 - P(top class right | piece found)
Prints them as the constants piecepose.py uses, plus a reliability table.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import canon as C  # noqa: E402

Y = C.Y


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--set", default="chessred_val")
    ap.add_argument("--device", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    from ultralytics import YOLO

    model = YOLO(a.weights)
    conf, occ, right, miss_occ, n_none = [], [], [], 0, 0
    for it in C.test_items(a.set):
        img = cv2.imread(it["path"])
        if img is None:
            continue
        H, W = img.shape[:2]
        x0, y0, x1, y1 = C.canon_box(Y.camera(it["corners"], W, H, it["f"]), W, H)
        r = model.predict(img[y0:y1, x0:x1], imgsz=800, conf=0.05, iou=0.6, verbose=False, max_det=150, device=a.device)[0]
        best = np.zeros(64)
        cls = np.full(64, -1)
        if r.keypoints is not None and len(r.boxes):
            kp = r.keypoints.xy.cpu().numpy()[:, 0] + [x0, y0]
            B = C.to_board(C.img_to_board(it["corners"]), kp)
            for (X, Yb), c, s in zip(B, r.boxes.cls.cpu().numpy().astype(int), r.boxes.conf.cpu().numpy()):
                if 0 <= X < 8 and 0 <= Yb < 8:
                    q = int(Yb) * 8 + int(X)
                    if s > best[q]:
                        best[q], cls[q] = s, c
        y = np.asarray(it["y"])
        for q in range(64):
            if best[q] > 0:
                conf.append(best[q])
                occ.append(y[q] > 0)
                if y[q] > 0:
                    right.append(cls[q] + 1 == y[q])
            else:
                n_none += 1
                miss_occ += y[q] > 0
    c, o = np.clip(np.array(conf), 1e-4, 1 - 1e-4), np.array(occ, float)
    z = np.log(c / (1 - c))
    A, Bb = 1.0, 0.0
    for _ in range(200):                                   # Newton steps of the logistic regression on logit(c)
        p = 1 / (1 + np.exp(-(A * z + Bb)))
        g = np.array([((p - o) * z).sum(), (p - o).sum()])
        w = p * (1 - p)
        Hm = np.array([[(w * z * z).sum(), (w * z).sum()], [(w * z).sum(), w.sum()]]) + 1e-9 * np.eye(2)
        step = np.linalg.solve(Hm, g)
        A, Bb = A - step[0], Bb - step[1]
        if np.abs(step).max() < 1e-8:
            break
    res = {"set": a.set, "squares_with_detection": int(len(c)), "squares_without": int(n_none), "A": round(float(A), 4), "B": round(float(Bb), 4),
           "EMPTY": round(float(max(miss_occ, 1) / max(n_none, 1)), 5), "FLOOR": round(float(1 - np.mean(right)), 4), "table": []}
    for lo, hi in ((0.05, 0.25), (0.25, 0.4), (0.4, 0.55), (0.55, 0.7), (0.7, 0.85), (0.85, 1.01)):
        m = (c >= lo) & (c < hi)
        if m.any():
            res["table"].append({"conf": f"{lo:.2f}-{hi:.2f}", "squares": int(m.sum()), "piece share": round(float(o[m].mean()), 3),
                                 "fitted": round(float((1 / (1 + np.exp(-(A * z[m] + Bb)))).mean()), 3)})
    print(json.dumps(res, indent=1))
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
