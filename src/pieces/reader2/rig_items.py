"""Rig test items from nov21 runs: provisional labels = label.json 'pieces' (what the runner placed), to be verified by eye.
Output items.json rows: id, path, camera, corners (a1,h1,h8,a8 RAW px from calibration), y (64), src='rig_<camera>', video=session id."""
import glob, json, os, sys
import numpy as np
import cv2
sys.path.insert(0, os.path.dirname(__file__))
import rig_calib as rc

ROOT = os.path.expanduser("~/.cache/claude-scratch/percep-model/rig/nov21")
UDIR = os.path.expanduser("~/.cache/claude-scratch/percep-model/out/rig_u")
os.makedirs(UDIR, exist_ok=True)
CLS = {"pawn": 1, "knight": 2, "bishop": 3, "rook": 4, "queen": 5, "king": 6}


def sq_index(s):
    return (int(s[1]) - 1) * 8 + "abcdefgh".index(s[0])


def build():
    bm, ex = rc.load(f"{ROOT}/calib")
    items = []
    for d in sorted(glob.glob(f"{ROOT}/runs/*")):
        lab = json.load(open(d + "/label.json"))
        if lab.get("kind") not in ("relocate_grab", "yolo_grab", "find_grab", "wb_grab", "test_grab", "play_dryrun"):
            continue
        y = np.zeros(64, int)
        for p in lab.get("pieces") or []:
            col, kind, sq = p.split()
            y[sq_index(sq)] = CLS[kind] + (6 if col == "black" else 0)
        for cam in ("overhead", "diagonal"):
            f = f"{d}/{cam}.jpg"
            if os.path.exists(f):
                K, dist = np.array(ex[cam]["K"]), np.array(ex[cam]["dist"])
                out = f"{UDIR}/{os.path.basename(d)}_{cam}.jpg"
                if not os.path.exists(out):
                    cv2.imwrite(out, cv2.undistort(cv2.imread(f), K, dist), [cv2.IMWRITE_JPEG_QUALITY, 97])
                items.append({"id": os.path.basename(d) + "_" + cam, "path": out, "camera": cam, "K": K.tolist(),
                              "corners": rc.corners(bm, ex[cam], raw=False).tolist(), "y": y.tolist(),
                              "src": "rig_" + cam, "video": os.path.basename(d)[:15] if False else os.path.basename(d).split("_")[1][:8] + "_" + os.path.basename(d).split("_")[2][:2]})
    return items


if __name__ == "__main__":
    it = build()
    json.dump(it, open(sys.argv[1], "w"))
    print(len(it), "items")
