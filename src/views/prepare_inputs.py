# ruff: noqa: SIM115
"""Prepare ~10 ChessReD2K TRAINING photos for ViewCrafter (16:9, board centre at the image centre).

  python src/views/prepare_inputs.py [--n 10]        # -> data/pieces/real/colab_inputs/<id>.jpg + <id>.json (gitignored)
Per photo: crop a 16:9 window centred on the board centre (image of board point (4,4)) that contains the whole board quad plus
margin (extra room above for tall far-rank pieces); pad with edge replication only when the window leaves the photo (recorded in
the JSON); resize to 1024x576. The JSON holds the id, FEN, the a1/h1/h8/a8 corners in the resized pixels, the estimated camera
elevation/azimuth/distance, f (resized px), the crop box, padding. Photos are from the TRAIN split only, chosen over elevation
and azimuth. Never committed (ChessReD is CC BY-NC-SA 4.0; derived images stay local / in the user's Drive)."""

import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path[:0] = ["src/data", "src/board"]
from chessred import ChessReD
from geometry import apply_h, h_from_corners

LET = "?PNBRQKpnbrqk"


def fen_of(y):
    rows = []
    for r in range(7, -1, -1):
        s, run = "", 0
        for f in range(8):
            c = y[r * 8 + f]
            if c == 0:
                run += 1
            else:
                s += (str(run) if run else "") + LET[c]
                run = 0
        rows.append(s + (str(run) if run else ""))
    return "/".join(rows)


def window_ok(ds, iid):
    S = 1536
    c = np.asarray(ds.oriented_corners(iid), float) * 0.5
    ctr = apply_h(h_from_corners(c), [[4.0, 4.0]])[0]
    w = max(1.35 * np.ptp(c[:, 0]), 1.35 * np.ptp(c[:, 1]) * 16 / 9)
    h = w * 9 / 16
    x0, y0 = ctr[0] - w / 2, ctr[1] - h / 2
    pad = max(0, -y0, y0 + h - S, -x0, x0 + w - S)
    return pad <= 0.06 * S and (c >= 0).all() and (c <= S).all()


def write_input(ds, ang, iid, outdir, extra=None):
    img = cv2.imread(ds.image_path(iid))
    S = img.shape[0]
    c = np.asarray(ds.oriented_corners(iid), float)
    Hh = h_from_corners(c)
    ctr = apply_h(Hh, [[4.0, 4.0]])[0]
    bw, bh = np.ptp(c[:, 0]), np.ptp(c[:, 1])
    w = max(1.35 * bw, 1.35 * bh * 16 / 9)
    h = w * 9 / 16
    x0, y0 = ctr[0] - w / 2, ctr[1] - h / 2
    pad = [int(np.ceil(max(0, -y0))), int(np.ceil(max(0, y0 + h - S))), int(np.ceil(max(0, -x0))), int(np.ceil(max(0, x0 + w - S)))]
    if any(pad):
        img = cv2.copyMakeBorder(img, pad[0], pad[1], pad[2], pad[3], cv2.BORDER_REPLICATE)
        x0, y0 = x0 + pad[2], y0 + pad[0]
        c = c + [pad[2], pad[0]]
    ix0, iy0 = max(int(round(x0)), 0), max(int(round(y0)), 0)
    crop = img[iy0 : iy0 + int(round(h)), ix0 : ix0 + int(round(w))]
    k = 1024 / crop.shape[1]
    out = cv2.resize(crop, (1024, 576), interpolation=cv2.INTER_AREA)
    cc = (c - [ix0, iy0]) * k
    cv2.imwrite(f"{outdir}/{iid}.jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 95])
    meta = {"id": int(iid), "fen": fen_of(ds.labels(iid)), "corners_a1_h1_h8_a8": cc.tolist(), "image": f"{iid}.jpg", "size": [1024, 576],
            "elev": ang[iid]["elev"], "az": ang[iid]["az"], "dist_board_widths": ang[iid]["dist"], "f_px_resized": ang[iid]["f"] * k * (S / 3072 if S != 3072 else 1),
            "crop_box_src": [x0, y0, w, h], "pad_tblr": pad, "source": "ChessReD2K train split"}
    meta.update(extra or {})
    json.dump(meta, open(f"{outdir}/{iid}.json", "w"), indent=1)
    return bool((cc >= 0).all() and (cc[:, 0] < 1024).all() and (cc[:, 1] < 576).all())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--out", default="data/pieces/real/colab_inputs")
    a = ap.parse_args()
    ds = ChessReD("data/chessred")
    ang = {x["iid"]: x for x in json.load(open("results/pieces/real/chessred2k_angles.json"))}
    tr = sorted(i for i in ds.split_ids("chessred2k/train") if i in ds.corners)
    # spread over elevation, alternate azimuth halves; accept only photos whose 16:9 window stays (almost) inside the photo
    by_e = sorted(tr, key=lambda i: ang[i]["elev"])

    def window(iid):
        S = 1536  # geometry in 1536-px units is enough for the acceptance test
        c = np.asarray(ds.oriented_corners(iid), float) * 0.5
        ctr = apply_h(h_from_corners(c), [[4.0, 4.0]])[0]
        w = max(1.35 * np.ptp(c[:, 0]), 1.35 * np.ptp(c[:, 1]) * 16 / 9)
        h = w * 9 / 16
        x0, y0 = ctr[0] - w / 2, ctr[1] - h / 2
        pad = max(0, -y0, y0 + h - S, -x0, x0 + w - S)
        inside = (c >= 0).all() and (c <= S).all()
        return pad <= 0.06 * S and inside

    picks, used = [], set()
    for q in np.linspace(0.04, 0.96, a.n):
        j = int(q * (len(by_e) - 1))
        for d in range(0, 120):
            i = by_e[min(max(j + (d if (len(picks) % 2) else -d), 0), len(by_e) - 1)]
            if i not in used and ((ang[i]["az"] < 180) == (len(picks) % 2 == 0)) and window(i):
                picks.append(i)
                used.add(i)
                break
    os.makedirs(a.out, exist_ok=True)
    for iid in picks:
        ok = write_input(ds, ang, iid, a.out)
        print(iid, f"elev {ang[iid]['elev']:.0f} az {ang[iid]['az']:.0f} inside {ok}")


if __name__ == "__main__":
    main()
