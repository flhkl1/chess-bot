"""Board-level RELATIVE piece colour (v1, no training): the type head is colour-agnostic, colour is decided per board from the piece pixels.

Per board:
 1. occupied squares from the type probabilities; per occupied square a Lab descriptor = median Lab of two small disks (r = 0.2 square) at the
    square's footprint centre and half a square above it in the image (the piece body), so the square background is mostly excluded;
 2. 2-means in Lab, ANCHORED by the two most king-like occupied squares (every legal position has one king per colour; they start in different
    clusters and stay there: an illegal board with fewer kings falls back to unanchored 2-means seeded by the darkest and lightest pieces);
 3. the cluster with the higher mean L* is WHITE (Mephisto red = black, orange-vs-black: orange = white);
 4. separation = centroid distance / pooled robust within-cluster spread. Below SEP_MIN (or fewer than 2 occupied squares, or the two clusters differ
    by < DL_MIN in L* while the king anchors disagree with them) the colour is NOT DECIDED: p(white) is capped to 0.5 for every piece (this lowers
    board_conf, it never guesses confidently) and the predicted colour falls back to the fallback_side given by the caller (the network's own
    colour guess) for scoring only.
Thresholds are fixed a priori (SEP_MIN, DL_MIN below), not tuned on any evaluation set."""
import cv2
import numpy as np

SEP_MIN = 2.5
DL_MIN = 4.0
R_DISK = 0.2


def lab_image(im):
    return cv2.cvtColor(im.astype(np.float32) / 255.0, cv2.COLOR_BGR2Lab)  # L 0..100, a/b ~ -127..127


def square_info(corners):
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), np.float32(corners))

    def proj(pts):
        return cv2.perspectiveTransform(np.float32(pts).reshape(1, -1, 2), H)[0]

    def info(k):
        f, r = k % 8, k // 8
        c = proj([[f + .5, r + .5]])[0]
        q = proj([[f, r], [f + 1, r], [f + 1, r + 1], [f, r + 1]])
        s = float(np.mean([np.linalg.norm(q[i] - q[(i + 1) % 4]) for i in range(4)]))
        return c, s
    return info


def disk_median(lab, c, rad):
    h, w = lab.shape[:2]
    r = max(int(round(rad)), 2)
    x0, x1, y0, y1 = int(c[0]) - r, int(c[0]) + r + 1, int(c[1]) - r, int(c[1]) + r + 1
    x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, w), min(y1, h)
    if x1 <= x0 or y1 <= y0:
        return None
    patch = lab[y0:y1, x0:x1].reshape(-1, 3)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    m = ((xx - c[0]) ** 2 + (yy - c[1]) ** 2 <= r * r).reshape(-1)
    return patch[m] if m.any() else None


def descriptors(im, corners, squares):
    """(len(squares),3) Lab descriptors (NaN rows where the disks fall outside the image)."""
    lab = lab_image(im)
    info = square_info(corners)
    out = np.full((len(squares), 3), np.nan, np.float32)
    for j, k in enumerate(squares):
        c, s = info(int(k))
        a = disk_median(lab, c, R_DISK * s)
        b = disk_median(lab, c - np.array([0.0, 0.5 * s]), R_DISK * s)
        parts = [p for p in (a, b) if p is not None]
        if parts:
            out[j] = np.median(np.concatenate(parts), 0)
    return out


def split(desc, king_score=None, fallback_white=None, anchor="hard"):
    """desc (n,3) Lab; king_score (n,) = P(king) of each occupied square (None = no kings info).
    Returns dict(decided, white (n,) bool, p_white (n,), sep, dL, anchored)."""
    n = len(desc)
    ok = ~np.isnan(desc).any(1)
    res = {"decided": False, "white": np.zeros(n, bool) if fallback_white is None else np.asarray(fallback_white, bool).copy(), "p_white": np.full(n, 0.5), "sep": 0.0, "dL": 0.0, "anchored": False}
    if ok.sum() < 2:
        return res
    d = desc[ok]
    idx = np.where(ok)[0]
    anchored = False
    top2 = None
    if king_score is not None and ok.sum() >= 2:
        ks = np.asarray(king_score)[ok]
        top2 = np.argsort(-ks)[:2]
        if ks[top2[1]] > 0.3 and np.linalg.norm(d[top2[0]] - d[top2[1]]) > 6.0:
            if anchor == "hard":  # v1: kings forced into different clusters
                c0, c1 = d[top2[0]].copy(), d[top2[1]].copy()
                anchored = True
    if not anchored:
        o = np.argsort(d[:, 0])
        c0, c1 = d[o[0]].copy(), d[o[-1]].copy()
    lab_ = np.zeros(len(d), int)
    for _ in range(30):
        dist = np.stack([np.linalg.norm(d - c0, axis=1), np.linalg.norm(d - c1, axis=1)], 1)
        lab_ = dist.argmin(1)
        if anchored:
            lab_[top2[0]], lab_[top2[1]] = 0, 1
        if (lab_ == 0).sum() == 0 or (lab_ == 1).sum() == 0:
            return res
        n0, n1 = np.median(d[lab_ == 0], 0), np.median(d[lab_ == 1], 0)
        if np.allclose(n0, c0) and np.allclose(n1, c1):
            break
        c0, c1 = n0, n1
    a, b = d[lab_ == 0], d[lab_ == 1]
    spread = np.sqrt(0.5 * (np.var(a, 0).sum() + np.var(b, 0).sum())) + 1e-6
    sep = float(np.linalg.norm(c0 - c1) / spread)
    dL = float(abs(c0[0] - c1[0]))
    white_is_0 = c0[0] > c1[0]
    white = (lab_ == 0) if white_is_0 else (lab_ == 1)
    decided = sep >= SEP_MIN and dL >= DL_MIN and (a.shape[0] >= 1 and b.shape[0] >= 1)
    kings_split = None
    if anchor == "soft" and top2 is not None:  # v1b: kings are a CHECK, not a constraint; two confident kings in one cluster = not decided
        kings_split = bool(lab_[top2[0]] != lab_[top2[1]])
        decided = decided and kings_split
    res.update(sep=sep, dL=dL, anchored=anchored, kings_split=kings_split)
    if decided:
        dw, db = (np.linalg.norm(d - (c0 if white_is_0 else c1), axis=1), np.linalg.norm(d - (c1 if white_is_0 else c0), axis=1))
        pw = 1.0 / (1.0 + np.exp(np.clip((dw ** 2 - db ** 2) / (2 * spread ** 2), -30, 30)))
        pw = np.clip(pw, 0.001, 0.999)
        full_white = np.zeros(n, bool)
        full_p = np.full(n, 0.5)
        full_white[idx] = white
        full_p[idx] = pw
        res.update(decided=True, white=full_white, p_white=full_p)
    return res


def read_board(im, corners, P13, fallback_conf=0.5, anchor="hard"):
    if anchor == "gate":
        return read_board_gate(im, corners, P13)
    """P13 (64,13) from the 13-class reader. Returns (P (64,13) with colour re-decided at board level, info).
    Type probabilities = colour pairs merged; colour = relative split. Undecided -> colour prob capped at 0.5 for every piece, predicted colour
    = the network's own argmax colour (info['fallback'] True)."""
    Pt = np.zeros((64, 7))
    Pt[:, 0] = P13[:, 0]
    for t in range(1, 7):
        Pt[:, t] = P13[:, t] + P13[:, t + 6]
    occ = np.where(Pt[:, 0] < 0.5)[0]
    own_white = (P13[:, 1:7].sum(1) >= P13[:, 7:13].sum(1))
    if len(occ) < 2:
        res = {"decided": False, "sep": 0.0, "dL": 0.0, "anchored": False}
        pw = np.full(64, 0.5)
        white = own_white
    else:
        desc = descriptors(im, corners, occ)
        sp = split(desc, king_score=Pt[occ, 6], fallback_white=own_white[occ], anchor=anchor)
        res = {k: sp[k] for k in ("decided", "sep", "dL", "anchored")}
        pw = np.full(64, 0.5)
        white = own_white.copy()
        pw[occ] = sp["p_white"]
        white[occ] = sp["white"]
    P = np.zeros((64, 13))
    P[:, 0] = Pt[:, 0]
    for t in range(1, 7):
        P[:, t] = Pt[:, t] * pw
        P[:, t + 6] = Pt[:, t] * (1 - pw)
    res["fallback"] = not res["decided"]
    res["white_pred"] = white
    return P, res


AGREE_MIN = 0.9
UNDECIDED_CAP = 0.9


def read_board_gate(im, corners, P13):
    """v1c: the network's own colour is kept when it agrees with the board's pixel clusters, and the pixel clusters take over only when it does not.
      agree     (net colour == pixel cluster colour on >= AGREE_MIN of the occupied squares): keep the network read unchanged;
      swapped   (agrees on <= 1 - AGREE_MIN: the network has white and black reversed on this board): swap every piece's colour;
      incoherent(in between: the network's colours do not form the two clusters): use the pixel clusters (v1b);
      undecided (pixel clusters do not separate, or < 2 pieces): keep the network read but cap each piece's colour probability at UNDECIDED_CAP,
                which lowers board_conf; a colour that cannot be checked is never certified.
    Fixed a priori (AGREE_MIN, UNDECIDED_CAP), written after the v1/v1b runs showed per-piece pixel colour (about 97% right) is too noisy to replace the network."""
    Pt = np.zeros((64, 7))
    Pt[:, 0] = P13[:, 0]
    for t in range(1, 7):
        Pt[:, t] = P13[:, t] + P13[:, t + 6]
    occ = np.where(Pt[:, 0] < 0.5)[0]
    own_pw = P13[:, 1:7].sum(1) / np.maximum(P13[:, 1:7].sum(1) + P13[:, 7:13].sum(1), 1e-12)
    own_white = own_pw >= 0.5
    info = {"decided": False, "sep": 0.0, "dL": 0.0, "anchored": False, "case": "undecided"}
    pw = own_pw.copy()
    white = own_white.copy()
    sp = None
    if len(occ) >= 2:
        sp = split(descriptors(im, corners, occ), king_score=Pt[occ, 6], fallback_white=own_white[occ], anchor="soft")
        info.update(sep=sp["sep"], dL=sp["dL"], decided=sp["decided"])
    if sp is not None and sp["decided"]:
        agree = float((own_white[occ] == sp["white"]).mean())
        if agree >= AGREE_MIN:
            info["case"] = "agree"
        elif agree <= 1 - AGREE_MIN:
            info["case"] = "swapped"
            pw = 1 - own_pw
            white = ~own_white
        else:
            info["case"] = "incoherent"
            pw = pw.copy()
            pw[occ] = sp["p_white"]
            white = white.copy()
            white[occ] = sp["white"]
    else:
        pw = np.clip(own_pw, 1 - UNDECIDED_CAP, UNDECIDED_CAP)
    P = np.zeros((64, 13))
    P[:, 0] = Pt[:, 0]
    for t in range(1, 7):
        P[:, t] = Pt[:, t] * pw
        P[:, t + 6] = Pt[:, t] * (1 - pw)
    info["fallback"] = info["case"] == "undecided"
    info["white_pred"] = white
    return P, info
